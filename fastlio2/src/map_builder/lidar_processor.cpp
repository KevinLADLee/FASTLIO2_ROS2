#include "lidar_processor.h"

LidarProcessor::LidarProcessor(Config &config, std::shared_ptr<IESKF> kf) : m_config(config), m_kf(kf)
{
    m_ikdtree = std::make_shared<KD_TREE<PointType>>();
    m_ikdtree->set_downsample_param(m_config.map_resolution);

    // 使用动态初始化，从较小的容量开始
    initializeCloudContainers(1000);  // 初始容量设为1000

    if (m_config.scan_resolution > 0.0)
    {
        m_scan_filter.setLeafSize(m_config.scan_resolution, m_config.scan_resolution, m_config.scan_resolution);
    }

    m_kf->setLossFunction([&](State &s, SharedState &d)
                          { updateLossFunc(s, d); });
    m_kf->setStopFunction([&](const V21D &delta) -> bool
                          { V3D rot_delta = delta.block<3, 1>(0, 0);
                            V3D t_delta = delta.block<3, 1>(3, 0);
                            return (rot_delta.norm() * 57.3 < 0.01) && (t_delta.norm() * 100 < 0.015); });
}

void LidarProcessor::initializeCloudContainers(size_t initial_capacity)
{
    std::lock_guard<std::mutex> lock(m_cloud_mutex);

    m_current_capacity = initial_capacity;
    m_cloud_down_lidar.reset(new CloudType);
    m_cloud_down_world.reset(new CloudType());
    m_norm_vec.reset(new CloudType());
    m_effect_cloud_lidar.reset(new CloudType());
    m_effect_norm_vec.reset(new CloudType());

    // PCL点云使用resize来预分配空间
    m_cloud_down_world->points.reserve(initial_capacity);
    m_norm_vec->points.reserve(initial_capacity);
    m_effect_cloud_lidar->points.reserve(initial_capacity);
    m_effect_norm_vec->points.reserve(initial_capacity);

    m_nearest_points.reserve(initial_capacity);
    m_point_selected_flag.reserve(initial_capacity);
}

void LidarProcessor::ensureCloudCapacity(size_t required_size)
{
    std::lock_guard<std::mutex> lock(m_cloud_mutex);

    if (required_size <= m_current_capacity)
        return;

    // 计算新容量，使用1.5倍增长策略
    size_t new_capacity = std::max(required_size, static_cast<size_t>(m_current_capacity * 1.5));

    auto start = std::chrono::system_clock::now();
    RCLCPP_INFO(rclcpp::get_logger("LidarProcessor"), "Expanding cloud capacity from %zu to %zu", m_current_capacity, new_capacity);

    // 重新分配容量 - PCL点云使用points.reserve()
    m_cloud_down_world.reset(new CloudType());
    m_norm_vec.reset(new CloudType());
    m_effect_cloud_lidar.reset(new CloudType());
    m_effect_norm_vec.reset(new CloudType());

    m_cloud_down_world->points.reserve(new_capacity);
    m_norm_vec->points.reserve(new_capacity);
    m_effect_cloud_lidar->points.reserve(new_capacity);
    m_effect_norm_vec->points.reserve(new_capacity);

    m_nearest_points.clear();
    m_nearest_points.reserve(new_capacity);
    m_point_selected_flag.clear();
    m_point_selected_flag.reserve(new_capacity);

    m_current_capacity = new_capacity;

    auto end = std::chrono::system_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    RCLCPP_INFO(rclcpp::get_logger("LidarProcessor"), "Cloud capacity expansion completed in %ld ms", duration);
}

void LidarProcessor::trimCloudMap()
{
    m_local_map.cub_to_rm.clear();
    const State &state = m_kf->x();
    Eigen::Vector3d pos_lidar = state.t_wi + state.r_wi * state.t_il;

    if (!m_local_map.initialed)
    {
        for (int i = 0; i < 3; i++)
        {
            m_local_map.local_map_corner.vertex_min[i] = pos_lidar[i] - m_config.cube_len / 2.0;
            m_local_map.local_map_corner.vertex_max[i] = pos_lidar[i] + m_config.cube_len / 2.0;
        }
        m_local_map.initialed = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    double det_thresh = m_config.move_thresh * m_config.det_range;
    for (int i = 0; i < 3; i++)
    {
        dist_to_map_edge[i][0] = fabs(pos_lidar(i) - m_local_map.local_map_corner.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_lidar(i) - m_local_map.local_map_corner.vertex_max[i]);

        if (dist_to_map_edge[i][0] <= det_thresh || dist_to_map_edge[i][1] <= det_thresh)
            need_move = true;
    }
    if (!need_move)
        return;
    BoxPointType new_corner, temp_corner;
    new_corner = m_local_map.local_map_corner;
    float mov_dist = std::max((m_config.cube_len - 2.0 * m_config.move_thresh * m_config.det_range) * 0.5 * 0.9, double(m_config.det_range * (m_config.move_thresh - 1)));

    for (int i = 0; i < 3; i++)
    {
        temp_corner = m_local_map.local_map_corner;
        if (dist_to_map_edge[i][0] <= det_thresh)
        {
            new_corner.vertex_max[i] -= mov_dist;
            new_corner.vertex_min[i] -= mov_dist;
            temp_corner.vertex_min[i] = m_local_map.local_map_corner.vertex_max[i] - mov_dist;
            m_local_map.cub_to_rm.push_back(temp_corner);
        }
        else if (dist_to_map_edge[i][1] <= det_thresh)
        {
            new_corner.vertex_max[i] += mov_dist;
            new_corner.vertex_min[i] += mov_dist;
            temp_corner.vertex_max[i] = m_local_map.local_map_corner.vertex_min[i] + mov_dist;
            m_local_map.cub_to_rm.push_back(temp_corner);
        }
    }
    m_local_map.local_map_corner = new_corner;

    PointVec points_history;
    m_ikdtree->acquire_removed_points(points_history);

    // 删除局部地图之外的点云
    if (m_local_map.cub_to_rm.size() > 0)
        m_ikdtree->Delete_Point_Boxes(m_local_map.cub_to_rm);
    return;
}

void LidarProcessor::incrCloudMap()
{
    if (m_cloud_down_lidar->empty())
        return;
    const State &state = m_kf->x();
    size_t size = m_cloud_down_lidar->size();
    PointVec point_to_add;
    PointVec point_no_need_downsample;

    // 确保点云容器有足够的容量
    {
        std::lock_guard<std::mutex> lock(m_cloud_mutex);
        if (size > m_cloud_down_world->points.capacity())
        {
            m_cloud_down_world->points.resize(size);
            m_norm_vec->points.resize(size);
        }
        if (size > m_nearest_points.size())
        {
            m_nearest_points.resize(size);
            m_point_selected_flag.resize(size, false);
        }
    }

    for (size_t i = 0; i < size; i++)
    {
        const PointType &p = m_cloud_down_lidar->points[i];
        Eigen::Vector3d point(p.x, p.y, p.z);
        point = state.r_wi * (state.r_il * point + state.t_il) + state.t_wi;
        m_cloud_down_world->points.at(i).x = point(0);
        m_cloud_down_world->points.at(i).y = point(1);
        m_cloud_down_world->points.at(i).z = point(2);
        m_cloud_down_world->points.at(i).intensity = m_cloud_down_lidar->points.at(i).intensity;
        // 如果该点附近没有近邻点则需要添加到地图中
        if (m_nearest_points.at(i).empty())
        {
            point_to_add.push_back(m_cloud_down_world->points.at(i));
            continue;
        }

        const PointVec &points_near = m_nearest_points[i];
        bool need_add = true;
        PointType downsample_result, mid_point;
        mid_point.x = std::floor(m_cloud_down_world->points[i].x / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;
        mid_point.y = std::floor(m_cloud_down_world->points[i].y / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;
        mid_point.z = std::floor(m_cloud_down_world->points[i].z / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;

        // 如果该点所在的voxel没有点，则直接加入地图，且不需要降采样
        if (fabs(points_near[0].x - mid_point.x) > 0.5 * m_config.map_resolution && fabs(points_near[0].y - mid_point.y) > 0.5 * m_config.map_resolution && fabs(points_near[0].z - mid_point.z) > 0.5 * m_config.map_resolution)
        {
            point_no_need_downsample.push_back(m_cloud_down_world->points[i]);
            continue;
        }
        float dist = sq_dist(m_cloud_down_world->points[i], mid_point);

        for (int readd_i = 0; readd_i < m_config.near_search_num; readd_i++)
        {
            // 如果该点的近邻点较少，则需要加入到地图中
            if (points_near.size() < static_cast<size_t>(m_config.near_search_num))
                break;
            // 如果该点的近邻点距离voxel中心点的距离比该点距离voxel中心点更近，则不需要加入该点
            if (sq_dist(points_near[readd_i], mid_point) < dist)
            {
                need_add = false;
                break;
            }
        }
        if (need_add)
            point_to_add.push_back(m_cloud_down_world->points[i]);
    }
    m_ikdtree->Add_Points(point_to_add, true);
    m_ikdtree->Add_Points(point_no_need_downsample, false);
}

void LidarProcessor::initCloudMap(PointVec &point_vec)
{
    m_ikdtree->Build(point_vec);
}

void LidarProcessor::process(SyncPackage &package)
{
    if (m_config.scan_resolution > 0.0)
    {
        m_scan_filter.setInputCloud(package.cloud);
        m_scan_filter.filter(*m_cloud_down_lidar);
    }
    else
    {
        pcl::copyPointCloud(*package.cloud, *m_cloud_down_lidar);
    }

    trimCloudMap();

    // 确保容量足够，使用线程安全的方式
    size_t cloud_size = m_cloud_down_lidar->size();
    ensureCloudCapacity(cloud_size);

    m_kf->update();
    incrCloudMap();
}

void LidarProcessor::updateLossFunc(State &state, SharedState &share_data)
{
    size_t size = m_cloud_down_lidar->size();

    // 确保容器大小足够
    {
        std::lock_guard<std::mutex> lock(m_cloud_mutex);
        if (size > m_cloud_down_world->size())
        {
            m_cloud_down_world->points.resize(size);
            m_norm_vec->points.resize(size);
        }
        if (size > m_effect_cloud_lidar->points.capacity())
        {
            m_effect_cloud_lidar->points.reserve(size);
            m_effect_norm_vec->points.reserve(size);
        }
        if (size > m_nearest_points.size())
        {
            m_nearest_points.resize(size);
            m_point_selected_flag.resize(size, false);
        }
    }

    // 第一个并行化循环：点云变换和最近邻搜索
    #pragma omp parallel for schedule(dynamic, 64) if(size > 200)
    for (size_t i = 0; i < size; i++)
    {
        PointType &point_body = m_cloud_down_lidar->points.at(i);
        PointType &point_world = m_cloud_down_world->points.at(i);

        // 点云变换（无数据依赖，可以并行）
        Eigen::Vector3d point_body_vec(point_body.x, point_body.y, point_body.z);
        Eigen::Vector3d point_world_vec = state.r_wi * (state.r_il * point_body_vec + state.t_il) + state.t_wi;
        point_world.x = point_world_vec(0);
        point_world.y = point_world_vec(1);
        point_world.z = point_world_vec(2);
        point_world.intensity = point_body.intensity;

        // 最近邻搜索（ikd-tree 是线程安全的）
        std::vector<float> point_sq_dist(m_config.near_search_num);
        auto &points_near = m_nearest_points.at(i);
        m_ikdtree->Nearest_Search(point_world, m_config.near_search_num, points_near, point_sq_dist);

        // 初步筛选有效点
        if (points_near.size() >= static_cast<size_t>(m_config.near_search_num) &&
            point_sq_dist[m_config.near_search_num - 1] <= 5)
        {
            m_point_selected_flag[i] = true;
        }
        else
        {
            m_point_selected_flag[i] = false;
        }
    }

    // 第二个并行化循环：平面拟合和特征点筛选
    #pragma omp parallel for schedule(dynamic, 32) if(size > 200)
    for (size_t i = 0; i < size; i++)
    {
        if (!m_point_selected_flag[i])
            continue;

        const auto &points_near = m_nearest_points[i];
        const PointType &point_body = m_cloud_down_lidar->points.at(i);

        Eigen::Vector3d point_body_vec(point_body.x, point_body.y, point_body.z);
        Eigen::Vector3d point_world_vec = state.r_wi * (state.r_il * point_body_vec + state.t_il) + state.t_wi;

        Eigen::Vector4d pabcd;
        m_point_selected_flag[i] = false;

        // 平面拟合（计算密集型，适合并行）
        if (esti_plane(const_cast<PointVec&>(points_near), 0.1, pabcd))
        {
            double pd2 = pabcd(0) * point_world_vec(0) + pabcd(1) * point_world_vec(1) +
                        pabcd(2) * point_world_vec(2) + pabcd(3);
            double s = 1 - 0.9 * std::fabs(pd2) / std::sqrt(point_body_vec.norm());

            if (s > 0.9)
            {
                m_point_selected_flag[i] = true;
                m_norm_vec->points.at(i).x = pabcd(0);
                m_norm_vec->points.at(i).y = pabcd(1);
                m_norm_vec->points.at(i).z = pabcd(2);
                m_norm_vec->points.at(i).intensity = pd2;
            }
        }
    }

    // 收集有效特征点（串行执行，避免数据竞争）
    size_t effect_feat_num = 0;
    {
        std::lock_guard<std::mutex> lock(m_cloud_mutex);
        if (m_effect_cloud_lidar->points.size() < size)
        {
            m_effect_cloud_lidar->points.resize(size);
            m_effect_norm_vec->points.resize(size);
        }
    }

    for (size_t i = 0; i < size; i++)
    {
        if (!m_point_selected_flag[i])
            continue;
        m_effect_cloud_lidar->points[effect_feat_num] = m_cloud_down_lidar->points[i];
        m_effect_norm_vec->points[effect_feat_num] = m_norm_vec->points[i];
        effect_feat_num++;
    }

    if (effect_feat_num < 1)
    {
        share_data.valid = false;
        std::cerr << "NO Effective Points!" << std::endl;
        return;
    }

    share_data.valid = true;
    share_data.H.setZero();
    share_data.b.setZero();

    // 第三个并行化循环：雅可比矩阵计算和累加
    // 使用线程本地变量避免数据竞争
    Eigen::Matrix<double, 12, 12> H_total = Eigen::Matrix<double, 12, 12>::Zero();
    Eigen::Matrix<double, 12, 1> b_total = Eigen::Matrix<double, 12, 1>::Zero();

    #pragma omp parallel if(effect_feat_num > 100)
    {
        // 线程本地累加器
        Eigen::Matrix<double, 12, 12> H_local = Eigen::Matrix<double, 12, 12>::Zero();
        Eigen::Matrix<double, 12, 1> b_local = Eigen::Matrix<double, 12, 1>::Zero();

        #pragma omp for schedule(static, 32) nowait
        for (size_t i = 0; i < effect_feat_num; i++)
        {
            Eigen::Matrix<double, 1, 12> J;
            J.setZero();

            const PointType &laser_p = m_effect_cloud_lidar->points[i];
            const PointType &norm_p = m_effect_norm_vec->points[i];

            Eigen::Vector3d laser_p_vec(laser_p.x, laser_p.y, laser_p.z);
            Eigen::Vector3d norm_vec(norm_p.x, norm_p.y, norm_p.z);

            // 计算雅可比矩阵
            Eigen::Matrix<double, 1, 3> B = -norm_vec.transpose() * state.r_wi *
                                           Sophus::SO3d::hat(state.r_il * laser_p_vec + state.t_wi);
            J.block<1, 3>(0, 0) = B;
            J.block<1, 3>(0, 3) = norm_vec.transpose();

            if (m_config.esti_il)
            {
                Eigen::Matrix<double, 1, 3> C = -norm_vec.transpose() * state.r_wi * state.r_il *
                                               Sophus::SO3d::hat(laser_p_vec);
                Eigen::Matrix<double, 1, 3> D = norm_vec.transpose() * state.r_wi;
                J.block<1, 3>(0, 6) = C;
                J.block<1, 3>(0, 9) = D;
            }

            // 本地累加
            H_local += J.transpose() * m_config.lidar_cov_inv * J;
            b_local += J.transpose() * m_config.lidar_cov_inv * norm_p.intensity;
        }

        // 临界区：合并本地结果到全局结果
        #pragma omp critical
        {
            H_total += H_local;
            b_total += b_local;
        }
    }

    share_data.H = H_total;
    share_data.b = b_total;
}

CloudType::Ptr LidarProcessor::transformCloud(CloudType::Ptr inp, const M3D &r, const V3D &t)
{
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    transform.block<3, 3>(0, 0) = r.cast<float>();
    transform.block<3, 1>(0, 3) = t.cast<float>();
    CloudType::Ptr ret(new CloudType);
    pcl::transformPointCloud(*inp, *ret, transform);
    return ret;
}