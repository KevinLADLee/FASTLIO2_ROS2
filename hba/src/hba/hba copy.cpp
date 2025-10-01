#include "hba.h"
#include <omp.h>
HBA::HBA(const HBAConfig config) : m_config(config)
{
    m_poses.clear();
    m_clouds.clear();
    m_lbas.clear();
}
void HBA::insert(pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud, const Pose &pose)
{
    m_clouds.push_back(cloud);
    m_poses.push_back(pose);
}
void HBA::optimize()
{
    m_levels = calcLevels();
    gtsam::Values initial_estimates;
    gtsam::LevenbergMarquardtParams lm_params;
    gtsam::NonlinearFactorGraph graph;

    // Initialize LBA hierarchy with proper sizing
    Vec<Vec<BLAM>>().swap(m_lbas);
    m_lbas.resize(m_levels, Vec<BLAM>());

    Vec<pcl::PointCloud<pcl::PointXYZI>::Ptr> clouds = m_clouds;
    Vec<Pose> poses = m_poses;
    initial_estimates.clear();
    graph.resize(0);

    std::cout << "INIT POSE ESTIMATE" << std::endl;
    for (size_t j = 0; j < m_poses.size(); j++)
    {
        initial_estimates.insert(j, gtsam::Pose3(gtsam::Rot3(poses[j].r), gtsam::Point3(poses[j].t)));
    }

    std::cout << "CONSTRUCT HIERARCHY" << std::endl;
    for (int level = 0; level < m_levels; level++)
    {
        constructHierarchy(clouds, poses, level);
        std::cout << "LBA OPTIMIZE LEVEL: " << level << std::endl;

        updateCloudsAndPose(clouds, poses, level);
    }

    Vec<std::pair<size_t, size_t>> between_factors_id;
    Vec<Pose> between_factors_pose;
    Vec<M6D> between_factors_info;
    getAllFactors(between_factors_id, between_factors_pose, between_factors_info);

    // Reserve space for factors to avoid reallocations
    graph.reserve(between_factors_id.size());

    std::cout << "CONSTRUCT BETWEEN FACTORS" << std::endl;
    for (size_t j = 0; j < between_factors_id.size(); j++)
    {
        gtsam::BetweenFactor<gtsam::Pose3> between_factor(between_factors_id[j].first,
                                                          between_factors_id[j].second,
                                                          gtsam::Pose3(gtsam::Rot3(between_factors_pose[j].r), gtsam::Point3(between_factors_pose[j].t)),
                                                          gtsam::noiseModel::Gaussian::Information(between_factors_info[j]));
        graph.add(between_factor);
    }

    gtsam::LevenbergMarquardtOptimizer optimizer(graph, initial_estimates, lm_params);

    std::cout << "LM OPTIMIZE " << std::endl;
    gtsam::Values result = optimizer.optimize();

    std::cout << "UPDATE POSE ESTIMATE" << std::endl;
    for (size_t j = 0; j < m_poses.size(); j++)
    {
        gtsam::Pose3 pose = result.at<gtsam::Pose3>(j);
        m_poses[j].t = pose.translation().matrix().cast<double>();
        m_poses[j].r = pose.rotation().matrix().cast<double>();
    }
}
void HBA::updateCloudsAndPose(Vec<pcl::PointCloud<pcl::PointXYZI>::Ptr> &clouds, Vec<Pose> &poses, int level)
{
    // Reserve space to avoid reallocations
    const size_t expected_size = m_lbas[level].size();
    clouds.clear();
    poses.clear();
    clouds.reserve(expected_size);
    poses.reserve(expected_size);

    // Use parallel processing for downsampling if enabled
    if (m_config.down_sample > 0.0)
    {
        #pragma omp parallel for schedule(static)
        for (size_t i = 0; i < m_lbas[level].size(); ++i)
        {
            BLAM &lba = m_lbas[level][i];
            pcl::PointCloud<pcl::PointXYZI>::Ptr cloud = lba.getLocalCloud();

            pcl::VoxelGrid<pcl::PointXYZI> voxel_grid;
            voxel_grid.setLeafSize(m_config.down_sample, m_config.down_sample, m_config.down_sample);
            voxel_grid.setInputCloud(cloud);
            voxel_grid.filter(*cloud);

            #pragma omp critical
            {
                poses.push_back(lba.poses()[0]);
                clouds.push_back(cloud);
            }
        }
    }
    else
    {
        // No downsampling - sequential is fine
        for (BLAM &lba : m_lbas[level])
        {
            poses.push_back(lba.poses()[0]);
            clouds.push_back(lba.getLocalCloud());
        }
    }
}
void HBA::constructHierarchy(Vec<pcl::PointCloud<pcl::PointXYZI>::Ptr> &clouds, Vec<Pose> &poses, int level)
{
    BLAMConfig config;
    config.voxel_size = m_config.voxel_size;
    config.max_iter = m_config.ba_max_iter;
    config.max_layer = m_config.max_layer;
    config.min_point_num = m_config.min_point_num;

    // Set OpenMP thread count if specified
    if (m_config.num_threads > 0)
    {
        omp_set_num_threads(m_config.num_threads);
    }

    // Calculate number of windows
    const size_t num_windows = (clouds.size() + m_config.stride - 1) / m_config.stride;
    m_lbas[level].resize(num_windows, BLAM(config));

    // Use parallel processing if not disabled
    if (m_config.num_threads != -1)
    {
        // Parallel processing of windows
        #pragma omp parallel for schedule(dynamic)
        for (size_t window_idx = 0; window_idx < num_windows; ++window_idx)
        {
            const size_t start_idx = window_idx * m_config.stride;
            const size_t end_idx = std::min(start_idx + m_config.window_size, clouds.size());

            // Skip if window is too small
            if (end_idx <= start_idx) continue;

            BLAM &blam = m_lbas[level][window_idx];

            // Insert points into this window's BLAM
            for (size_t idx = start_idx; idx < end_idx; ++idx)
            {
                // Check if cloud has sufficient points for processing
                if (clouds[idx]->size() < static_cast<size_t>(config.min_point_num))
                    continue;

                blam.insert(clouds[idx], poses[idx]);
            }

            // Only optimize if we have enough data
            if (blam.poses().size() >= 2)
            {
                blam.optimize();
            }
        }
    }
    else
    {
        // Sequential processing (original behavior)
        for (size_t window_idx = 0; window_idx < num_windows; ++window_idx)
        {
            const size_t start_idx = window_idx * m_config.stride;
            const size_t end_idx = std::min(start_idx + m_config.window_size, clouds.size());

            if (end_idx <= start_idx) continue;

            BLAM &blam = m_lbas[level][window_idx];

            for (size_t idx = start_idx; idx < end_idx; ++idx)
            {
                if (clouds[idx]->size() < static_cast<size_t>(config.min_point_num))
                    continue;

                blam.insert(clouds[idx], poses[idx]);
            }

            if (blam.poses().size() >= 2)
            {
                blam.optimize();
            }
        }
    }

    // Remove empty BLAMs
    m_lbas[level].erase(
        std::remove_if(m_lbas[level].begin(), m_lbas[level].end(),
                      [](BLAM& blam) { return blam.poses().empty(); }),
        m_lbas[level].end());
}
void HBA::getAllFactors(Vec<std::pair<size_t, size_t>> &ids, Vec<Pose> &poses, Vec<M6D> &infos)
{
    for (size_t level_idx = 0; level_idx < static_cast<size_t>(m_levels); level_idx++)
    {
        for (size_t stride_idx = 0; stride_idx < m_lbas[level_idx].size(); stride_idx++)
        {
            BLAM &blam = m_lbas[level_idx][stride_idx];
            for (size_t pose_idx = 0; pose_idx < blam.poses().size() - 1; pose_idx++)
            {
                size_t from = pose_idx + stride_idx * m_config.stride;
                size_t to = pose_idx + 1 + stride_idx * m_config.stride;
                from = from * std::pow(m_config.stride, level_idx);
                to = to * std::pow(m_config.stride, level_idx);
                ids.emplace_back(std::make_pair(from, to));
                Pose &pose_from = blam.poses()[pose_idx];
                Pose &pose_to = blam.poses()[pose_idx + 1];
                Pose pose_fc;
                pose_fc.r = pose_from.r.transpose() * pose_to.r;
                pose_fc.t = pose_from.r.transpose() * (pose_to.t - pose_from.t);
                // std::cout << "level: " << level_idx << " from: " << from << " to: " << to << std::endl;
                poses.push_back(pose_fc);
                infos.push_back(blam.H().block<6, 6>(6 * pose_idx, 6 * (pose_idx + 1)));
            }
        }
    }
}
int HBA::calcLevels()
{

    assert(m_poses.size() > 0 && m_config.window_size > 0 && m_config.stride > 0);
    return static_cast<int>(0.5 * std::log(3.0 * std::pow(static_cast<double>(m_poses.size()), 2) * (std::pow(m_config.stride, 3) - m_config.stride) / std::pow(static_cast<double>(m_config.window_size), 3)) / std::log(m_config.stride));
}
pcl::PointCloud<pcl::PointXYZI>::Ptr HBA::getMapPoints()
{
    pcl::PointCloud<pcl::PointXYZI>::Ptr ret(new pcl::PointCloud<pcl::PointXYZI>);
    for (size_t i = 0; i < m_poses.size(); i++)
    {
        Pose &pose = m_poses[i];
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud = m_clouds[i];
        pcl::PointCloud<pcl::PointXYZI>::Ptr transformed(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::transformPointCloud(*cloud, *transformed, pose.t, Eigen::Quaterniond(pose.r));
        *ret += *transformed;
    }
    return ret;
}
void HBA::writePoses(const std::string &path)
{
    std::ofstream txt_file(path);
    for (size_t i = 0; i < m_poses.size(); i++)
    {
        Pose &pose = m_poses[i];
        V3D t = pose.t;
        Eigen::Quaterniond q(pose.r);
        txt_file << t.x() << " " << t.y() << " " << t.z() << " " << q.w() << " " << q.x() << " " << q.y() << " " << q.z() << std::endl;
    }
    txt_file.close();
}