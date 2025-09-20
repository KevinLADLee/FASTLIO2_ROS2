#pragma once
#include "commons.h"
#include "ieskf.h"
#include "ikd_Tree.h"
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <mutex>
#include <rclcpp/rclcpp.hpp>


#ifdef MP_EN
#include <omp.h>
#endif


struct LocalMap
{
    bool initialed = false;
    BoxPointType local_map_corner;
    Vec<BoxPointType> cub_to_rm;
};

class LidarProcessor
{
public:
    LidarProcessor(Config &config, std::shared_ptr<IESKF> kf);

    void trimCloudMap();

    void incrCloudMap();

    void initCloudMap(PointVec &point_vec);

    void process(SyncPackage &package);

    void updateLossFunc(State &state, SharedState &share_data);

    void setNumThreads(int num_threads)
    {
#ifdef MP_EN
        omp_set_num_threads(num_threads);
        RCLCPP_INFO(rclcpp::get_logger("LidarProcessor"), "OpenMP enabled with %d threads", num_threads);
#else
        RCLCPP_WARN(rclcpp::get_logger("LidarProcessor"), "OpenMP not available, single-threaded execution");
#endif
    }

    static CloudType::Ptr transformCloud(CloudType::Ptr inp, const M3D &r, const V3D &t);
    M3D r_wl() { return m_kf->x().r_wi * m_kf->x().r_il; }
    V3D t_wl() { return m_kf->x().t_wi + m_kf->x().r_wi * m_kf->x().t_il; }

private:
    // 新增：初始化点云容器
    void initializeCloudContainers(size_t initial_capacity);

    // 新增：确保点云容器有足够的容量
    void ensureCloudCapacity(size_t required_size);

    Config m_config;
    LocalMap m_local_map;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<KD_TREE<PointType>> m_ikdtree;

    // 新增：互斥锁保护点云数据结构
    mutable std::mutex m_cloud_mutex;

    CloudType::Ptr m_cloud_lidar;
    CloudType::Ptr m_cloud_down_lidar;
    CloudType::Ptr m_cloud_down_world;
    std::vector<bool> m_point_selected_flag;
    CloudType::Ptr m_norm_vec;
    CloudType::Ptr m_effect_cloud_lidar;
    CloudType::Ptr m_effect_norm_vec;
    std::vector<PointVec> m_nearest_points;
    pcl::VoxelGrid<PointType> m_scan_filter;

    // 新增：当前容量追踪
    size_t m_current_capacity;
};