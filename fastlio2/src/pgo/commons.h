#pragma once
#include "common_types.h"

// ============================================================================
// PGO Point Cloud Type Definitions
// ============================================================================
using PgoPointType = pcl::PointXYZI;
using PgoCloudType = pcl::PointCloud<PgoPointType>;
using PgoPointVec = std::vector<PgoPointType, Eigen::aligned_allocator<PgoPointType>>;

// ============================================================================
// PGO Specific Configuration
// ============================================================================
struct PgoConfig
{
    double key_pose_delta_deg = 10;
    double key_pose_delta_trans = 1.0;
    double loop_search_radius = 1.0;
    double loop_time_tresh = 60.0;
    double loop_score_tresh = 0.15;
    int loop_submap_half_range = 5;
    double submap_resolution = 0.1;
    double min_loop_detect_duration = 10.0;
};

// ============================================================================
// PGO Specific Data Structures
// ============================================================================
struct PoseWithTime {
    V3D t;
    M3D r;
    int32_t sec;
    uint32_t nsec;
    double second;
    void setTime(int32_t sec, uint32_t nsec);
};

struct CloudWithPose {
    PgoCloudType::Ptr cloud;
    PoseWithTime pose;
};

struct KeyPoseWithCloud
{
    M3D r_local;
    V3D t_local;
    M3D r_global;
    V3D t_global;
    double time;
    PgoCloudType::Ptr body_cloud;
};

struct LoopPair
{
    size_t source_id;
    size_t target_id;
    M3D r_offset;
    V3D t_offset;
    double score;
};