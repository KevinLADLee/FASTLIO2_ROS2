#include "utils.h"

#include <cmath>
#include <pcl/filters/impl/filter.hpp>

// Conditional includes for different lidar types
#ifdef LIVOX_LIDAR_EN
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif  


#ifdef LIVOX_LIDAR_EN
/**
 * Convert Livox CustomMsg to PCL PointCloud format
 *
 * @param msg Livox custom message containing point cloud data
 * @param filter_num Downsampling factor (process every Nth point)
 * @param min_range Minimum valid range for points (meters)
 * @param max_range Maximum valid range for points (meters)
 * @return PCL point cloud with XYZI Normal format
 */
pcl::PointCloud<pcl::PointXYZINormal>::Ptr Utils::livox2PCL(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg, int filter_num, double min_range, double max_range)
{
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZINormal>);
    int point_num = msg->point_num;
    cloud->reserve(point_num / filter_num + 1);

    const float min_range_sq = min_range * min_range;
    const float max_range_sq = max_range * max_range;

    for (int i = 0; i < point_num; i += filter_num)
    {
        // Filter points: only process valid points (line < 4) with proper tag values
        if ((msg->points[i].line < 4) && ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00))
        {
            float x = msg->points[i].x;
            float y = msg->points[i].y;
            float z = msg->points[i].z;

            // Range filtering
            float range_sq = x * x + y * y + z * z;
            if (range_sq < min_range_sq || range_sq > max_range_sq)
                continue;

            pcl::PointXYZINormal p;
            p.x = x;
            p.y = y;
            p.z = z;
            p.intensity = msg->points[i].reflectivity;
            p.curvature = msg->points[i].offset_time / 1000000.0f; // Convert to seconds
            cloud->push_back(p);
        }
    }
    return cloud;
}
#endif


/**
 * Convert PointCloud2 message to PCL format (primarily for Hesai lidar)
 *
 * @param msg ROS PointCloud2 message
 * @param filter_num Downsampling factor (process every Nth point)
 * @param min_range Minimum valid range for points (meters)
 * @param max_range Maximum valid range for points (meters)
 * @param has_time Whether the point cloud contains timestamp information
 * @param time_field Field name containing timestamp data
 * @param time_unit Time unit ("s", "us", "ns")
 * @return PCL point cloud with XYZI Normal format
 */
pcl::PointCloud<pcl::PointXYZINormal>::Ptr Utils::pc2ToPCL(
    const sensor_msgs::msg::PointCloud2::SharedPtr& msg,
    int filter_num, double min_range, double max_range,
    bool has_time, const std::string& time_field, const std::string& time_unit)
{
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZINormal>);
    pcl::PointCloud<HesaiPointXYZIRT>::Ptr tmpHesaiCloudIn(new pcl::PointCloud<HesaiPointXYZIRT>);

    // Convert ROS message to PCL format
    pcl::moveFromROSMsg(*msg, *tmpHesaiCloudIn);

    // Remove NaN points for data integrity
    std::vector<int> indices;
    pcl::removeNaNFromPointCloud(*tmpHesaiCloudIn, *tmpHesaiCloudIn, indices);

    // Copy header information
    cloud->header = tmpHesaiCloudIn->header;
    cloud->is_dense = tmpHesaiCloudIn->is_dense;

    // Get reference timestamp for relative time calculation
    auto time_begin = tmpHesaiCloudIn->points[0].timestamp;
    const size_t n = tmpHesaiCloudIn->size();
    cloud->reserve(n / filter_num + 1);

    const float min_range_sq = min_range * min_range;
    const float max_range_sq = max_range * max_range;

    // Process points with downsampling and range filtering
    for (size_t i = 0; i < n; i += filter_num)
    {
        const auto& pt = tmpHesaiCloudIn->points[i];
        const float range_sq = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;

        // Skip points outside valid range
        if (range_sq < min_range_sq || range_sq > max_range_sq)
            continue;

        pcl::PointXYZINormal p;
        // Coordinate transformation for Hesai specific coordinate system
        p.x = pt.y * -1.0f;  // Transform y to x with sign flip
        p.y = pt.x;          // Transform x to y
        p.z = pt.z;          // Keep z unchanged
        p.intensity = pt.intensity;
        p.curvature = (pt.timestamp - time_begin) * 1e-6f; // Convert to seconds
        cloud->push_back(p);
    }

    return cloud;
}


/**
 * Convert ROS header timestamp to seconds (double precision)
 *
 * @param header ROS message header containing timestamp
 * @return Timestamp in seconds as double precision value
 */
double Utils::getSec(std_msgs::msg::Header &header)
{
    return static_cast<double>(header.stamp.sec) + static_cast<double>(header.stamp.nanosec) * 1e-9;
}

/**
 * Convert seconds (double precision) to ROS Time message
 *
 * @param sec Timestamp in seconds
 * @return ROS Time message with sec and nanosec fields
 */
builtin_interfaces::msg::Time Utils::getTime(const double &sec)
{
    builtin_interfaces::msg::Time time_msg;
    time_msg.sec = static_cast<int32_t>(sec);
    time_msg.nanosec = static_cast<uint32_t>((sec - time_msg.sec) * 1e9);
    return time_msg;
}
