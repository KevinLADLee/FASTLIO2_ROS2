#pragma once
#include <iomanip>
#include <iostream>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <std_msgs/msg/header.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <builtin_interfaces/msg/time.hpp>

// Conditional includes for different lidar types
#ifdef LIVOX_LIDAR_EN
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif

#define RESET "\033[0m"
#define BLACK "\033[30m"  /* Black */
#define RED "\033[31m"    /* Red */
#define GREEN "\033[32m"  /* Green */
#define YELLOW "\033[33m" /* Yellow */
#define BLUE "\033[34m"   /* Blue */
#define PURPLE "\033[35m" /* Purple */
#define CYAN "\033[36m"   /* Cyan */
#define WHITE "\033[37m"  /* White */


// Point structure for Hesai lidar
struct HesaiPointXYZIRT {
    PCL_ADD_POINT4D
    float intensity;
    double timestamp;
    uint16_t ring;                      ///< laser ring number
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW // make sure our new allocators are aligned
} EIGEN_ALIGN16;

POINT_CLOUD_REGISTER_POINT_STRUCT(HesaiPointXYZIRT,
(float, x, x) (float, y, y) (float, z, z) (float, intensity, intensity)
(double, timestamp, timestamp)
(uint16_t, ring, ring)
)

class Utils
{
public:
    // Time conversion utilities
    static double getSec(std_msgs::msg::Header &header);
    static builtin_interfaces::msg::Time getTime(const double& sec);

    // Lidar point cloud conversion functions

    // Convert Hesai PointCloud2 message to PCL format
    static pcl::PointCloud<pcl::PointXYZINormal>::Ptr pc2ToPCL(
        const sensor_msgs::msg::PointCloud2::SharedPtr& msg,
        int filter_num,
        double min_range,
        double max_range,
        bool has_time = true,
        const std::string& time_field = "time",
        const std::string& time_unit  = "s"   // "s" | "us" | "ns"
    );

    // Convert Livox CustomMsg to PCL format (enabled when LIVOX_LIDAR_EN is defined)
#ifdef LIVOX_LIDAR_EN
    static pcl::PointCloud<pcl::PointXYZINormal>::Ptr livox2PCL(
        const livox_ros_driver2::msg::CustomMsg::SharedPtr msg,
        int filter_num,
        double min_range = 0.5,
        double max_range = 20.0
    );
#endif
};