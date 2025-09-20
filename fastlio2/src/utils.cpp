#include "utils.h"

#include <cmath>
#include <pcl/filters/impl/filter.hpp>  


// pcl::PointCloud<pcl::PointXYZINormal>::Ptr Utils::livox2PCL(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg, int filter_num, double min_range, double max_range)
// {
//     pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZINormal>);
//     int point_num = msg->point_num;
//     cloud->reserve(point_num / filter_num + 1);
//     for (int i = 0; i < point_num; i += filter_num)
//     {
//         if ((msg->points[i].line < 4) && ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00))
//         {

//             float x = msg->points[i].x;
//             float y = msg->points[i].y;
//             float z = msg->points[i].z;
//             if (x * x + y * y + z * z < min_range * min_range || x * x + y * y + z * z > max_range * max_range)
//                 continue;
//             pcl::PointXYZINormal p;
//             p.x = x;
//             p.y = y;
//             p.z = z;
//             p.intensity = msg->points[i].reflectivity;
//             p.curvature = msg->points[i].offset_time / 1000000.0f;
//             cloud->push_back(p);
//         }
//     }
//     return cloud;
// }


pcl::PointCloud<pcl::PointXYZINormal>::Ptr Utils::pc2ToPCL(
    const sensor_msgs::msg::PointCloud2::SharedPtr& msg,
    int filter_num, double min_range, double max_range,
    bool has_time, const std::string& time_field, const std::string& time_unit)
{
    // TODO: Only support Hesai now, need to support Velodyne later
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZINormal>);
    pcl::PointCloud<HesaiPointXYZIRT>::Ptr tmpHesaiCloudIn(new pcl::PointCloud<HesaiPointXYZIRT>); 

    pcl::moveFromROSMsg(*msg, *tmpHesaiCloudIn);

    // Deal with NaN
    std::vector<int> indices;
    pcl::removeNaNFromPointCloud(*tmpHesaiCloudIn, *tmpHesaiCloudIn, indices);

    cloud->header = tmpHesaiCloudIn->header;
    cloud->is_dense = tmpHesaiCloudIn->is_dense;
    auto time_begin = tmpHesaiCloudIn->points[0].timestamp;
    const size_t n = tmpHesaiCloudIn->size();
    cloud->reserve(n / filter_num + 1);
    const float min_range_sq = min_range * min_range;
    const float max_range_sq = max_range * max_range;
    for (size_t i = 0; i < n; i += filter_num)
    {
        const auto& pt = tmpHesaiCloudIn->points[i];
        const float range_sq = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
        if (range_sq < min_range_sq || range_sq > max_range_sq)
            continue;
        pcl::PointXYZINormal p;
        p.x = pt.y * -1.0f;
        p.y = pt.x;
        p.z = pt.z;
        p.intensity = pt.intensity;
        p.curvature = (pt.timestamp - time_begin) * 1e-6f;
        cloud->push_back(p);
    }

    return cloud;
}


double Utils::getSec(std_msgs::msg::Header &header)
{
    return static_cast<double>(header.stamp.sec) + static_cast<double>(header.stamp.nanosec) * 1e-9;
}
builtin_interfaces::msg::Time Utils::getTime(const double &sec)
{
    builtin_interfaces::msg::Time time_msg;
    time_msg.sec = static_cast<int32_t>(sec);
    time_msg.nanosec = static_cast<uint32_t>((sec - time_msg.sec) * 1e9);
    return time_msg;
}
