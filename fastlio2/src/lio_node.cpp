#include <mutex>
#include <vector>
#include <queue>
#include <memory>
#include <iostream>
#include <chrono>
// #include <filesystem>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

// Conditional includes for different lidar types
#ifdef LIVOX_LIDAR_EN
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif

#include "utils.h"
#include "map_builder/commons.h"
#include "map_builder/map_builder.h"

#ifdef PGO_EN
#include "pgo/commons.h"
#include "pgo/simple_pgo.h"
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <queue>
#include <thread>
#include <atomic>
#include <condition_variable>
#endif

#include <pcl_conversions/pcl_conversions.h>
#include "tf2_ros/transform_broadcaster.h"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;
struct NodeConfig
{
    std::string imu_topic = "/livox/imu";
    std::string lidar_topic = "/livox/lidar";
    std::string lidar_type = "livox"; // livox | hesai | velody
    std::string body_frame = "body";
    std::string world_frame = "lidar";
    bool print_time_cost = false;

    // PGO parameters
    bool enable_pgo = false;
    std::string map_frame = "map";
#ifdef PGO_EN
    PgoConfig pgo_config;
#endif
};

struct StateData
{
    bool lidar_pushed = false;
    std::mutex imu_mutex;
    std::mutex lidar_mutex;
    std::mutex package_mutex;  // 新增：保护同步包处理
    std::mutex path_mutex;     // 新增：保护路径数据
    double last_lidar_time = -1.0;
    double last_imu_time = -1.0;
    std::deque<IMUData> imu_buffer;
    std::deque<std::pair<double, pcl::PointCloud<pcl::PointXYZINormal>::Ptr>> lidar_buffer;
    nav_msgs::msg::Path path;
    bool processing = false;   // 新增：标记是否正在处理数据

#ifdef PGO_EN
    // PGO thread management
    std::mutex pgo_mutex;
    std::queue<CloudWithPose> pgo_buffer;
    std::thread pgo_thread;
    std::atomic<bool> pgo_thread_running{false};
    std::condition_variable pgo_cv;
#endif
};

class LIONode : public rclcpp::Node
{
public:
    LIONode() : Node("lio_node")
    {
        RCLCPP_INFO(this->get_logger(), "LIO Node Started");
        loadParameters();

        cbg_timer_  = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        cbg_imu_    = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        cbg_lidar_  = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        cbg_service_= this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        imu_sub_options_.callback_group = cbg_imu_;
        lidar_sub_options_.callback_group = cbg_lidar_;

        m_imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(m_node_config.imu_topic, 10, std::bind(&LIONode::imuCB, this, std::placeholders::_1), imu_sub_options_);

        // Setup lidar subscription based on configured type
        if (m_node_config.lidar_type == "livox")
        {
            RCLCPP_INFO(this->get_logger(), "Lidar Type: Livox");
#ifdef LIVOX_LIDAR_EN
            m_livox_lidar_sub = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(m_node_config.lidar_topic, 10, std::bind(&LIONode::lidarCB, this, std::placeholders::_1), lidar_sub_options_);
#else
            RCLCPP_ERROR(this->get_logger(), "Livox support not compiled! Please define LIVOX_LIDAR_EN and ensure livox_ros_driver2 is available.");
#endif
        }
        else if (m_node_config.lidar_type == "hesai"){
            RCLCPP_INFO(this->get_logger(), "Lidar Type: Hesai");
            m_lidar_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(m_node_config.lidar_topic, 10, std::bind(&LIONode::lidarPc2CB, this, std::placeholders::_1), lidar_sub_options_);
        }
        else {
            RCLCPP_ERROR(this->get_logger(), "Unsupported lidar type: %s. Supported types: 'livox', 'hesai'", m_node_config.lidar_type.c_str());
        }

        m_body_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", 10000);
        m_world_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("world_cloud", 10000);
        m_path_pub = this->create_publisher<nav_msgs::msg::Path>("lio_path", 10000);
        m_odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("lio_odom", 10000);
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

        {
            std::lock_guard<std::mutex> lock(m_state_data.path_mutex);
            m_state_data.path.poses.clear();
            m_state_data.path.header.frame_id = m_node_config.world_frame;
        }

        m_kf = std::make_shared<IESKF>();
        m_builder = std::make_shared<MapBuilder>(m_builder_config, m_kf);
        m_timer = this->create_wall_timer(20ms, std::bind(&LIONode::timerCB, this), cbg_timer_);

#ifdef PGO_EN
        // Initialize PGO if enabled
        if (m_node_config.enable_pgo) {
            m_pgo = std::make_shared<SimplePGO>(m_node_config.pgo_config);
            m_loop_marker_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("pgo/loop_markers", 1000);

            // Start PGO thread
            m_state_data.pgo_thread_running = true;
            m_state_data.pgo_thread = std::thread(&LIONode::pgoThreadFunction, this);

            RCLCPP_INFO(this->get_logger(), "PGO thread started successfully");
        }
#endif
    }

#ifdef PGO_EN
    ~LIONode() {
        // Clean shutdown of PGO thread
        if (m_node_config.enable_pgo && m_state_data.pgo_thread_running) {
            m_state_data.pgo_thread_running = false;
            m_state_data.pgo_cv.notify_all();
            if (m_state_data.pgo_thread.joinable()) {
                m_state_data.pgo_thread.join();
            }
            RCLCPP_INFO(this->get_logger(), "PGO thread stopped");
        }
    }
#endif

    void loadParameters()
    {
        // Declare and get parameters from ROS2 parameter server
        this->declare_parameter("config_path", "");
        std::string config_path;
        this->get_parameter<std::string>("config_path", config_path);

        YAML::Node config = YAML::LoadFile(config_path);
        if (!config)
        {
            RCLCPP_WARN(this->get_logger(), "FAIL TO LOAD YAML FILE!");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "LOAD FROM YAML CONFIG PATH: %s", config_path.c_str());

        m_node_config.imu_topic = config["imu_topic"].as<std::string>();
        m_node_config.lidar_topic = config["lidar_topic"].as<std::string>();
        m_node_config.lidar_type = config["lidar_type"].as<std::string>();
        m_builder_config.imu_unit = config["imu_unit"].as<std::string>();
        m_node_config.body_frame = config["body_frame"].as<std::string>();
        m_node_config.world_frame = config["world_frame"].as<std::string>();
        m_node_config.print_time_cost = config["print_time_cost"].as<bool>();

        m_builder_config.lidar_filter_num = config["lidar_filter_num"].as<int>();
        m_builder_config.lidar_min_range = config["lidar_min_range"].as<double>();
        m_builder_config.lidar_max_range = config["lidar_max_range"].as<double>();
        m_builder_config.scan_resolution = config["scan_resolution"].as<double>();
        m_builder_config.map_resolution = config["map_resolution"].as<double>();
        m_builder_config.cube_len = config["cube_len"].as<double>();
        m_builder_config.det_range = config["det_range"].as<double>();
        m_builder_config.move_thresh = config["move_thresh"].as<double>();
        m_builder_config.na = config["na"].as<double>();
        m_builder_config.ng = config["ng"].as<double>();
        m_builder_config.nba = config["nba"].as<double>();
        m_builder_config.nbg = config["nbg"].as<double>();

        m_builder_config.imu_init_num = config["imu_init_num"].as<int>();
        m_builder_config.near_search_num = config["near_search_num"].as<int>();
        m_builder_config.ieskf_max_iter = config["ieskf_max_iter"].as<int>();
        m_builder_config.gravity_align = config["gravity_align"].as<bool>();
        m_builder_config.esti_il = config["esti_il"].as<bool>();
        std::vector<double> t_il_vec = config["t_il"].as<std::vector<double>>();
        std::vector<double> r_il_vec = config["r_il"].as<std::vector<double>>();
        m_builder_config.t_il << t_il_vec[0], t_il_vec[1], t_il_vec[2];
        m_builder_config.r_il << r_il_vec[0], r_il_vec[1], r_il_vec[2], r_il_vec[3], r_il_vec[4], r_il_vec[5], r_il_vec[6], r_il_vec[7], r_il_vec[8];
        m_builder_config.lidar_cov_inv = config["lidar_cov_inv"].as<double>();

        // Load PGO parameters
        m_node_config.enable_pgo = config["enable_pgo"].as<bool>();
        m_node_config.map_frame = config["map_frame"].as<std::string>();

#ifdef PGO_EN
        if (m_node_config.enable_pgo) {
            m_node_config.pgo_config.key_pose_delta_deg = config["key_pose_delta_deg"].as<double>();
            m_node_config.pgo_config.key_pose_delta_trans = config["key_pose_delta_trans"].as<double>();
            m_node_config.pgo_config.loop_search_radius = config["loop_search_radius"].as<double>();
            m_node_config.pgo_config.loop_time_tresh = config["loop_time_tresh"].as<double>();
            m_node_config.pgo_config.loop_score_tresh = config["loop_score_tresh"].as<double>();
            m_node_config.pgo_config.loop_submap_half_range = config["loop_submap_half_range"].as<int>();
            m_node_config.pgo_config.submap_resolution = config["submap_resolution"].as<double>();
            m_node_config.pgo_config.min_loop_detect_duration = config["min_loop_detect_duration"].as<double>();
            RCLCPP_INFO(this->get_logger(), "PGO is enabled");
        }
#endif
    }

    void imuCB(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(m_state_data.imu_mutex);
        double timestamp = Utils::getSec(msg->header);
        if (timestamp < m_state_data.last_imu_time)
        {
            RCLCPP_WARN(this->get_logger(), "IMU Message is out of order");
            std::deque<IMUData>().swap(m_state_data.imu_buffer);
        }

        if(m_builder_config.imu_unit == "g"){
            // LOG Once for notice
            RCLCPP_INFO_ONCE(this->get_logger(), "IMU unit is set to 'g', converting to m/s^2 by multiplying 9.81");
            m_state_data.imu_buffer.emplace_back(V3D(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z) * 9.81,
                                             V3D(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z),
                                             timestamp);
        }else if(m_builder_config.imu_unit == "m/s2")
        {
            m_state_data.imu_buffer.emplace_back(V3D(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z),
                                                 V3D(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z),
                                                 timestamp);
        }

        m_state_data.last_imu_time = timestamp;
    }

#ifdef LIVOX_LIDAR_EN
    /**
     * Callback for Livox lidar messages
     * Converts Livox CustomMsg to PCL format and adds to processing buffer
     */
    void lidarCB(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
    {
        CloudType::Ptr cloud = Utils::livox2PCL(msg, m_builder_config.lidar_filter_num, m_builder_config.lidar_min_range, m_builder_config.lidar_max_range);
        std::lock_guard<std::mutex> lock(m_state_data.lidar_mutex);
        double timestamp = Utils::getSec(msg->header);

        // Check for out-of-order messages
        if (timestamp < m_state_data.last_lidar_time)
        {
            RCLCPP_WARN(this->get_logger(), "Lidar Message is out of order");
            std::deque<std::pair<double, pcl::PointCloud<pcl::PointXYZINormal>::Ptr>>().swap(m_state_data.lidar_buffer);
        }

        // Add to processing buffer
        m_state_data.lidar_buffer.emplace_back(timestamp, cloud);
        m_state_data.last_lidar_time = timestamp;
    }
#endif

    /**
     * Callback for Hesai lidar messages (PointCloud2 format)
     * Converts ROS PointCloud2 to PCL format and adds to processing buffer
     */
    void lidarPc2CB(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        CloudType::Ptr cloud = Utils::pc2ToPCL(msg, m_builder_config.lidar_filter_num, m_builder_config.lidar_min_range, m_builder_config.lidar_max_range);
        std::lock_guard<std::mutex> lock(m_state_data.lidar_mutex);
        double timestamp = Utils::getSec(msg->header);

        // Check for out-of-order messages
        if (timestamp < m_state_data.last_lidar_time)
        {
            RCLCPP_WARN(this->get_logger(), "Lidar Message is out of order");
            std::deque<std::pair<double, pcl::PointCloud<pcl::PointXYZINormal>::Ptr>>().swap(m_state_data.lidar_buffer);
        }

        // Add to processing buffer
        m_state_data.lidar_buffer.emplace_back(timestamp, cloud);
        m_state_data.last_lidar_time = timestamp;
    }

    bool syncPackage()
    {
        std::lock_guard<std::mutex> imu_lock(m_state_data.imu_mutex);
        std::lock_guard<std::mutex> lidar_lock(m_state_data.lidar_mutex);

        if (m_state_data.imu_buffer.empty() || m_state_data.lidar_buffer.empty())
            return false;

        if (!m_state_data.lidar_pushed)
        {
            m_package.cloud = m_state_data.lidar_buffer.front().second;
            std::sort(m_package.cloud->points.begin(), m_package.cloud->points.end(), [](PointType &p1, PointType &p2)
                      { return p1.curvature < p2.curvature; });
            m_package.cloud_start_time = m_state_data.lidar_buffer.front().first;
            m_package.cloud_end_time = m_package.cloud_start_time + m_package.cloud->points.back().curvature / 1000.0;
            m_state_data.lidar_pushed = true;
        }
        if (m_state_data.last_imu_time < m_package.cloud_end_time)
            return false;

        Vec<IMUData>().swap(m_package.imus);
        while (!m_state_data.imu_buffer.empty() && m_state_data.imu_buffer.front().time < m_package.cloud_end_time)
        {
            m_package.imus.emplace_back(m_state_data.imu_buffer.front());
            m_state_data.imu_buffer.pop_front();
        }
        m_state_data.lidar_buffer.pop_front();
        m_state_data.lidar_pushed = false;
        return true;
    }

    void publishCloud(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub, CloudType::Ptr cloud, std::string frame_id, const double &time)
    {
        if (pub->get_subscription_count() <= 0)
            return;
        sensor_msgs::msg::PointCloud2 cloud_msg;
        pcl::toROSMsg(*cloud, cloud_msg);
        cloud_msg.header.frame_id = frame_id;
        cloud_msg.header.stamp = Utils::getTime(time);
        pub->publish(cloud_msg);
    }

    void publishOdometry(rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub, std::string frame_id, std::string child_frame, const double &time)
    {
        if (odom_pub->get_subscription_count() <= 0)
            return;
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = frame_id;
        odom.header.stamp = Utils::getTime(time);
        odom.child_frame_id = child_frame;
        odom.pose.pose.position.x = m_kf->x().t_wi.x();
        odom.pose.pose.position.y = m_kf->x().t_wi.y();
        odom.pose.pose.position.z = m_kf->x().t_wi.z();
        Eigen::Quaterniond q(m_kf->x().r_wi);
        odom.pose.pose.orientation.x = q.x();
        odom.pose.pose.orientation.y = q.y();
        odom.pose.pose.orientation.z = q.z();
        odom.pose.pose.orientation.w = q.w();

        V3D vel = m_kf->x().r_wi.transpose() * m_kf->x().v;
        odom.twist.twist.linear.x = vel.x();
        odom.twist.twist.linear.y = vel.y();
        odom.twist.twist.linear.z = vel.z();
        odom_pub->publish(odom);
    }

    void publishPath(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub, std::string frame_id, const double &time)
    {
        if (path_pub->get_subscription_count() <= 0)
            return;

        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = frame_id;
        pose.header.stamp = Utils::getTime(time);
        pose.pose.position.x = m_kf->x().t_wi.x();
        pose.pose.position.y = m_kf->x().t_wi.y();
        pose.pose.position.z = m_kf->x().t_wi.z();
        Eigen::Quaterniond q(m_kf->x().r_wi);
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();

        {
            std::lock_guard<std::mutex> lock(m_state_data.path_mutex);
            m_state_data.path.poses.push_back(pose);
            path_pub->publish(m_state_data.path);
        }
    }

    void broadCastTF(std::shared_ptr<tf2_ros::TransformBroadcaster> broad_caster, std::string frame_id, std::string child_frame, const double &time)
    {
        geometry_msgs::msg::TransformStamped transformStamped;
        transformStamped.header.frame_id = frame_id;
        transformStamped.child_frame_id = child_frame;
        transformStamped.header.stamp = Utils::getTime(time);
        Eigen::Quaterniond q(m_kf->x().r_wi);
        V3D t = m_kf->x().t_wi;
        transformStamped.transform.translation.x = t.x();
        transformStamped.transform.translation.y = t.y();
        transformStamped.transform.translation.z = t.z();
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        broad_caster->sendTransform(transformStamped);
    }

    void timerCB()
    {
        // 检查是否正在处理数据，避免重入
        {
            std::lock_guard<std::mutex> lock(m_state_data.package_mutex);
            if (m_state_data.processing)
                return;
            m_state_data.processing = true;
        }

        // 使用RAII确保处理标志被正确重置
        struct ProcessingGuard {
            StateData& state_data;
            ProcessingGuard(StateData& sd) : state_data(sd) {}
            ~ProcessingGuard() {
                std::lock_guard<std::mutex> lock(state_data.package_mutex);
                state_data.processing = false;
            }
        } guard(m_state_data);

        if (!syncPackage())
            return;

        auto t1 = std::chrono::high_resolution_clock::now();
        m_builder->process(m_package);
        auto t2 = std::chrono::high_resolution_clock::now();

        if (m_node_config.print_time_cost)
        {
            auto time_used = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1).count() * 1000;
            RCLCPP_WARN(this->get_logger(), "Time cost: %.2f ms", time_used);
        }

        if (m_builder->status() != BuilderStatus::MAPPING)
            return;

        broadCastTF(m_tf_broadcaster, m_node_config.world_frame, m_node_config.body_frame, m_package.cloud_end_time);

        publishOdometry(m_odom_pub, m_node_config.world_frame, m_node_config.body_frame, m_package.cloud_end_time);

        CloudType::Ptr body_cloud = m_builder->lidar_processor()->transformCloud(m_package.cloud, m_kf->x().r_il, m_kf->x().t_il);

        publishCloud(m_body_cloud_pub, body_cloud, m_node_config.body_frame, m_package.cloud_end_time);

        CloudType::Ptr world_cloud = m_builder->lidar_processor()->transformCloud(m_package.cloud, m_builder->lidar_processor()->r_wl(), m_builder->lidar_processor()->t_wl());

        publishCloud(m_world_cloud_pub, world_cloud, m_node_config.world_frame, m_package.cloud_end_time);

        publishPath(m_path_pub, m_node_config.world_frame, m_package.cloud_end_time);

#ifdef PGO_EN
        // Feed data to PGO thread if enabled
        if (m_node_config.enable_pgo) {
            feedPGOThread(body_cloud, m_package.cloud_end_time);
        }
#endif
    }

#ifdef PGO_EN
    void feedPGOThread(CloudType::Ptr body_cloud, double timestamp) {
        CloudWithPose cp;
        cp.pose.setTime(static_cast<int32_t>(timestamp),
                        static_cast<uint32_t>((timestamp - static_cast<int32_t>(timestamp)) * 1e9));

        // Get current pose from LIO
        cp.pose.r = m_kf->x().r_wi;
        cp.pose.t = m_kf->x().t_wi;

        // Convert PointXYZINormal to PointXYZI for PGO
        cp.cloud = PgoCloudType::Ptr(new PgoCloudType);
        cp.cloud->reserve(body_cloud->size());
        for (const auto& point : body_cloud->points) {
            PgoPointType pgo_point;
            pgo_point.x = point.x;
            pgo_point.y = point.y;
            pgo_point.z = point.z;
            pgo_point.intensity = point.intensity;
            cp.cloud->points.push_back(pgo_point);
        }
        cp.cloud->width = cp.cloud->points.size();
        cp.cloud->height = 1;
        cp.cloud->is_dense = false;

        // Add to PGO buffer
        {
            std::lock_guard<std::mutex> lock(m_state_data.pgo_mutex);
            m_state_data.pgo_buffer.push(cp);
        }
        m_state_data.pgo_cv.notify_one();
    }

    void pgoThreadFunction() {
        RCLCPP_INFO(this->get_logger(), "PGO thread function started");

        while (m_state_data.pgo_thread_running) {
            std::unique_lock<std::mutex> lock(m_state_data.pgo_mutex);

            // Wait for data or shutdown signal
            m_state_data.pgo_cv.wait(lock, [this] {
                return !m_state_data.pgo_buffer.empty() || !m_state_data.pgo_thread_running;
            });

            if (!m_state_data.pgo_thread_running) {
                break;
            }

            // Process all available data
            std::queue<CloudWithPose> local_buffer;
            local_buffer.swap(m_state_data.pgo_buffer);
            lock.unlock();

            // Process each cloud-pose pair
            while (!local_buffer.empty()) {
                CloudWithPose cp = local_buffer.front();
                local_buffer.pop();

                // Add key pose to PGO
                if (m_pgo->addKeyPose(cp)) {
                    // Search for loop closures
                    m_pgo->searchForLoopPairs();

                    // Perform graph optimization
                    m_pgo->smoothAndUpdate();

                    // Publish visualization markers
                    publishLoopMarkers();
                }
            }
        }

        RCLCPP_INFO(this->get_logger(), "PGO thread function ended");
    }

    void publishLoopMarkers() {
        if (m_loop_marker_pub->get_subscription_count() == 0) {
            return;
        }

        if (m_pgo->historyPairs().size() == 0) {
            return;
        }

        auto now = this->now();
        visualization_msgs::msg::MarkerArray marker_array;

        // Create nodes marker
        visualization_msgs::msg::Marker nodes_marker;
        nodes_marker.header.frame_id = m_node_config.map_frame;
        nodes_marker.header.stamp = now;
        nodes_marker.ns = "pgo_nodes";
        nodes_marker.id = 0;
        nodes_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        nodes_marker.action = visualization_msgs::msg::Marker::ADD;
        nodes_marker.pose.orientation.w = 1.0;
        nodes_marker.scale.x = 0.3;
        nodes_marker.scale.y = 0.3;
        nodes_marker.scale.z = 0.3;
        nodes_marker.color.r = 1.0;
        nodes_marker.color.g = 0.8;
        nodes_marker.color.b = 0.0;
        nodes_marker.color.a = 1.0;

        // Create edges marker
        visualization_msgs::msg::Marker edges_marker;
        edges_marker.header.frame_id = m_node_config.map_frame;
        edges_marker.header.stamp = now;
        edges_marker.ns = "pgo_edges";
        edges_marker.id = 1;
        edges_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        edges_marker.action = visualization_msgs::msg::Marker::ADD;
        edges_marker.pose.orientation.w = 1.0;
        edges_marker.scale.x = 0.1;
        edges_marker.color.r = 0.0;
        edges_marker.color.g = 0.8;
        edges_marker.color.b = 0.0;
        edges_marker.color.a = 1.0;

        // Fill markers with loop closure data
        std::vector<KeyPoseWithCloud> &poses = m_pgo->keyPoses();
        std::vector<std::pair<size_t, size_t>> &pairs = m_pgo->historyPairs();

        for (size_t i = 0; i < pairs.size(); i++) {
            size_t i1 = pairs[i].first;
            size_t i2 = pairs[i].second;

            geometry_msgs::msg::Point p1, p2;
            p1.x = poses[i1].t_global.x();
            p1.y = poses[i1].t_global.y();
            p1.z = poses[i1].t_global.z();

            p2.x = poses[i2].t_global.x();
            p2.y = poses[i2].t_global.y();
            p2.z = poses[i2].t_global.z();

            nodes_marker.points.push_back(p1);
            nodes_marker.points.push_back(p2);
            edges_marker.points.push_back(p1);
            edges_marker.points.push_back(p2);
        }

        marker_array.markers.push_back(nodes_marker);
        marker_array.markers.push_back(edges_marker);
        m_loop_marker_pub->publish(marker_array);
    }
#endif

private:
    // Callback groups for thread management
    rclcpp::CallbackGroup::SharedPtr cbg_timer_;
    rclcpp::CallbackGroup::SharedPtr cbg_imu_;
    rclcpp::CallbackGroup::SharedPtr cbg_lidar_;
    rclcpp::CallbackGroup::SharedPtr cbg_service_;

    // Subscription options for QoS configuration
    rclcpp::SubscriptionOptions imu_sub_options_;
    rclcpp::SubscriptionOptions lidar_sub_options_;

    // Lidar subscriptions (conditional based on lidar type)
#ifdef LIVOX_LIDAR_EN
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr m_livox_lidar_sub;
#endif
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_lidar_sub;

    // IMU subscription
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr m_imu_sub;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_body_cloud_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_world_cloud_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_path_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odom_pub;

    rclcpp::TimerBase::SharedPtr m_timer;
    StateData m_state_data;
    SyncPackage m_package;
    NodeConfig m_node_config;
    Config m_builder_config;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<MapBuilder> m_builder;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;

#ifdef PGO_EN
    // PGO-related members
    std::shared_ptr<SimplePGO> m_pgo;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_loop_marker_pub;
#endif
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LIONode>();
    size_t threads = std::min(4u, std::thread::hardware_concurrency());
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), threads);
    exec.add_node(node);
    exec.spin();
    rclcpp::shutdown();
    return 0;
}