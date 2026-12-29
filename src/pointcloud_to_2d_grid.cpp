#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl_ros/point_cloud.h>
#include <pcl_ros/transforms.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <vector>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <boost/bind.hpp>
#include <sstream>
#include <string>

#include "ground_segmentation.hpp"

class PointCloudTo2DGrid {
private:
    ros::NodeHandle nh_, private_nh_;
    ros::Subscriber map_pc_sub_;          // 地图点云订阅
    ros::Subscriber realtime_pc_sub_;     // 实时激光雷达点云订阅
    ros::Subscriber pose_sub_;            // 机器人位姿订阅
    ros::Publisher grid_pub_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    
    // 话题名称参数
    std::string map_pointcloud_topic_;    // 地图点云话题
    std::string realtime_pointcloud_topic_; // 实时激光雷达点云话题
    std::string pose_topic_;              // 机器人位姿话题
    std::string grid_topic_;              // 输出栅格地图话题
    
    // 坐标系参数
    std::string global_frame_;            // 地图坐标系
    std::string robot_frame_;             // 机器人位姿坐标系
    
    // 地图参数
    double map_resolution_;
    double map_width_, map_height_;
    
    // 点云处理参数
    double min_z_, max_z_;
    double voxel_leaf_size_;
    double obstacle_threshold_;           // 障碍物最小高度阈值（相对于地面）
    double max_obstacle_height_;          // 障碍物最大高度阈值（相对于地面，超过此高度视为天花板等，不作为障碍物）
    double sensor_height_;                // 传感器安装高度（相对地面）；地图/实时点云均以传感器为 z=0，地面高度=z+sensor_height

    // 地面分割：一次只启用一种方法（ground_seg_method），互不叠加
    ground_seg::Method ground_seg_method_;
    ground_seg::Params ground_seg_params_;
    
    // 机器人周围区域参数
    double robot_clear_radius_;           // 机器人周围强制清空半径
    double dynamic_update_radius_;        // 动态更新半径
    double dynamic_update_period_;        // 动态更新周期（秒）

    // 发布频率控制：栅格地图发布由该频率决定，而非跟随回调触发频率
    double publish_rate_hz_;              // /projected_map 发布频率（Hz）
    ros::Time last_publish_time_;         // 上一次发布时间
    bool grid_dirty_;                     // 栅格地图是否有尚未发布的更新

    // 每车实时点云准入周期（scan_admission_period，默认 = dynamic_update_period）：回调仅在周期到达时更新缓存点云
    double cloud_sample_period_;
    ros::Time last_cloud_sample_time_;
    
    // 地图数据
    nav_msgs::OccupancyGrid occupancy_grid_;
    bool grid_initialized_;

    // 多机器人状态：用于动态更新和清除（融合同一个二维地图）
    int robot_count_;
    struct RobotState {
        geometry_msgs::Pose pose_global;
        bool pose_received = false;
        ros::Time last_pose_time;

        // 实时点云（保持在机器人坐标系中；动态更新时仅旋转/平移 x/y，z按原实现直接使用）
        pcl::PointCloud<pcl::PointXYZ>::Ptr latest_realtime_cloud_robot_frame =
            pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
        bool realtime_cloud_received = false;
        ros::Time last_realtime_cloud_time;
        ros::Time scan_stamp;
        ros::Time last_sample_time;          // per-robot admission (scan_gate_mode == "per_robot")
        geometry_msgs::Pose pose_at_scan;    // pose at admission (scan_pose_sync)
        bool pose_at_scan_ok = false;
    };
    std::string scan_gate_mode_;   // "per_robot" (default) | "shared": one admission gate for all vehicles
    bool scan_pose_sync_;          // true (default): veto uses the pose stored at admission; false: latest pose
    bool publish_strict_;          // false (default): publication is driven by the timer only; true: also skip if < 1/f_pub since last publication
    std::vector<RobotState> robots_;
    std::vector<ros::Subscriber> realtime_pc_subs_;
    std::vector<ros::Subscriber> pose_subs_;
    
    // 机器人位姿
    geometry_msgs::Pose robot_pose_;
    bool robot_pose_received_;
    ros::Time last_pose_time_;
    
    // 实时点云数据（用于动态更新，保持在机器人坐标系中）
    pcl::PointCloud<pcl::PointXYZ>::Ptr latest_realtime_cloud_;
    ros::Time last_realtime_cloud_time_;
    bool realtime_cloud_received_;
    std::string realtime_cloud_frame_;  // 实时点云的坐标系（机器人坐标系）
    
    // 定时器
    ros::Timer dynamic_update_timer_;
    ros::Timer publish_timer_;            // 按 publish_rate_hz_ 发布栅格地图
    
    // 线程安全
    std::mutex grid_mutex_;
    std::mutex pose_mutex_;
    std::mutex cloud_mutex_;

    // Map maintenance and evaluation options. Defaults give the HA-Grid configuration.
    // maintenance_mode: scan_gated (HA-Grid) | none | decay | expiry (baselines of the paper)
    std::string maintenance_mode_;
    double t_decay_;                      // decay: occupied -> unknown after this lifetime unless re-marked
    double t_expiry_;                     // expiry: occupied -> free when latest obstacle evidence is older
    int veto_dilation_cells_;             // dilate the obstacle veto by this many cells
    std::vector<double> last_mark_time_;  // per-cell time of latest obstacle evidence from the map stream
    std::string profile_csv_;
    FILE* profile_fp_ = nullptr;
    std::mutex profile_mutex_;

    void profileLog(const char* tag, double wall_ms, double a, double b) {
        if (!profile_fp_) return;
        std::lock_guard<std::mutex> lock(profile_mutex_);
        fprintf(profile_fp_, "%.6f,%s,%.4f,%.6f,%.6f\n", ros::Time::now().toSec(), tag, wall_ms, a, b);
    }

    static std::vector<std::string> splitCsv(const std::string& csv) {
        std::vector<std::string> out;
        std::stringstream ss(csv);
        std::string item;
        while (std::getline(ss, item, ',')) {
            if (!item.empty()) out.push_back(item);
        }
        return out;
    }

    static std::string expandTopicTemplate(const std::string& templ, int robot_idx_1based) {
        // 支持占位符：
        // 1) {i} / {num} 2) %d 3) 无占位符则简单追加数字（例如 "/odometry" -> "/odometry1"）
        std::string s = templ;
        const std::string rep = std::to_string(robot_idx_1based);
        auto replaceAll = [&](const std::string& from, const std::string& to) {
            size_t pos = 0;
            while ((pos = s.find(from, pos)) != std::string::npos) {
                s.replace(pos, from.size(), to);
                pos += to.size();
            }
        };
        replaceAll("{i}", rep);
        replaceAll("{num}", rep);
        replaceAll("%d", rep);
        if (s == templ) {
            s = templ + std::to_string(robot_idx_1based);
        }
        return s;
    }

public:
    PointCloudTo2DGrid() : 
        private_nh_("~"),
        tf_listener_(tf_buffer_),
        robot_count_(1),
        latest_realtime_cloud_(new pcl::PointCloud<pcl::PointXYZ>),
        robot_pose_received_(false),
        realtime_cloud_received_(false),
        grid_initialized_(false),
        publish_rate_hz_(10.0),
        cloud_sample_period_(0.1),
        grid_dirty_(false)
    {
        // 从launch文件获取话题参数
        private_nh_.param("map_pointcloud_topic", map_pointcloud_topic_, std::string("/point_cloud"));
        private_nh_.param("realtime_pointcloud_topic", realtime_pointcloud_topic_, std::string("/realtime_lidar"));
        private_nh_.param("pose_topic", pose_topic_, std::string("/odometry"));
        private_nh_.param("grid_topic", grid_topic_, std::string("/projected_map"));
        
        // 坐标系参数
        private_nh_.param("global_frame", global_frame_, std::string("map"));
        private_nh_.param("robot_frame", robot_frame_, std::string("base_link"));
        
        // 地图参数
        private_nh_.param("map_resolution", map_resolution_, 0.05);
        private_nh_.param("map_width", map_width_, 30.0);
        private_nh_.param("map_height", map_height_, 30.0);
        
        // 点云处理参数
        private_nh_.param("min_z", min_z_, 0.1);
        private_nh_.param("max_z", max_z_, 2.0);
        private_nh_.param("voxel_leaf_size", voxel_leaf_size_, 0.1);
        private_nh_.param("obstacle_threshold", obstacle_threshold_, 0.15);
        private_nh_.param("max_obstacle_height", max_obstacle_height_, 2.0);  // 默认最大障碍物高度2.0m（超过此高度视为天花板等，不作为障碍物）
        private_nh_.param("sensor_height", sensor_height_, 0.0);  // 传感器安装高度；点云 z=0 在传感器处，地面高度=z+sensor_height

        // 地面分割方法（互斥单选）：height | ransac | pmf | local_plane | csf
        std::string ground_seg_method_str = "height";
        private_nh_.param("ground_seg_method", ground_seg_method_str, ground_seg_method_str);
        ground_seg_method_ = ground_seg::parseMethod(ground_seg_method_str);
        {
          const std::string lower = ground_seg::toLower(ground_seg_method_str);
          const bool known =
              lower.empty() || lower == "height" || lower == "default" || lower == "ransac" ||
              lower == "plane" || lower == "sac" || lower == "pmf" || lower == "morphological" ||
              lower == "local_plane" || lower == "local" || lower == "gpf" || lower == "csf" ||
              lower == "cloth";
          if (!known) {
            ROS_WARN("Unknown ground_seg_method='%s', using exclusive fallback '%s'",
                     ground_seg_method_str.c_str(), ground_seg::methodName(ground_seg_method_));
          }
        }
        ground_seg_params_.sensor_height = sensor_height_;
        ground_seg_params_.obstacle_threshold = obstacle_threshold_;
        ground_seg_params_.max_obstacle_height = max_obstacle_height_;
        private_nh_.param("ransac_distance", ground_seg_params_.ransac_distance, ground_seg_params_.ransac_distance);
        private_nh_.param("ransac_max_iterations", ground_seg_params_.ransac_max_iterations, ground_seg_params_.ransac_max_iterations);
        private_nh_.param("ransac_normal_eps_deg", ground_seg_params_.ransac_normal_eps_deg, ground_seg_params_.ransac_normal_eps_deg);
        private_nh_.param("pmf_max_window_size", ground_seg_params_.pmf_max_window_size, ground_seg_params_.pmf_max_window_size);
        private_nh_.param("pmf_slope", ground_seg_params_.pmf_slope, ground_seg_params_.pmf_slope);
        private_nh_.param("pmf_initial_distance", ground_seg_params_.pmf_initial_distance, ground_seg_params_.pmf_initial_distance);
        private_nh_.param("pmf_max_distance", ground_seg_params_.pmf_max_distance, ground_seg_params_.pmf_max_distance);
        private_nh_.param("pmf_cell_size", ground_seg_params_.pmf_cell_size, ground_seg_params_.pmf_cell_size);
        private_nh_.param("local_cell_size", ground_seg_params_.local_cell_size, ground_seg_params_.local_cell_size);
        private_nh_.param("local_ground_distance", ground_seg_params_.local_ground_distance, ground_seg_params_.local_ground_distance);
        private_nh_.param("local_min_points", ground_seg_params_.local_min_points, ground_seg_params_.local_min_points);
        private_nh_.param("local_percentile", ground_seg_params_.local_percentile, ground_seg_params_.local_percentile);
        private_nh_.param("csf_cloth_resolution", ground_seg_params_.csf_cloth_resolution, ground_seg_params_.csf_cloth_resolution);
        private_nh_.param("csf_class_threshold", ground_seg_params_.csf_class_threshold, ground_seg_params_.csf_class_threshold);
        private_nh_.param("csf_rigidness", ground_seg_params_.csf_rigidness, ground_seg_params_.csf_rigidness);
        private_nh_.param("csf_iterations", ground_seg_params_.csf_iterations, ground_seg_params_.csf_iterations);
        private_nh_.param("csf_time_step", ground_seg_params_.csf_time_step, ground_seg_params_.csf_time_step);
        
        // 机器人周围区域参数
        private_nh_.param("robot_clear_radius", robot_clear_radius_, 0.5);
        private_nh_.param("dynamic_update_radius", dynamic_update_radius_, 2.0);
        private_nh_.param("dynamic_update_period", dynamic_update_period_, 0.5);

        // 栅格地图发布频率（Hz）：/projected_map 按该频率发布，不跟随回调触发频率
        private_nh_.param("publish_rate", publish_rate_hz_, 1.0);
        if (publish_rate_hz_ <= 0.0) {
            ROS_WARN("Invalid publish_rate=%.2f Hz, using 1.0 Hz", publish_rate_hz_);
            publish_rate_hz_ = 1.0;
        }
        cloud_sample_period_ = 1.0 / publish_rate_hz_;

        private_nh_.param("maintenance_mode", maintenance_mode_, std::string("scan_gated"));
        private_nh_.param("t_decay", t_decay_, 5.0);
        private_nh_.param("t_expiry", t_expiry_, 5.0);
        private_nh_.param("veto_dilation_cells", veto_dilation_cells_, 0);
        private_nh_.param("profile_csv", profile_csv_, std::string(""));
        private_nh_.param("scan_gate_mode", scan_gate_mode_, std::string("per_robot"));
        if (scan_gate_mode_ != "per_robot" && scan_gate_mode_ != "shared") {
            ROS_WARN("Invalid scan_gate_mode=%s, using per_robot", scan_gate_mode_.c_str());
            scan_gate_mode_ = "per_robot";
        }
        private_nh_.param("scan_pose_sync", scan_pose_sync_, true);
        private_nh_.param("publish_strict", publish_strict_, false);
        // Per-vehicle scan admission period; defaults to the clearing period T_u. <= 0: 1 / publish_rate.
        double scan_admission_period = dynamic_update_period_;
        private_nh_.param("scan_admission_period", scan_admission_period, dynamic_update_period_);
        if (scan_admission_period > 0.0) cloud_sample_period_ = scan_admission_period;
        ROS_INFO("scan_gate_mode=%s scan_pose_sync=%d scan_admission_period=%.3f publish_strict=%d",
                 scan_gate_mode_.c_str(), scan_pose_sync_, cloud_sample_period_, publish_strict_);
        if (!profile_csv_.empty()) {
            profile_fp_ = fopen(profile_csv_.c_str(), "w");
            if (profile_fp_) fprintf(profile_fp_, "t,tag,wall_ms,a,b\n");
        }
        ROS_INFO("maintenance_mode=%s t_decay=%.2f t_expiry=%.2f veto_dilation_cells=%d",
                 maintenance_mode_.c_str(), t_decay_, t_expiry_, veto_dilation_cells_);

        // 多机器人数量（范围 1-6）
        private_nh_.param("robot_count", robot_count_, 1);
        robot_count_ = std::max(1, std::min(6, robot_count_));
        robots_.resize(robot_count_);
        
        // 订阅话题
        map_pc_sub_ = nh_.subscribe<sensor_msgs::PointCloud2>(map_pointcloud_topic_, 1, 
                        &PointCloudTo2DGrid::mapPointCloudCallback, this);

        // robot_count==1：保持原有行为；robot_count>1：为每台机器人分别订阅 pose 与实时点云
        if (robot_count_ <= 1) {
            realtime_pc_sub_ = nh_.subscribe<sensor_msgs::PointCloud2>(realtime_pointcloud_topic_, 1, 
                            &PointCloudTo2DGrid::realtimePointCloudCallback, this);
            pose_sub_ = nh_.subscribe<nav_msgs::Odometry>(pose_topic_, 10, 
                            &PointCloudTo2DGrid::poseCallback, this);
        } else {
            // 可选：提供显式列表（逗号分隔）
            std::string pose_topics_csv, realtime_topics_csv;
            private_nh_.param("pose_topics", pose_topics_csv, std::string(""));
            private_nh_.param("realtime_pointcloud_topics", realtime_topics_csv, std::string(""));
            std::vector<std::string> pose_topics = splitCsv(pose_topics_csv);
            std::vector<std::string> realtime_topics = splitCsv(realtime_topics_csv);

            // 使用模板补齐或生成每台机器人的话题名
            if (pose_topics.size() < static_cast<size_t>(robot_count_)) {
                pose_topics.resize(robot_count_);
                for (int i = 0; i < robot_count_; i++) {
                    pose_topics[i] = expandTopicTemplate(pose_topic_, i + 1);
                }
            } else {
                pose_topics.resize(robot_count_);
            }
            if (realtime_topics.size() < static_cast<size_t>(robot_count_)) {
                realtime_topics.resize(robot_count_);
                for (int i = 0; i < robot_count_; i++) {
                    realtime_topics[i] = expandTopicTemplate(realtime_pointcloud_topic_, i + 1);
                }
            } else {
                realtime_topics.resize(robot_count_);
            }

            realtime_pc_subs_.resize(robot_count_);
            pose_subs_.resize(robot_count_);
            for (int i = 0; i < robot_count_; i++) {
                realtime_pc_subs_[i] = nh_.subscribe<sensor_msgs::PointCloud2>(
                    realtime_topics[i],
                    1,
                    boost::bind(&PointCloudTo2DGrid::realtimePointCloudCallbackByIndex, this, boost::placeholders::_1, i));
                pose_subs_[i] = nh_.subscribe<nav_msgs::Odometry>(
                    pose_topics[i],
                    10,
                    boost::bind(&PointCloudTo2DGrid::poseCallbackByIndex, this, boost::placeholders::_1, i));
            }
        }
        
        // 发布栅格地图话题
        grid_pub_ = nh_.advertise<nav_msgs::OccupancyGrid>(grid_topic_, 1);
        
        // 创建定时器用于动态更新
        dynamic_update_timer_ = nh_.createTimer(ros::Duration(dynamic_update_period_), 
                        &PointCloudTo2DGrid::dynamicUpdateCallback, this);

        // 创建发布定时器：按 publish_rate 固定频率发布 /projected_map（不跟随回调触发频率）
        publish_timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate_hz_),
                        &PointCloudTo2DGrid::publishTimerCallback, this);
        
        ROS_INFO("PointCloud to 2D Grid converter initialized");
        ROS_INFO("Map pointcloud topic: %s", map_pointcloud_topic_.c_str());
        ROS_INFO("Robot count: %d", robot_count_);
        ROS_INFO("Realtime pointcloud topic template: %s", realtime_pointcloud_topic_.c_str());
        ROS_INFO("Pose topic template: %s", pose_topic_.c_str());
        ROS_INFO("Output topic: %s", grid_topic_.c_str());
        ROS_INFO("Global frame: %s, Robot frame: %s", global_frame_.c_str(), robot_frame_.c_str());
        ROS_INFO("Map: %.1fx%.1fm, Resolution: %.3fm", map_width_, map_height_, map_resolution_);
        ROS_INFO("Z range: [%.2f, %.2f]m (sensor frame), Obstacle AGL range: [%.2f, %.2f]m", 
                 min_z_, max_z_, obstacle_threshold_, max_obstacle_height_);
        ROS_INFO("Sensor height: %.2fm (map/realtime: height_agl = z + sensor_height)", sensor_height_);
        ROS_INFO("Ground seg method (exclusive): %s  [options: height|ransac|pmf|local_plane|csf]",
                 ground_seg::methodName(ground_seg_method_));
        ROS_INFO("Robot clear radius: %.2fm, Dynamic update radius: %.2fm, Period: %.2fs", 
                 robot_clear_radius_, dynamic_update_radius_, dynamic_update_period_);
        ROS_INFO("Grid publish rate: %.2f Hz (period %.3fs)", publish_rate_hz_, 1.0 / publish_rate_hz_);
    }
    
    // 地图点云回调函数
    void mapPointCloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
        try {
            // 转换为PCL点云
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::fromROSMsg(*cloud_msg, *cloud);
            
            if (cloud->empty()) {
                ROS_WARN_THROTTLE(5, "Empty map point cloud received on topic: %s", map_pointcloud_topic_.c_str());
                return;
            }
            
            // 如果需要，将点云转换到全局坐标系
            if (cloud_msg->header.frame_id != global_frame_) {
                geometry_msgs::TransformStamped transform;
                try {
                    transform = tf_buffer_.lookupTransform(global_frame_, cloud_msg->header.frame_id, 
                                                          ros::Time(0), ros::Duration(0.1));
                    pcl_ros::transformPointCloud(*cloud, *cloud, transform.transform);
                } catch (tf2::TransformException &ex) {
                    ROS_WARN_THROTTLE(5, "TF transform failed: %s", ex.what());
                    return;
                }
            }
            
            // 处理地图点云，生成栅格地图
            const ros::WallTime w0 = ros::WallTime::now();
            const size_t n_in = cloud->size();
            processMapPointCloud(cloud);
            profileLog("map", (ros::WallTime::now() - w0).toSec() * 1000.0,
                       (ros::Time::now() - cloud_msg->header.stamp).toSec(), static_cast<double>(n_in));
            
        } catch (std::exception& e) {
            ROS_ERROR_THROTTLE(5, "Error processing map point cloud: %s", e.what());
        }
    }
    
    // 实时激光雷达点云回调函数
    void realtimePointCloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg) {
        realtimePointCloudCallbackByIndex(cloud_msg, 0);
    }

    void realtimePointCloudCallbackByIndex(const sensor_msgs::PointCloud2ConstPtr& cloud_msg, int robot_idx) {
        std::lock_guard<std::mutex> lock(cloud_mutex_);
        try {
            // 按发布频率采样：未到采样时刻则直接丢弃本次点云，避免回调频率驱动更新
            const ros::Time now = ros::Time::now();
            if (scan_gate_mode_ == "per_robot" && robot_idx >= 0 && robot_idx < static_cast<int>(robots_.size())) {
                ros::Time& last = robots_[robot_idx].last_sample_time;
                if (!last.isZero() && (now - last).toSec() < cloud_sample_period_) {
                    return;
                }
                last = now;
            } else {
                if (!last_cloud_sample_time_.isZero() &&
                    (now - last_cloud_sample_time_).toSec() < cloud_sample_period_) {
                    return;
                }
                last_cloud_sample_time_ = now;
            }

            // 转换为PCL点云（保持在机器人坐标系中，不转换到全局坐标系）
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::fromROSMsg(*cloud_msg, *cloud);
            
            if (cloud->empty()) {
                return;
            }
            
            // 保存最新的实时点云和其坐标系（机器人坐标系）
            if (robot_idx >= 0 && robot_idx < static_cast<int>(robots_.size())) {
                robots_[robot_idx].latest_realtime_cloud_robot_frame = cloud;
                robots_[robot_idx].last_realtime_cloud_time = ros::Time::now();
                robots_[robot_idx].scan_stamp = cloud_msg->header.stamp;
                robots_[robot_idx].realtime_cloud_received = true;
                if (scan_pose_sync_) {
                    std::lock_guard<std::mutex> pose_lock(pose_mutex_);
                    robots_[robot_idx].pose_at_scan = robots_[robot_idx].pose_global;
                    robots_[robot_idx].pose_at_scan_ok = robots_[robot_idx].pose_received;
                }
                profileLog("scan_admit", 0.0, robot_idx, static_cast<double>(cloud->size()));
            }

            // 兼容单机器人旧逻辑：保留原变量在 robot_idx==0 时同步
            if (robot_idx == 0) {
                latest_realtime_cloud_ = cloud;
                realtime_cloud_frame_ = cloud_msg->header.frame_id;
                last_realtime_cloud_time_ = ros::Time::now();
                realtime_cloud_received_ = true;
            }
            
        } catch (std::exception& e) {
            ROS_ERROR_THROTTLE(5, "Error processing realtime point cloud: %s", e.what());
        }
    }
    
    // 机器人位姿回调函数
    void poseCallback(const nav_msgs::OdometryConstPtr& odom_msg) {
        poseCallbackByIndex(odom_msg, 0);
    }

    void poseCallbackByIndex(const nav_msgs::OdometryConstPtr& odom_msg, int robot_idx) {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        try {
            // 获取机器人位姿
            geometry_msgs::PoseStamped pose_in, pose_out;
            pose_in.header = odom_msg->header;
            pose_in.pose = odom_msg->pose.pose;
            
            // 将位姿转换到全局坐标系
            try {
                tf_buffer_.transform(pose_in, pose_out, global_frame_, ros::Duration(0.1));
                if (robot_idx >= 0 && robot_idx < static_cast<int>(robots_.size())) {
                    robots_[robot_idx].pose_global = pose_out.pose;
                    robots_[robot_idx].pose_received = true;
                    robots_[robot_idx].last_pose_time = ros::Time::now();
                }

                // 兼容单机器人旧逻辑：保留原变量在 robot_idx==0 时同步
                if (robot_idx == 0) {
                    robot_pose_ = pose_out.pose;
                    robot_pose_received_ = true;
                    last_pose_time_ = ros::Time::now();
                }
            } catch (tf2::TransformException &ex) {
                ROS_WARN_THROTTLE(5, "TF transform failed for pose: %s", ex.what());
                return;
            }
            
            // 立即更新机器人周围的区域为可行驶
            if (grid_initialized_) {
                clearRobotArea(robot_idx);
            }
            
        } catch (std::exception& e) {
            ROS_ERROR_THROTTLE(5, "Error processing pose: %s", e.what());
        }
    }
    
    // 动态更新回调函数（定时器触发）
    void dynamicUpdateCallback(const ros::TimerEvent& event) {
        if (!grid_initialized_) {
            return;
        }
        bool any_pose_received = false;
        bool any_realtime_cloud_received = false;
        std::ostringstream status_ss;
        {
            std::lock_guard<std::mutex> cloud_lock(cloud_mutex_);
            std::lock_guard<std::mutex> pose_lock(pose_mutex_);
            for (const auto& r : robots_) {
                any_pose_received = any_pose_received || r.pose_received;
                any_realtime_cloud_received = any_realtime_cloud_received || r.realtime_cloud_received;
            }
            status_ss << "robot_status:";
            for (int i = 0; i < robot_count_; ++i) {
                size_t cloud_size = 0;
                if (robots_[i].latest_realtime_cloud_robot_frame) {
                    cloud_size = robots_[i].latest_realtime_cloud_robot_frame->size();
                }
                status_ss << " r" << (i + 1)
                          << "{pose=" << (robots_[i].pose_received ? "Y" : "N")
                          << ",rt=" << (robots_[i].realtime_cloud_received ? "Y" : "N")
                          << ",pts=" << cloud_size << "}";
            }
        }
        ROS_INFO_THROTTLE(5.0, "%s", status_ss.str().c_str());
        if (!any_pose_received || !any_realtime_cloud_received) {
            return;
        }
        
        // 动态更新机器人周围的栅格地图
        const ros::WallTime w0 = ros::WallTime::now();
        int changed_cells = 0;
        if (maintenance_mode_ == "scan_gated") {
            changed_cells = updateDynamicArea();
        } else if (maintenance_mode_ == "decay" || maintenance_mode_ == "expiry") {
            changed_cells = applyTimeBasedForgetting();
        }
        double max_age = 0.0;
        {
            std::lock_guard<std::mutex> pose_lock(pose_mutex_);
            for (const auto& r : robots_) {
                if (r.realtime_cloud_received) max_age = std::max(max_age, (ros::Time::now() - r.scan_stamp).toSec());
            }
        }
        profileLog("clear", (ros::WallTime::now() - w0).toSec() * 1000.0, max_age, changed_cells);
        ROS_INFO_THROTTLE(5.0, "dynamic_update changed_cells=%d radius=%.2f robot_clear=%.2f",
                          changed_cells, dynamic_update_radius_, robot_clear_radius_);
    }

    // 发布定时器回调：按 publish_rate_hz_ 固定频率发布栅格地图（限频在这里统一完成）
    void publishTimerCallback(const ros::TimerEvent& event) {
        if (!grid_initialized_) {
            return;
        }
        std::lock_guard<std::mutex> lock(grid_mutex_);
        // 默认发布频率完全由定时器决定；publish_strict=true 时再按上次发布时刻限频（定时器抖动会整周期跳过发布）
        const ros::Time now = ros::Time::now();
        if (publish_strict_ && !last_publish_time_.isZero() && (now - last_publish_time_).toSec() < 1.0 / publish_rate_hz_) {
            return;
        }
        last_publish_time_ = now;
        occupancy_grid_.header.stamp = now;
        grid_pub_.publish(occupancy_grid_);
        grid_dirty_ = false;
    }
    
    // 初始化栅格地图
    void initializeGrid() {
        std::lock_guard<std::mutex> lock(grid_mutex_);
        occupancy_grid_.header.frame_id = global_frame_;
        occupancy_grid_.info.resolution = map_resolution_;
        occupancy_grid_.info.width = static_cast<unsigned int>(map_width_ / map_resolution_);
        occupancy_grid_.info.height = static_cast<unsigned int>(map_height_ / map_resolution_);
        occupancy_grid_.info.origin.position.x = -map_width_ / 2.0;
        occupancy_grid_.info.origin.position.y = -map_height_ / 2.0;
        occupancy_grid_.info.origin.position.z = 0.0;
        occupancy_grid_.info.origin.orientation.w = 1.0;
        
        // 初始化所有单元格为未知区域（灰色）
        occupancy_grid_.data.resize(occupancy_grid_.info.width * occupancy_grid_.info.height, -1);
        last_mark_time_.assign(occupancy_grid_.data.size(), 0.0);
        grid_initialized_ = true;
    }
    
    // 处理地图点云，生成栅格地图
    void processMapPointCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
        // 首次初始化栅格地图
        if (!grid_initialized_) {
            initializeGrid();
        }
        
        // 按高度过滤点云
        pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PassThrough<pcl::PointXYZ> pass;
        pass.setInputCloud(cloud);
        pass.setFilterFieldName("z");
        pass.setFilterLimits(min_z_, max_z_);
        pass.filter(*filtered_cloud);
        
        // 应用体素网格滤波器降低点云密度
        pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        if (voxel_leaf_size_ > 0) {
            pcl::VoxelGrid<pcl::PointXYZ> voxel_grid;
            voxel_grid.setInputCloud(filtered_cloud);
            voxel_grid.setLeafSize(voxel_leaf_size_, voxel_leaf_size_, voxel_leaf_size_);
            voxel_grid.filter(*downsampled_cloud);
        } else {
            downsampled_cloud = filtered_cloud;
        }

        // 同步最新阈值到分割参数，再按唯一方法分类（不叠加）
        ground_seg_params_.sensor_height = sensor_height_;
        ground_seg_params_.obstacle_threshold = obstacle_threshold_;
        ground_seg_params_.max_obstacle_height = max_obstacle_height_;
        std::vector<ground_seg::Label> labels;
        const ros::WallTime t0 = ros::WallTime::now();
        ground_seg::classify(ground_seg_method_, downsampled_cloud, ground_seg_params_, labels);
        const double seg_ms = (ros::WallTime::now() - t0).toSec() * 1000.0;
        profileLog("map_seg", seg_ms, 0.0, static_cast<double>(downsampled_cloud->size()));
        
        // 每格：有障碍→占用；仅地面→可通行
        std::vector<uint8_t> cell_flags(occupancy_grid_.info.width * occupancy_grid_.info.height, 0);
        // bit0: ground, bit1: obstacle
        size_t n_ground = 0, n_obs = 0, n_ignore = 0;
        for (size_t i = 0; i < downsampled_cloud->points.size() && i < labels.size(); ++i) {
            const auto& point = downsampled_cloud->points[i];
            if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
                continue;
            }
            int grid_x = static_cast<int>((point.x - occupancy_grid_.info.origin.position.x) / map_resolution_);
            int grid_y = static_cast<int>((point.y - occupancy_grid_.info.origin.position.y) / map_resolution_);
            if (grid_x < 0 || grid_x >= static_cast<int>(occupancy_grid_.info.width) ||
                grid_y < 0 || grid_y >= static_cast<int>(occupancy_grid_.info.height)) {
                continue;
            }
            const int index = grid_y * occupancy_grid_.info.width + grid_x;
            if (labels[i] == ground_seg::Label::Obstacle) {
                cell_flags[static_cast<size_t>(index)] |= 0x2;
                ++n_obs;
            } else if (labels[i] == ground_seg::Label::Ground) {
                cell_flags[static_cast<size_t>(index)] |= 0x1;
                ++n_ground;
            } else {
                ++n_ignore;
            }
        }
        ROS_INFO_THROTTLE(5.0,
                          "map ground_seg=%s pts=%zu ground=%zu obs=%zu ignore=%zu time=%.1fms",
                          ground_seg::methodName(ground_seg_method_), downsampled_cloud->size(),
                          n_ground, n_obs, n_ignore, seg_ms);

        {
            std::lock_guard<std::mutex> lock(grid_mutex_);
            const double now_s = ros::Time::now().toSec();
            for (size_t i = 0; i < cell_flags.size(); ++i) {
                if (cell_flags[i] == 0) continue;
                if (cell_flags[i] & 0x2) {
                    occupancy_grid_.data[i] = 100;
                    last_mark_time_[i] = now_s;
                } else if (occupancy_grid_.data[i] == -1) {
                    occupancy_grid_.data[i] = 0;
                }
            }
        }
        
        // 如果已收到任意机器人位姿，清除所有机器人周围区域
        {
            std::lock_guard<std::mutex> pose_lock(pose_mutex_);
            for (int i = 0; i < robot_count_; i++) {
                if (robots_[i].pose_received) {
                    clearRobotArea(i);
                }
            }
        }
        
        // 地图已更新：标记为待发布，由发布定时器按 publish_rate_hz_ 统一发布
        {
            std::lock_guard<std::mutex> lock(grid_mutex_);
            grid_dirty_ = true;
        }
    }
    
    // 清除机器人周围区域，强制设为可行驶
    void clearRobotArea() {
        clearRobotArea(0);
    }

    void clearRobotArea(int robot_idx) {
        if (!grid_initialized_ || robot_idx < 0 || robot_idx >= robot_count_ || !robots_[robot_idx].pose_received) {
            return;
        }

        std::lock_guard<std::mutex> lock(grid_mutex_);
        double robot_x = robots_[robot_idx].pose_global.position.x;
        double robot_y = robots_[robot_idx].pose_global.position.y;
        
        // 计算需要清除的栅格范围
        int min_x = static_cast<int>((robot_x - robot_clear_radius_ - occupancy_grid_.info.origin.position.x) / map_resolution_);
        int max_x = static_cast<int>((robot_x + robot_clear_radius_ - occupancy_grid_.info.origin.position.x) / map_resolution_);
        int min_y = static_cast<int>((robot_y - robot_clear_radius_ - occupancy_grid_.info.origin.position.y) / map_resolution_);
        int max_y = static_cast<int>((robot_y + robot_clear_radius_ - occupancy_grid_.info.origin.position.y) / map_resolution_);
        
        // 限制在有效范围内
        min_x = std::max(0, min_x);
        max_x = std::min(static_cast<int>(occupancy_grid_.info.width) - 1, max_x);
        min_y = std::max(0, min_y);
        max_y = std::min(static_cast<int>(occupancy_grid_.info.height) - 1, max_y);
        
        // 清除机器人周围半径内的所有栅格为可行驶
        double radius_sq = robot_clear_radius_ * robot_clear_radius_;
        for (int y = min_y; y <= max_y; y++) {
            for (int x = min_x; x <= max_x; x++) {
                double dx = (x * map_resolution_ + occupancy_grid_.info.origin.position.x) - robot_x;
                double dy = (y * map_resolution_ + occupancy_grid_.info.origin.position.y) - robot_y;
                double dist_sq = dx * dx + dy * dy;
                
                if (dist_sq <= radius_sq) {
                    int index = y * occupancy_grid_.info.width + x;
                    occupancy_grid_.data[index] = 0; // 可行驶区域 - 白色
                }
            }
        }
    }
    
    // 动态更新机器人周围的栅格地图
    int updateDynamicArea() {
        if (!grid_initialized_) {
            return 0;
        }

        std::lock_guard<std::mutex> cloud_lock(cloud_mutex_);

        // 准备所有机器人位姿（x/y/yaw）与有效性
        std::vector<double> robot_x(robot_count_, 0.0), robot_y(robot_count_, 0.0), robot_yaw(robot_count_, 0.0);
        std::vector<bool> robot_ok(robot_count_, false);
        {
            std::lock_guard<std::mutex> pose_lock(pose_mutex_);
            for (int idx = 0; idx < robot_count_; idx++) {
                if (!robots_[idx].pose_received || !robots_[idx].realtime_cloud_received) continue;
                if (!robots_[idx].latest_realtime_cloud_robot_frame || robots_[idx].latest_realtime_cloud_robot_frame->empty()) continue;

                const bool use_scan_pose = scan_pose_sync_ && robots_[idx].pose_at_scan_ok;
                const geometry_msgs::Pose& pz = use_scan_pose ? robots_[idx].pose_at_scan : robots_[idx].pose_global;
                robot_x[idx] = pz.position.x;
                robot_y[idx] = pz.position.y;

                const auto& q = pz.orientation;
                robot_yaw[idx] = atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                robot_ok[idx] = true;
            }
        }

        // 创建实时点云在动态更新半径内的“联合”占用标记（任意机器人观测到该栅格才算）
        std::vector<bool> has_realtime_obstacle(occupancy_grid_.info.width * occupancy_grid_.info.height, false);

        double update_radius_sq = dynamic_update_radius_ * dynamic_update_radius_;
        ground_seg_params_.sensor_height = sensor_height_;
        ground_seg_params_.obstacle_threshold = obstacle_threshold_;
        ground_seg_params_.max_obstacle_height = max_obstacle_height_;

        // 逐机器人累计障碍栅格（与地图相同：仅启用一种地面分割）
        int changed_cells = 0;
        for (int idx = 0; idx < robot_count_; idx++) {
            if (!robot_ok[idx]) continue;

            const double rx = robot_x[idx];
            const double ry = robot_y[idx];
            const double cos_yaw = cos(robot_yaw[idx]);
            const double sin_yaw = sin(robot_yaw[idx]);

            const auto& cloud_robot = robots_[idx].latest_realtime_cloud_robot_frame;
            if (!cloud_robot) continue;

            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_roi(new pcl::PointCloud<pcl::PointXYZ>);
            cloud_roi->points.reserve(cloud_robot->points.size());
            for (const auto& point_robot : cloud_robot->points) {
                if (!std::isfinite(point_robot.x) || !std::isfinite(point_robot.y) || !std::isfinite(point_robot.z)) {
                    continue;
                }
                const double dist_sq = point_robot.x * point_robot.x + point_robot.y * point_robot.y;
                if (dist_sq > update_radius_sq) continue;
                cloud_roi->points.push_back(point_robot);
            }
            cloud_roi->width = static_cast<uint32_t>(cloud_roi->points.size());
            cloud_roi->height = 1;
            cloud_roi->is_dense = false;
            if (cloud_roi->empty()) continue;

            std::vector<ground_seg::Label> labels;
            ground_seg::classify(ground_seg_method_, cloud_roi, ground_seg_params_, labels);

            for (size_t pi = 0; pi < cloud_roi->points.size() && pi < labels.size(); ++pi) {
                if (labels[pi] != ground_seg::Label::Obstacle) continue;
                const auto& point_robot = cloud_roi->points[pi];
                const double point_global_x = rx + cos_yaw * point_robot.x - sin_yaw * point_robot.y;
                const double point_global_y = ry + sin_yaw * point_robot.x + cos_yaw * point_robot.y;

                int grid_x = static_cast<int>((point_global_x - occupancy_grid_.info.origin.position.x) / map_resolution_);
                int grid_y = static_cast<int>((point_global_y - occupancy_grid_.info.origin.position.y) / map_resolution_);

                if (grid_x < 0 || grid_x >= static_cast<int>(occupancy_grid_.info.width) ||
                    grid_y < 0 || grid_y >= static_cast<int>(occupancy_grid_.info.height)) {
                    continue;
                }

                const int dil = veto_dilation_cells_;
                for (int dy = -dil; dy <= dil; ++dy) {
                    for (int dx = -dil; dx <= dil; ++dx) {
                        const int gx = grid_x + dx, gy = grid_y + dy;
                        if (gx < 0 || gx >= static_cast<int>(occupancy_grid_.info.width) ||
                            gy < 0 || gy >= static_cast<int>(occupancy_grid_.info.height)) continue;
                        has_realtime_obstacle[gy * occupancy_grid_.info.width + gx] = true;
                    }
                }
            }
        }

        // 清除：对每个机器人，在其动态半径内，如果该栅格为障碍(100)但联合实时点云未观测到，则设为可行驶(0)
        std::lock_guard<std::mutex> grid_lock(grid_mutex_);
        for (int idx = 0; idx < robot_count_; idx++) {
            if (!robot_ok[idx]) continue;

            const double rx = robot_x[idx];
            const double ry = robot_y[idx];

            int min_x = static_cast<int>((rx - dynamic_update_radius_ - occupancy_grid_.info.origin.position.x) / map_resolution_);
            int max_x = static_cast<int>((rx + dynamic_update_radius_ - occupancy_grid_.info.origin.position.x) / map_resolution_);
            int min_y = static_cast<int>((ry - dynamic_update_radius_ - occupancy_grid_.info.origin.position.y) / map_resolution_);
            int max_y = static_cast<int>((ry + dynamic_update_radius_ - occupancy_grid_.info.origin.position.y) / map_resolution_);

            min_x = std::max(0, min_x);
            max_x = std::min(static_cast<int>(occupancy_grid_.info.width) - 1, max_x);
            min_y = std::max(0, min_y);
            max_y = std::min(static_cast<int>(occupancy_grid_.info.height) - 1, max_y);

            for (int y = min_y; y <= max_y; y++) {
                for (int x = min_x; x <= max_x; x++) {
                    const double dx = (x * map_resolution_ + occupancy_grid_.info.origin.position.x) - rx;
                    const double dy = (y * map_resolution_ + occupancy_grid_.info.origin.position.y) - ry;
                    const double dist_sq = dx * dx + dy * dy;

                    if (dist_sq > update_radius_sq) continue;

                    const int index = y * occupancy_grid_.info.width + x;
                    if (occupancy_grid_.data[index] == 100 && !has_realtime_obstacle[index]) {
                        occupancy_grid_.data[index] = 0;
                        ++changed_cells;
                    }
                }
            }
        }
        return changed_cells;
    }

    // Temporal-maintenance baselines: decay (occupied -> unknown after t_decay without new obstacle
    // evidence) and expiry (occupied -> free after t_expiry without new obstacle evidence).
    int applyTimeBasedForgetting() {
        std::lock_guard<std::mutex> grid_lock(grid_mutex_);
        const double now_s = ros::Time::now().toSec();
        const bool decay = (maintenance_mode_ == "decay");
        const double life = decay ? t_decay_ : t_expiry_;
        const int8_t target = decay ? -1 : 0;
        int changed = 0;
        for (size_t i = 0; i < occupancy_grid_.data.size(); ++i) {
            if (occupancy_grid_.data[i] == 100 && now_s - last_mark_time_[i] > life) {
                occupancy_grid_.data[i] = target;
                ++changed;
            }
        }
        return changed;
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "pointcloud_to_2d_grid");
    PointCloudTo2DGrid converter;
    ros::spin();
    return 0;
}
