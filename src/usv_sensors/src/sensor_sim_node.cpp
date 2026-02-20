#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <usv_msgs/msg/mbes_ping.hpp>
#include <usv_msgs/msg/dvl_data.hpp>
#include <usv_msgs/msg/mru_data.hpp>
#include <usv_msgs/msg/svp_data.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "usv_sensors/sensor_simulators.hpp"

class SensorSimNode : public rclcpp::Node {
public:
    SensorSimNode() : Node("sensor_sim_node"), tf_broadcaster_(*this) {
        declare_parameter("water_depth", 20.0);
        declare_parameter("mbes_rate", 5.0);
        declare_parameter("dvl_rate", 5.0);
        declare_parameter("mru_rate", 100.0);
        declare_parameter("svp_rate", 0.1);
        
        double water_depth = get_parameter("water_depth").as_double();
        
        usv_sensors::MBESConfig mbes_config;
        mbes_config.update_rate = get_parameter("mbes_rate").as_double();
        mbes_sim_ = std::make_unique<usv_sensors::MESSimulator>(mbes_config);
        
        usv_sensors::DVLConfig dvl_config;
        dvl_config.update_rate = get_parameter("dvl_rate").as_double();
        dvl_sim_ = std::make_unique<usv_sensors::DVLSimulator>(dvl_config);
        
        mru_sim_ = std::make_unique<usv_sensors::MRUSimulator>(get_parameter("mru_rate").as_double());
        svp_sim_ = std::make_unique<usv_sensors::SVPSimulator>(get_parameter("svp_rate").as_double());
        
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/usv/navigation/odometry", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                current_odom_ = *msg;
                odom_received_ = true;
            });
        
        mbes_pub_ = create_publisher<usv_msgs::msg::MBESPing>(
            "/usv/sensors/mbes", 10);
        dvl_pub_ = create_publisher<usv_msgs::msg::DVLData>(
            "/usv/sensors/dvl", 10);
        mru_pub_ = create_publisher<usv_msgs::msg::MRUData>(
            "/usv/sensors/mru", 10);
        svp_pub_ = create_publisher<usv_msgs::msg::SVPData>(
            "/usv/sensors/svp", 10);
        imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(
            "/usv/sensors/imu", 10);
        gps_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/usv/sensors/gps/pose", 10);
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            "/usv/navigation/wheel_odom", 10);
        
        init_odom_.header.frame_id = "odom";
        init_odom_.child_frame_id = "base_link";
        init_odom_.pose.pose.position.x = 0.0;
        init_odom_.pose.pose.position.y = 0.0;
        init_odom_.pose.pose.position.z = 0.0;
        init_odom_.pose.pose.orientation.w = 1.0;
        init_odom_.twist.twist.linear.x = 0.5;
        
        mbes_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / mbes_config.update_rate)),
            [this, water_depth]() {
                auto odom = odom_received_ ? current_odom_ : init_odom_;
                mbes_pub_->publish(mbes_sim_->generatePing(odom, water_depth));
            });
        
        dvl_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / dvl_config.update_rate)),
            [this, water_depth]() {
                auto odom = odom_received_ ? current_odom_ : init_odom_;
                dvl_pub_->publish(dvl_sim_->generateData(odom, water_depth));
            });
        
        mru_timer_ = create_wall_timer(
            std::chrono::milliseconds(10),
            [this]() {
                auto odom = odom_received_ ? current_odom_ : init_odom_;
                mru_pub_->publish(mru_sim_->generateData(odom));
            });
        
        svp_timer_ = create_wall_timer(
            std::chrono::seconds(10),
            [this]() {
                svp_pub_->publish(svp_sim_->generateData(15.0));
            });
        
        sensor_timer_ = create_wall_timer(
            std::chrono::milliseconds(50),
            [this]() {
                rclcpp::Time now = this->now();
                
                init_odom_.header.stamp = now;
                init_odom_.pose.pose.position.x += 0.01;
                odom_pub_->publish(init_odom_);
                
                geometry_msgs::msg::PoseWithCovarianceStamped gps_pose;
                gps_pose.header.stamp = now;
                gps_pose.header.frame_id = "map";
                gps_pose.pose.pose = init_odom_.pose.pose;
                gps_pub_->publish(gps_pose);
                
                sensor_msgs::msg::Imu imu_msg;
                imu_msg.header.stamp = now;
                imu_msg.header.frame_id = "imu_link";
                imu_msg.orientation.w = 1.0;
                imu_msg.angular_velocity.z = 0.01;
                imu_msg.linear_acceleration.x = 0.1;
                imu_pub_->publish(imu_msg);
                
                geometry_msgs::msg::TransformStamped tf;
                tf.header.stamp = now;
                tf.header.frame_id = "odom";
                tf.child_frame_id = "base_link";
                tf.transform.translation.x = init_odom_.pose.pose.position.x;
                tf.transform.translation.y = init_odom_.pose.pose.position.y;
                tf.transform.translation.z = init_odom_.pose.pose.position.z;
                tf.transform.rotation = init_odom_.pose.pose.orientation;
                tf_broadcaster_.sendTransform(tf);
            });
        
        RCLCPP_INFO(get_logger(), "Sensor simulation node initialized");
    }

private:
    std::unique_ptr<usv_sensors::MESSimulator> mbes_sim_;
    std::unique_ptr<usv_sensors::DVLSimulator> dvl_sim_;
    std::unique_ptr<usv_sensors::MRUSimulator> mru_sim_;
    std::unique_ptr<usv_sensors::SVPSimulator> svp_sim_;
    
    nav_msgs::msg::Odometry current_odom_;
    nav_msgs::msg::Odometry init_odom_;
    bool odom_received_ = false;
    
    tf2_ros::TransformBroadcaster tf_broadcaster_;
    
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    
    rclcpp::Publisher<usv_msgs::msg::MBESPing>::SharedPtr mbes_pub_;
    rclcpp::Publisher<usv_msgs::msg::DVLData>::SharedPtr dvl_pub_;
    rclcpp::Publisher<usv_msgs::msg::MRUData>::SharedPtr mru_pub_;
    rclcpp::Publisher<usv_msgs::msg::SVPData>::SharedPtr svp_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr gps_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    
    rclcpp::TimerBase::SharedPtr mbes_timer_;
    rclcpp::TimerBase::SharedPtr dvl_timer_;
    rclcpp::TimerBase::SharedPtr mru_timer_;
    rclcpp::TimerBase::SharedPtr svp_timer_;
    rclcpp::TimerBase::SharedPtr sensor_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorSimNode>());
    rclcpp::shutdown();
    return 0;
}
