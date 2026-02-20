#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <usv_msgs/msg/mbes_ping.hpp>
#include <usv_msgs/msg/dvl_data.hpp>
#include <usv_msgs/msg/mru_data.hpp>
#include <usv_msgs/msg/svp_data.hpp>
#include "usv_sensors/sensor_simulators.hpp"

class SensorSimNode : public rclcpp::Node {
public:
    SensorSimNode() : Node("sensor_sim_node") {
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
        
        mbes_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / mbes_config.update_rate)),
            [this, water_depth]() {
                if (odom_received_) {
                    mbes_pub_->publish(mbes_sim_->generatePing(current_odom_, water_depth));
                }
            });
        
        dvl_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / dvl_config.update_rate)),
            [this, water_depth]() {
                if (odom_received_) {
                    dvl_pub_->publish(dvl_sim_->generateData(current_odom_, water_depth));
                }
            });
        
        mru_timer_ = create_wall_timer(
            std::chrono::milliseconds(10),
            [this]() {
                if (odom_received_) {
                    mru_pub_->publish(mru_sim_->generateData(current_odom_));
                }
            });
        
        svp_timer_ = create_wall_timer(
            std::chrono::seconds(10),
            [this]() {
                svp_pub_->publish(svp_sim_->generateData(15.0));
            });
        
        RCLCPP_INFO(get_logger(), "Sensor simulation node initialized");
    }

private:
    std::unique_ptr<usv_sensors::MESSimulator> mbes_sim_;
    std::unique_ptr<usv_sensors::DVLSimulator> dvl_sim_;
    std::unique_ptr<usv_sensors::MRUSimulator> mru_sim_;
    std::unique_ptr<usv_sensors::SVPSimulator> svp_sim_;
    
    nav_msgs::msg::Odometry current_odom_;
    bool odom_received_ = false;
    
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    
    rclcpp::Publisher<usv_msgs::msg::MBESPing>::SharedPtr mbes_pub_;
    rclcpp::Publisher<usv_msgs::msg::DVLData>::SharedPtr dvl_pub_;
    rclcpp::Publisher<usv_msgs::msg::MRUData>::SharedPtr mru_pub_;
    rclcpp::Publisher<usv_msgs::msg::SVPData>::SharedPtr svp_pub_;
    
    rclcpp::TimerBase::SharedPtr mbes_timer_;
    rclcpp::TimerBase::SharedPtr dvl_timer_;
    rclcpp::TimerBase::SharedPtr mru_timer_;
    rclcpp::TimerBase::SharedPtr svp_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorSimNode>());
    rclcpp::shutdown();
    return 0;
}
