#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <usv_msgs/msg/mission_status.hpp>
#include <vector>
#include <cmath>

class SurveyController : public rclcpp::Node {
public:
    SurveyController() : Node("survey_controller") {
        declare_parameter("survey_spacing", 20.0);
        declare_parameter("survey_speed", 2.0);
        declare_parameter("waypoint_radius", 3.0);
        declare_parameter("survey_area_x", 200.0);
        declare_parameter("survey_area_y", 200.0);
        
        survey_spacing_ = get_parameter("survey_spacing").as_double();
        survey_speed_ = get_parameter("survey_speed").as_double();
        waypoint_radius_ = get_parameter("waypoint_radius").as_double();
        survey_area_x_ = get_parameter("survey_area_x").as_double();
        survey_area_y_ = get_parameter("survey_area_y").as_double();
        
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/usv/navigation/odometry", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                current_odom_ = *msg;
                odom_received_ = true;
            });
        
        path_pub_ = create_publisher<nav_msgs::msg::Path>("/usv/mission/survey_path", 10);
        cmd_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/usv/control/cmd_vel", 10);
        status_pub_ = create_publisher<usv_msgs::msg::MissionStatus>("/usv/mission/status", 10);
        
        generate_survey_path();
        
        control_timer_ = create_wall_timer(
            std::chrono::milliseconds(100),
            [this]() { controlLoop(); });
        
        RCLCPP_INFO(get_logger(), "Survey controller initialized with %zu waypoints", survey_path_.poses.size());
    }

private:
    void generate_survey_path() {
        survey_path_.header.frame_id = "map";
        survey_path_.header.stamp = now();
        
        int num_lines = static_cast<int>(survey_area_y_ / survey_spacing_);
        bool go_right = true;
        
        for (int i = 0; i <= num_lines; ++i) {
            double y = -survey_area_y_ / 2 + i * survey_spacing_;
            
            geometry_msgs::msg::PoseStamped pose1, pose2;
            pose1.header.frame_id = "map";
            pose1.pose.position.x = go_right ? -survey_area_x_ / 2 : survey_area_x_ / 2;
            pose1.pose.position.y = y;
            pose1.pose.position.z = 0;
            pose1.pose.orientation.w = 1.0;
            
            pose2.header.frame_id = "map";
            pose2.pose.position.x = go_right ? survey_area_x_ / 2 : -survey_area_x_ / 2;
            pose2.pose.position.y = y;
            pose2.pose.position.z = 0;
            pose2.pose.orientation.w = 1.0;
            
            if (go_right) {
                survey_path_.poses.push_back(pose1);
                survey_path_.poses.push_back(pose2);
            } else {
                survey_path_.poses.push_back(pose2);
                survey_path_.poses.push_back(pose1);
            }
            
            go_right = !go_right;
        }
        
        path_pub_->publish(survey_path_);
        current_waypoint_idx_ = 0;
    }
    
    void controlLoop() {
        if (!odom_received_ || survey_path_.poses.empty()) return;
        
        if (current_waypoint_idx_ >= survey_path_.poses.size()) {
            usv_msgs::msg::MissionStatus status;
            status.header.stamp = now();
            status.state = usv_msgs::msg::MissionStatus::STATE_STATION_KEEP;
            status.state_name = "SURVEY_COMPLETE";
            status.progress = 100.0f;
            status_pub_->publish(status);
            return;
        }
        
        auto& target = survey_path_.poses[current_waypoint_idx_];
        
        double dx = target.pose.position.x - current_odom_.pose.pose.position.x;
        double dy = target.pose.position.y - current_odom_.pose.pose.position.y;
        double distance = std::sqrt(dx * dx + dy * dy);
        
        if (distance < waypoint_radius_) {
            current_waypoint_idx_++;
            RCLCPP_INFO(get_logger(), "Reached waypoint %zu, proceeding to next", current_waypoint_idx_);
            return;
        }
        
        double target_heading = std::atan2(dy, dx);
        
        geometry_msgs::msg::TwistStamped cmd;
        cmd.header.stamp = now();
        cmd.twist.linear.x = survey_speed_;
        cmd.twist.angular.z = target_heading;
        
        cmd_vel_pub_->publish(cmd);
        
        usv_msgs::msg::MissionStatus status;
        status.header.stamp = now();
        status.state = usv_msgs::msg::MissionStatus::STATE_SURVEY;
        status.state_name = "SURVEY";
        status.progress = 100.0f * current_waypoint_idx_ / survey_path_.poses.size();
        status.waypoints_completed = current_waypoint_idx_;
        status.waypoints_total = survey_path_.poses.size();
        status_pub_->publish(status);
    }
    
    double survey_spacing_;
    double survey_speed_;
    double waypoint_radius_;
    double survey_area_x_;
    double survey_area_y_;
    
    nav_msgs::msg::Odometry current_odom_;
    nav_msgs::msg::Path survey_path_;
    size_t current_waypoint_idx_ = 0;
    bool odom_received_ = false;
    
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<usv_msgs::msg::MissionStatus>::SharedPtr status_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SurveyController>());
    rclcpp::shutdown();
    return 0;
}
