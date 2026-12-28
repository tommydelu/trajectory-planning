#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "std_msgs/msg/bool.hpp"

using std::placeholders::_1;

class PickAndPlace: public rclcpp::Node
{
    public:
        PickAndPlace(): Node("pick_and_place"){
            red_cube_pose_sub_    = this->create_subscription<geometry_msgs::msg::Pose>("/vision/red_cube", 10, std::bind(&PickAndPlace::red_pose_callback, this, _1));
            yellow_cube_pose_sub_ = this->create_subscription<geometry_msgs::msg::Pose>("/vision/yellow_cube", 10, std::bind(&PickAndPlace::yellow_pose_callback, this, _1));
            green_cube_pose_sub_  = this->create_subscription<geometry_msgs::msg::Pose>("/vision/green_cube", 10, std::bind(&PickAndPlace::green_pose_callback, this, _1));
            blue_cube_pose_sub_   = this->create_subscription<geometry_msgs::msg::Pose>("/vision/blue_cube", 10, std::bind(&PickAndPlace::blue_pose_callback, this, _1));
            target_pose_sub_      = this->create_subscription<geometry_msgs::msg::Pose>("/stack_target_pose", 10, std::bind(&PickAndPlace::target_pose_callback, this, _1));

            // Same QoS of the publisher (transient_local): the message is received even if this node starts after the end of the scan
            scan_done_sub_ = this->create_subscription<std_msgs::msg::Bool>("/scanning_done", rclcpp::QoS(1).transient_local(), std::bind(&PickAndPlace::scan_done_callback, this, _1));
        }

    private:

        // The poses are saved only during the scan. After it, the camera sees the cubes again while the robot
        // picks them, and publishes new poses (also of the cube in the gripper): they must be ignored.
        void red_pose_callback(const geometry_msgs::msg::Pose::SharedPtr msg){
            if (is_scan_done_){ return; }
            red_cube_pose_ = *msg;
            is_red_saved_ = true;
        }

        void yellow_pose_callback(const geometry_msgs::msg::Pose::SharedPtr msg){
            if (is_scan_done_){ return; }
            yellow_cube_pose_ = *msg;
            is_yellow_saved_ = true;
        }

        void green_pose_callback(const geometry_msgs::msg::Pose::SharedPtr msg){
            if (is_scan_done_){ return; }
            green_cube_pose_ = *msg;
            is_green_saved_ = true;
        }

        void blue_pose_callback(const geometry_msgs::msg::Pose::SharedPtr msg){
            if (is_scan_done_){ return; }
            blue_cube_pose_ = *msg;
            is_blue_saved_ = true;
        }

        void target_pose_callback(const geometry_msgs::msg::Pose::SharedPtr msg){
            if (is_scan_done_){ return; }
            target_pose_ = *msg;
            is_target_saved_ = true;
        }

        // Called once, when the scanner has finished
        void scan_done_callback(const std_msgs::msg::Bool::SharedPtr msg){
            if (!msg->data || is_scan_done_){ return; }
            is_scan_done_ = true;

            RCLCPP_INFO(this->get_logger(), "Scan completed, saved poses:");
            print_pose("red", is_red_saved_, red_cube_pose_);
            print_pose("yellow", is_yellow_saved_, yellow_cube_pose_);
            print_pose("green", is_green_saved_, green_cube_pose_);
            print_pose("blue", is_blue_saved_, blue_cube_pose_);
            print_pose("stack target", is_target_saved_, target_pose_);
        }

        void print_pose(const char *name, bool is_saved, const geometry_msgs::msg::Pose &pose){
            if (!is_saved){
                RCLCPP_WARN(this->get_logger(), "%s: NOT FOUND", name);
                return;
            }
            RCLCPP_INFO(this->get_logger(), "%s: position = [%.3f %.3f %.3f], orientation = [%.3f %.3f %.3f %.3f]", name,
                        pose.position.x, pose.position.y, pose.position.z,
                        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
        }

        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr red_cube_pose_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr green_cube_pose_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr yellow_cube_pose_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr blue_cube_pose_sub_;

        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr target_pose_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr scan_done_sub_;

        // Saved poses
        geometry_msgs::msg::Pose red_cube_pose_;
        geometry_msgs::msg::Pose yellow_cube_pose_;
        geometry_msgs::msg::Pose green_cube_pose_;
        geometry_msgs::msg::Pose blue_cube_pose_;
        geometry_msgs::msg::Pose target_pose_;

        // true when the corresponding pose has been received
        bool is_red_saved_    = false;
        bool is_yellow_saved_ = false;
        bool is_green_saved_  = false;
        bool is_blue_saved_   = false;
        bool is_target_saved_ = false;

        bool is_scan_done_    = false;
};

int main(int argc, char *argv[]){
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<PickAndPlace>());
    rclcpp::shutdown();
    return 0;
}
