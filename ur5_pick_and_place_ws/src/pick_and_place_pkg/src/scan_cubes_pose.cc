/*---------------------------------------------------------------------------------------------------------------------------------------------------------------
/ Scanning node: design a trajectory that scan all the cubes from the top, by exploiting the fact that when a cube is inside the camera's FOV, its position will / be automaticaly published thanks to a lua script attached to the camera.
/ Steps:
/ 1) Create a subscriber: subscribe to /current_pose
/ 2) Check that current pose is w.r.t the correct frame, otherwise use tf to get the correct one
/ 3) Once we have the starting point of the trajectory, looking at the scene understand where you want the trajectory to pass through
/ 4) Design the trajectory using composition of geometric primitives (rectilinear and circular paths) with a trapezoidale time law
/ 5) Define a time vector with Fc = simulation step, and at each step publish on /desired_pose the Pose for the EE to reach
/ 6) When the trajectory is completed, send a message so that other tasks can start
/ 7) Handle case of cubes not found
---------------------------------------------------------------------------------------------------------------------------------------------------------------*/

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"

using std::placeholders::_1;

class CubesPoseScanner: public rclcpp::Node
{
    public:
        CubesPoseScanner(): Node("cubes_pose_scanner")
        {
            current_pose_sub_ = this->create_subscription<geometry_msgs::msg::Pose>("/current_pose", 10, std::bind(&CubesPoseScanner::getCurrentPoseCallback, this, _1));

        }

    private:
        void getCurrentPoseCallback(const geometry_msgs::msg::Pose::SharedPtr msg){
            if (!is_current_pose_saved_){
                current_pose_ = *msg;
                is_current_pose_saved_ = true;
                RCLCPP_INFO(this->get_logger(), "CurrentPose was saved successfully!");
            }
        }

        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr current_pose_sub_;
        bool is_current_pose_saved_ = false;
        geometry_msgs::msg::Pose current_pose_;
};




int main(int argc, char * argv[]){
    
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<CubesPoseScanner>());
    rclcpp::shutdown();
    return 0;
}
