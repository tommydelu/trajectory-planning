/*---------------------------------------------------------------------------------------------------------------------------------------------------------------
/ Scanning node: design a trajectory that scan all the cubes from the top, by exploiting the fact that when a cube is inside the camera's FOV, its position will / be automaticaly published thanks to a lua script attached to the camera.
/ Steps:
/ 1) Create a subscriber: subscribe to /current_pose a get the current pose of the attachpoint/end-effector
/ 2) Check that current pose is w.r.t the correct frame, otherwise use tf to get the correct one
/ 3) Once we have the starting point of the trajectory, looking at the scene understand where you want the trajectory to pass through
/ 4) Design the trajectory using composition of geometric primitives (rectilinear and circular paths) with a trapezoidale time law
/ 5) Define a time vector with Fc = simulation step, and at each step publish on /desired_pose the Pose for the EE to reach
/ 6) When the trajectory is completed, send a message so that other tasks can start
/ 7) Handle case of cubes not found
---------------------------------------------------------------------------------------------------------------------------------------------------------------*/
#include <memory>
#include <cmath>
#include <vector>
#include <array>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"

using std::placeholders::_1;

class Scanner: public rclcpp::Node
{
    public:
        Scanner(): Node("scanner"){
            subscription_ = this->create_subscription<geometry_msgs::msg::Pose>("/current_pose", 10, std::bind(&Scanner::saveCurrentPose, this, _1));
        }

    private:
        void saveCurrentPose(const geometry_msgs::msg::Pose::SharedPtr msg){
            // Save and print on the console once
            if (!isSaved_){
                start_pose_ = *msg;
                // Add current_pose's position to the array of points that the trajectory follows
                waypoints_.push_back({start_pose_.position.x, start_pose_.position.y, start_pose_.position.z});
                waypoints_.insert(waypoints_.begin(), {start_pose_.position.x, start_pose_.position.y, start_pose_.position.z});
                isSaved_ = true;
                RCLCPP_INFO(this->get_logger(),"Current pose was saved correctly!");
            }
        }

        void generateRectilinearTraj(const std::array<double, 3> &pi, const std::array<double, 3> &pf){

            const double dx = pf[0] - pi[0];
            const double dy = pf[1] - pi[1];
            const double dz = pf[2] - pi[2];

            const double segment_length = std::sqrt(dx*dx + dy*dy + dz*dz);




        }

        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr subscription_;
        geometry_msgs::msg::Pose start_pose_;
        bool isSaved_ {false};
        double Fs {20};
        double alpha {0.2};
        std::vector<std::array<double, 3>> waypoints_ {
            {-0.11, -0.15, 1.144},
            {-0.35, -0.15, 1.144},
            {-0.35, -0.7, 1.144},
            {-0.11, -0.7, 1.144}
        };

};


// In the main function usually you do not call class methods. Callback are used instead. Keep the main as it is.
int main(int argc, char * argv[]){
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Scanner>());
    rclcpp::shutdown();
    return 0;
}
