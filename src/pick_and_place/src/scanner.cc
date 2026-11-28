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
#include "tf2/LinearMath/Quaternion.h"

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
                tf2::Quaternion q_attach_tmp = {start_pose_.orientation.x, start_pose_.orientation.y, start_pose_.orientation.z, start_pose_.orientation.w};
                tf2::Quaternion result = q_attach_tmp * q_offset_;
                result.normalize();
                q_tip_.x = result.x();
                q_tip_.y = result.y();
                q_tip_.z = result.z();
                q_tip_.w = result.w();

                // Add current_pose's position to the array of points that the trajectory follows
                waypoints_.push_back({start_pose_.position.x, start_pose_.position.y, start_pose_.position.z});
                waypoints_.insert(waypoints_.begin(), {start_pose_.position.x, start_pose_.position.y, start_pose_.position.z});
                isSaved_ = true;
                RCLCPP_INFO(this->get_logger(),"Current pose was saved correctly!");
            }
        }

        std::vector<geometry_msgs::msg::Pose> generateRectilinearTraj(const std::array<double, 3> &pi, const std::array<double, 3> &pf){
            
            // Find total length of the segment
            const double dx = pf[0] - pi[0];
            const double dy = pf[1] - pi[1];
            const double dz = pf[2] - pi[2];
            const double segment_length = std::sqrt(dx*dx + dy*dy + dz*dz);
            
            if (segment_length < (sc_d_*sc_d_)/sc_dd_ ){
                RCLCPP_ERROR(this->get_logger(), "Trajectory is not feasible!");
                return {};
            }
            else{
                double tc = sc_d_/sc_dd_;
                double tf = (sc_d_*sc_d_ + sc_dd_*segment_length)/(sc_d_*sc_dd_);
                
                std::size_t N = static_cast<std::size_t>(std::round(tf*Fs_)+1);
                std::vector<geometry_msgs::msg::Pose> total_pose;
                total_pose.reserve(N);

                std::array<double, 3> tangent_vector = {dx/segment_length, dy/segment_length, dz/segment_length};
                for (std::size_t k=0; k<N; k++){
                    double t = k*tf/(N-1);
                    double s = 0;
                    if (t <= tc){
                        s = (sc_d_ / (2*tc) ) * (t*t);
                    }
                    else if (t > tf-tc){
                        s = segment_length - (sc_d_ / (2*tc) ) * ((tf-t)*(tf-t));
                    }
                    else{
                        s = sc_d_ * (t- (tc/2) );
                    }
                    
                    geometry_msgs::msg::Pose sample;
                    sample.position.x = pi[0] + s*tangent_vector[0];
                    sample.position.y = pi[1] + s*tangent_vector[1];
                    sample.position.z = pi[2] + s*tangent_vector[2];
                    sample.orientation = q_tip_;
                    total_pose.push_back(sample);
                }
                return total_pose;

            }

        }

        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr subscription_;
        geometry_msgs::msg::Pose start_pose_;
        bool isSaved_ {false};
        
        // Time law parameters
        double Fs_ {20}; // Simulation time = 50ms, Fs cannot be greater
        double sc_dd_ {1}; 
        double sc_d_ {0.5};
        tf2::Quaternion q_offset_ {-0.707, 0.707, 0, 0};
        geometry_msgs::msg::Quaternion q_tip_;
        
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
