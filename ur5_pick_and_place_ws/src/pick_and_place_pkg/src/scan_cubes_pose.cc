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

#include <array>
#include <math.h>
#include <memory>
#include <cmath>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"

using std::placeholders::_1;

class CubesPoseScanner: public rclcpp::Node
{
    public:
        CubesPoseScanner(): Node("cubes_pose_scanner")
        {
            // /current_pose is published by Coppelia once per simulation step
            current_pose_sub_ = this->create_subscription<geometry_msgs::msg::Pose>("/current_pose", 10, std::bind(&CubesPoseScanner::getCurrentPoseCallback, this, _1));
             // the first message gives the starting pose, the next ones are used as the "clock" of the trajectory

        }

    private:
        // Called every time Coppelia publishes /current_pose (= every simulation step)
        void getCurrentPoseCallback(const geometry_msgs::msg::Pose::SharedPtr msg){
            // First message: save the starting pose and build the whole trajectory            
            if (!is_current_pose_saved_){
                current_pose_ = *msg;
                
                // Add current pose at beginning and at the end of waypoints_
                waypoints_.push_back(current_pose_.position);
                waypoints_.insert(waypoints_.begin(), current_pose_.position);

                is_current_pose_saved_ = true;
                RCLCPP_INFO(this->get_logger(), "CurrentPose was saved successfully!");


            }
        }
        
        // Using trapezoidal profile for the velocity in the time law
        void buildRectilinearSegment(const std::array<double,3> pi, const std::array<double,3> pf){
                
            // Compute length of the segment
            const double dx = pf[0]-pi[0];
            const double dy = pf[1]-pi[1];
            const double dz = pf[2]-pi[2];

            const double segment_len = std::sqrt(dx*dx + dy*dy + dz*dz);
            
            if (segment_len < (sc_d_*sc_d_)/sc_dd_){
                sc_d_ = std::sqrt(sc_dd_*segment_len);
                RCLCPP_INFO(this->get_logger(), "Maximum velocity not reached: traingular profile\n");
            }
            else{
                double tc = sc_d_/sc_dd_;
                double tf = (sc_d_*sc_d_ + sc_dd_*segment_len)/(sc_dd_*sc_dd_);
            
                int N = static_cast<std::size_t>(std::round(tf*Fs_) + 1);
                std::array<double, 3> tangen_vector = {dx/segment_len, dy/segment_len, dz/segment_len};
                std::vector<geometry_msgs::msg::Pose> total_segment_poses;
                total_segment_poses.reserve(N);
                
                for(std::size_t k=0; k<N; k++){
                    double t = k*tf/(N-1);
                    double s = 0;
                    // Acc
                    if (t <= tc){s = sc_d_/(2*tc) * (t*t);}
                    // Dec
                    else if (t > tf-tc){s = segment_length - (sc_d_ / (2*tc) ) * ((tf-t)*(tf-t));}
                    // Const
                    else{s = sc_d_ * (t- (tc/2) );}

                    // Set position to the one computed here, set orientation equal to tip orientation                    
                    geometry_msgs::msg::Pose sample;
                    sample.position.x = pi[0] + s*tangent_vector[0];
                    sample.position.y = pi[1] + s*tangent_vector[1];
                    sample.position.z = pi[2] + s*tangent_vector[2];

                    total_segment_poses.push_back(sample);
                }
                return total_segment_poses;  
            }
        }

        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr current_pose_sub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr desired_pose_pub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr is_scan_done_pub_;


        bool is_current_pose_saved_ = false;
        bool isDone_ {false};

        geometry_msgs::msg::Pose current_pose_;

        double sc_d_  = 0.0;
        double sc_dd_ = 0.0;
        // Simulation step = 50 ms --> one sample per simulation step        
        double Fs_ = 20;

        std::vector<std::array<double, 3>> waypoints_ = {
                                                        {-0.11, -0.15, 1.144},
                                                        {-0.35, -0.15, 1.144},
                                                        {-0.35, -0.55, 1.144},
                                                        {-0.11, -0.55, 1.144}
                                                        };
        std::vector<geometry_msgs::msg::Pose> trajectory_; // All the samples of all the segments, one after the other

};



// In the main function usually you do not call class methods. Callback are used instead. Keep the main as it is.
int main(int argc, char * argv[]){
    
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<CubesPoseScanner>());
    rclcpp::shutdown();
    return 0;
}
