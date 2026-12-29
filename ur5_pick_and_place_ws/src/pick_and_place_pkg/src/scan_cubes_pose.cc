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
#include <cstddef>
#include <math.h>
#include <memory>
#include <cmath>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/LinearMath/Quaternion.h" // To transform Attach point orientation to Tip orientation

using std::placeholders::_1;

class CubesPoseScanner: public rclcpp::Node
{
    public:
        CubesPoseScanner(): Node("cubes_pose_scanner")
        {
            // /current_pose is published by Coppelia once per simulation step
            current_pose_sub_ = this->create_subscription<geometry_msgs::msg::Pose>("/current_pose", 10, std::bind(&CubesPoseScanner::getCurrentPoseCallback, this, _1));
             // the first message gives the starting pose, the next ones are used as the "clock" of the trajectory
             desired_pose_pub_ = this->create_publisher<geometry_msgs::msg::Pose>("/desired_pose", 1);
             // transient_local: a node that subscribes later still receives the last message
            is_scan_done_pub_ = this->create_publisher<std_msgs::msg::Bool>("/scanning_done", rclcpp::QoS(1).transient_local());
        }

    private:
        // Called every time Coppelia publishes /current_pose (= every simulation step)
        void getCurrentPoseCallback(const geometry_msgs::msg::Pose::SharedPtr msg){
            // First message: save the starting pose and build the whole trajectory            
            if (!is_current_pose_saved_){
                current_pose_ = *msg;

                // Get attach point quaterions of type tf2::Quaternion --> trasform into tip quaternions using constant tf --> get back to geometry_msgs::Quaternion
                tf2::Quaternion attachPoint_ori = {current_pose_.orientation.x, current_pose_.orientation.y, current_pose_.orientation.z, current_pose_.orientation.w};
                tf2::Quaternion tip_ori = attachPoint_ori * attachPnt_to_tip_ori;

                tip_ori.normalize();
                q_tip_.x = tip_ori.x();
                q_tip_.y = tip_ori.y();
                q_tip_.z = tip_ori.z();
                q_tip_.w = tip_ori.w();
                
                // Add current pose at beginning and at the end of waypoints_
                std::array<double, 3> current_pose_pos = {current_pose_.position.x, current_pose_.position.y, current_pose_.position.z};
                waypoints_.push_back(current_pose_pos);
                waypoints_.insert(waypoints_.begin(), current_pose_pos);

                is_current_pose_saved_ = true;
                RCLCPP_INFO(this->get_logger(), "CurrentPose was saved successfully!");

                // Now that the starting point is known, compute the whole trajectory once
                buildTrajectory();
            }
            // Next messages: one simulation step has passed --> publish the next sample
            else{
                publishTrajSample();
            }

        }
        
        // This function given an initial and final point, compute a rectilinear path with a trapezoidal time law for the s parameter. For each value of s, a sample is built and pushed back into a resulting structure to store every sample (vector of poses).
        std::vector<geometry_msgs::msg::Pose> buildRectilinearSegment(const std::array<double,3> &pi, const std::array<double,3> &pf){

            double sc_d  = sc_d_;            
                
            // Compute length of the segment
            const double dx = pf[0]-pi[0];
            const double dy = pf[1]-pi[1];
            const double dz = pf[2]-pi[2];

            const double segment_len = std::sqrt(dx*dx + dy*dy + dz*dz);

            if (segment_len < 1e-4){ return {}; }
            
            if (segment_len < (sc_d*sc_d)/sc_dd_){
                sc_d = std::sqrt(sc_dd_*segment_len);
                RCLCPP_INFO(this->get_logger(), "Maximum velocity not reached: traingular profile\n");
            }
            
            double tc = sc_d/sc_dd_;
            double tf = (sc_d*sc_d + sc_dd_*segment_len)/(sc_d*sc_dd_);
        
            std::size_t N = static_cast<std::size_t>(std::round(tf*Fs_) + 1); // Num of samples
            std::array<double, 3> tangent_vector = {dx/segment_len, dy/segment_len, dz/segment_len};
            std::vector<geometry_msgs::msg::Pose> total_segment_poses;
            total_segment_poses.reserve(N);
            
            for(std::size_t k=0; k<N; k++){
                double t = k*tf/(N-1);
                double s = 0;
                // Acc
                if (t <= tc){s = sc_d/(2*tc) * (t*t);}
                // Dec
                else if (t > tf-tc){s = segment_len - (sc_d / (2*tc) ) * ((tf-t)*(tf-t));}
                // Const
                else{s = sc_d * (t- (tc/2) );}

                // Set position to the one computed here, set orientation equal to tip orientation                    
                geometry_msgs::msg::Pose sample;
                sample.position.x = pi[0] + s*tangent_vector[0];
                sample.position.y = pi[1] + s*tangent_vector[1];
                sample.position.z = pi[2] + s*tangent_vector[2];
                sample.orientation = q_tip_;

                total_segment_poses.push_back(sample);
            }
            return total_segment_poses;  
            
        }

         // This function computes all the segments between consecutive waypoints and puts them one after the other in trajectory_
        void buildTrajectory(){

            // 6 waypoints --> 5 segments: (0->1), (1->2), (2->3), (3->4), (4->5)
            for (std::size_t i = 0; i < waypoints_.size()-1; i++){
                std::vector<geometry_msgs::msg::Pose> segment = buildRectilinearSegment(waypoints_[i], waypoints_[i+1]);

                if (segment.empty()){
                    continue;
                }

                if (i == 0){
                    trajectory_.insert(trajectory_.end(), segment.begin(), segment.end());
                }
                else{
                    // Skip the first sample: it is equal to the last sample of the previous segment
                    trajectory_.insert(trajectory_.end(), segment.begin() + 1, segment.end());
                }
            }

            RCLCPP_INFO(this->get_logger(), "Trajectory built: %zu samples", trajectory_.size());
        }

          // Called by currentPoseCallback at every simulation step: publish one sample of the trajectory and move to the next one
        void publishTrajSample(){

            // Trajectory not built (a segment was not feasible)
            if (trajectory_.empty()){
                return;
            }

            if (idx_ < trajectory_.size()){
                desired_pose_pub_->publish(trajectory_[idx_]);
                idx_++;
            }
            // Trajectory finished: notify the other nodes only once
            else if (!isDone_){
                RCLCPP_INFO(this->get_logger(), "All trajectories have been completed!");
                std_msgs::msg::Bool done_msg;
                done_msg.data = true;
                is_scan_done_pub_->publish(done_msg);
                isDone_ = true;
            }
        }

        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr current_pose_sub_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr desired_pose_pub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr is_scan_done_pub_;


        bool is_current_pose_saved_ = false;
        bool isDone_ {false};

        geometry_msgs::msg::Pose current_pose_;

        double sc_d_  = 0.25;
        double sc_dd_ = 0.5;
        // Simulation step = 50 ms --> one sample per simulation step        
        double Fs_ = 20;

        std::vector<std::array<double, 3>> waypoints_ = {
                                                        {-0.11, -0.15, 1.144},
                                                        {-0.35, -0.15, 1.144},
                                                        {-0.35, -0.55, 1.144},
                                                        {-0.11, -0.55, 1.144}
                                                        };
        std::vector<geometry_msgs::msg::Pose> trajectory_; // All the samples of all the segments, one after the other

        tf2::Quaternion attachPnt_to_tip_ori {-0.707, 0.707, 0, 0}; // quaternions that bring attach frame into tip frame
        geometry_msgs::msg::Quaternion q_tip_;

       
        std::size_t idx_ {0}; // Index of the next sample to publish

};



// In the main function usually you do not call class methods. Callback are used instead. Keep the main as it is.
int main(int argc, char * argv[]){
    
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<CubesPoseScanner>());
    rclcpp::shutdown();
    return 0;
}
