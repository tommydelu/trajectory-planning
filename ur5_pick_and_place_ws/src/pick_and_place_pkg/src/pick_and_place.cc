/*----------------------------------------------------------------------------------------------------------------------
/ PICK AND PLACE NODE: pick the four cubes from the table and stack them on the target pose, with the right orientation.
/ Steps:
/ 1) During the scan, save the poses of the cubes and of the target (published by the simulator)
/ 2) When /scanning_done arrives, stop saving the poses: from now on /current_pose is used as the clock of the motion
/ 3) Sort the cubes by their distance from the target: if a cube is already on the target, it must be the first one
/ 4) For each cube build 6 rectilinear segments (above the cube, down, up, above the target, down, up), with a trapezoidal
/    time law for the position and the slerp for the orientation. Wait 1 s every time the gripper closes or opens
/ 5) At each simulation step publish one sample: the pose on /desired_pose and the gripper command on /gripper_cmd
/ Parameters: max_vel [m/s] and max_acc [m/s^2], the limits of the trapezoidal time law (they must be positive)
----------------------------------------------------------------------------------------------------------------------*/

#include <functional>
#include <memory>
#include <cmath>
#include <vector>
#include <array>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/LinearMath/Quaternion.h"

using std::placeholders::_1;

/*-----------------------------------------------------------------------------------------------/
/ One sample of the trajectory: pose of the tip and state of the gripper (true = closed, false = /
/ open).                                                                                         /
/-----------------------------------------------------------------------------------------------*/
struct Sample
{
    geometry_msgs::msg::Pose pose;
    bool gripper_status;
};

class PickAndPlace: public rclcpp::Node
{
    public:
        /*-----------------------------------------------------------------------------------------/
        / Constructor: read the parameters, create the subscribers and the publishers of the node. /
        /-----------------------------------------------------------------------------------------*/
        PickAndPlace(): Node("pick_and_place")
        {
            sc_d_  = this->declare_parameter<double>("max_vel", 0.25);
            sc_dd_ = this->declare_parameter<double>("max_acc", 0.5);
            current_pose_sub_ = this->create_subscription<geometry_msgs::msg::Pose>("/current_pose", 10, std::bind(&PickAndPlace::getCurrentPoseCallback, this, _1));
            desired_pose_pub_ = this->create_publisher<geometry_msgs::msg::Pose>("/desired_pose", 1);
            gripper_cmd_pub_  = this->create_publisher<std_msgs::msg::Bool>("/gripper_cmd", 1);

            red_cube_pose_sub_    = this->create_subscription<geometry_msgs::msg::Pose>("/vision/red_cube",    10, std::bind(&PickAndPlace::red_pose_callback,    this, _1));
            yellow_cube_pose_sub_ = this->create_subscription<geometry_msgs::msg::Pose>("/vision/yellow_cube", 10, std::bind(&PickAndPlace::yellow_pose_callback, this, _1));
            green_cube_pose_sub_  = this->create_subscription<geometry_msgs::msg::Pose>("/vision/green_cube",  10, std::bind(&PickAndPlace::green_pose_callback,  this, _1));
            blue_cube_pose_sub_   = this->create_subscription<geometry_msgs::msg::Pose>("/vision/blue_cube",   10, std::bind(&PickAndPlace::blue_pose_callback,   this, _1));
            target_pose_sub_      = this->create_subscription<geometry_msgs::msg::Pose>("/stack_target_pose",  10, std::bind(&PickAndPlace::target_pose_callback, this, _1));

            // Same QoS of the publisher (transient_local): the message is received even if this node starts after the end of the scan
            scan_done_sub_        = this->create_subscription<std_msgs::msg::Bool>("/scanning_done", rclcpp::QoS(1).transient_local(), std::bind(&PickAndPlace::scan_done_callback, this, _1));
        }

    private:

        /*----------------------------------------------------------------------/
        / Return the distance on the table (x,y) between a cube and the target. /
        /----------------------------------------------------------------------*/
        double distFromTarget(const geometry_msgs::msg::Pose &cube){
            return std::hypot(cube.position.x - target_pose_.position.x, cube.position.y - target_pose_.position.y);
        }

        /*------------------------------------------------------------------------------------------------/
        / Return true if the cube is already on the target with the right orientation (less than 5 mm and /
        / about 3 degrees of difference).                                                                 /
        /------------------------------------------------------------------------------------------------*/
        bool isAlreadyPlaced(const geometry_msgs::msg::Pose &cube){
            double yaw_cube   = 2*std::atan2(cube.orientation.z, cube.orientation.w);
            double yaw_target = 2*std::atan2(target_pose_.orientation.z, target_pose_.orientation.w);
            double diff = yaw_cube - yaw_target;
            diff = diff - (M_PI/2)*std::round(diff/(M_PI/2));   // a cube rotated by 90 deg is the same
            return distFromTarget(cube) < 0.005 && std::abs(diff) < 0.05;
        }

        /*----------------------------------------------------------------------------------------------------/
        / Return the orientation of the tip needed to pick (or place) a cube with orientation q.              /
        / The yaw is reduced between -45 and 45 degrees: the cube is symmetric, so the grasp is the same, but /
        / the last joint of the robot does not go over its limit.                                             /
        /----------------------------------------------------------------------------------------------------*/
        tf2::Quaternion getTipOrientation(const geometry_msgs::msg::Quaternion &q)
        {
            double yaw = 2*std::atan2(q.z, q.w);                  // angle of the cube around z
            yaw = yaw - (M_PI/2)*std::round(yaw/(M_PI/2));        // remove the multiples of 90 deg
            tf2::Quaternion cube_ori;
            cube_ori.setRPY(0, 0, yaw);
            tf2::Quaternion tip_ori = cube_ori * attachPnt_to_tip_ori;
            tip_ori.normalize();
            return tip_ori;
        }

        /*-----------------------------------------------------------------------------------------------------/
        / Called every time Coppelia publishes /current_pose (= every simulation step).                        /
        / Before the end of the scan it does nothing. The first message after the scan gives the starting pose /
        / and the trajectory is built, the next ones are used as the clock to publish the samples.             /
        /-----------------------------------------------------------------------------------------------------*/
        void getCurrentPoseCallback(const geometry_msgs::msg::Pose::SharedPtr msg){
            if (!is_scan_done_){ return; }

            if (!is_trajectory_built_){
                current_pose_ = *msg;
                buildTrajectory();
                is_trajectory_built_ = true;
            }
            else{
                publishTrajSample();
            }        
        }

        /*----------------------------------------------------------------------------------------------------/
        / Callbacks of the cubes and of the target: save the received pose.                                   /
        / The poses are saved only during the scan. After it, the camera sees the cubes again while the robot /
        / picks them, and publishes new poses (also of the cube in the gripper): they must be ignored.        /
        /----------------------------------------------------------------------------------------------------*/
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

        /*----------------------------------------------------------------------------------------------------/
        / Called when the scanner has finished: from now on the saved poses do not change. Print all of them. /
        /----------------------------------------------------------------------------------------------------*/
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

        /*----------------------------------------------------------------------/
        / Print a saved pose, or a warning if it was not found during the scan. /
        /----------------------------------------------------------------------*/
        void print_pose(const char *name, bool is_saved, const geometry_msgs::msg::Pose &pose){
            if (!is_saved){
                RCLCPP_WARN(this->get_logger(), "%s: NOT FOUND", name);
                return;
            }
            RCLCPP_INFO(this->get_logger(), "%s: position = [%.3f %.3f %.3f], orientation = [%.3f %.3f %.3f %.3f]", name,
                        pose.position.x, pose.position.y, pose.position.z,
                        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
        }

        /*-----------------------------------------------------------------------------------------------------/
        / Build a rectilinear path from pi to pf, with a trapezoidal time law for the arc length s (triangular /
        / if the segment is too short to reach the maximum velocity).                                          /
        / The orientation goes from q_i to q_f with the slerp, driven by s: position and orientation are       /
        / synchronized.                                                                                        /
        / Return all the samples of the segment. The result is empty if the two points are the same.           /
        /-----------------------------------------------------------------------------------------------------*/
        std::vector<Sample> buildRectilinearSegment(const std::array<double,3> &pi, const std::array<double,3> &pf, const tf2::Quaternion &q_i, const tf2::Quaternion &q_f, bool gripper_closed){

            double sc_d  = sc_d_;            
                
            // Length of the segment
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
            std::vector<Sample> total_segment_poses;
            total_segment_poses.reserve(N);
            
            for(std::size_t k=0; k<N; k++){
                double t = k*tf/(N-1);
                double s = 0;
                if (t <= tc){s = sc_d/(2*tc) * (t*t);}
                else if (t > tf-tc){s = segment_len - (sc_d / (2*tc) ) * ((tf-t)*(tf-t));}
                else{s = sc_d * (t- (tc/2) );}

                Sample sample;
                sample.pose.position.x = pi[0] + s*tangent_vector[0];
                sample.pose.position.y = pi[1] + s*tangent_vector[1];
                sample.pose.position.z = pi[2] + s*tangent_vector[2];

                tf2::Quaternion q = q_i.slerp(q_f, s/segment_len);

                sample.pose.orientation.x = q.x();
                sample.pose.orientation.y = q.y();
                sample.pose.orientation.z = q.z();
                sample.pose.orientation.w = q.w();

                sample.gripper_status = gripper_closed;

                total_segment_poses.push_back(sample);
            }
            return total_segment_poses;  
            
        }

        /*-------------------------------------------------------------------------------------------------/
        / Keep the robot still for 1 s (20 samples of 50 ms) in the last pose, while the gripper closes or /
        / opens.                                                                                           /
        /-------------------------------------------------------------------------------------------------*/
        void addWait(bool gripper_closed){
            Sample last_Sample = trajectory_.back();
            last_Sample.gripper_status = gripper_closed;
            for (int i=0; i<20; i++){
                trajectory_.push_back(last_Sample);
            }
        }

        /*-------------------------------------------------------------------------------------------------/
        / Add to trajectory_ all the motion for one cube, where i is its position in the stack (0 = base): /
        / above the cube, down, close the gripper, up, above the target, down, open the gripper, up.       /
        /-------------------------------------------------------------------------------------------------*/
        void addPickAndPlace(const geometry_msgs::msg::Pose &cube_pose, int i)
        {   
            // Travel height: 10 cm above the point where this cube will be placed
            const double z_travel = target_pose_.position.z + 0.05*i + 0.10;
            std::array<double, 3> p_start;
            tf2::Quaternion q_start;
            std::array<double, 3> p_above_cube = {cube_pose.position.x, cube_pose.position.y, z_travel};
            std::array<double, 3> p_cube = {cube_pose.position.x, cube_pose.position.y, cube_pose.position.z};
            std::array<double, 3> p_above_stack = {target_pose_.position.x, target_pose_.position.y, z_travel};
            std::array<double, 3> p_stack = {target_pose_.position.x, target_pose_.position.y, target_pose_.position.z + 0.05*i};

            tf2::Quaternion q_cube = getTipOrientation(cube_pose.orientation);
            tf2::Quaternion q_stack = getTipOrientation(target_pose_.orientation);

            // The first cube starts from the current pose, the others from the last sample of the trajectory
            if (trajectory_.empty()){
                p_start = {current_pose_.position.x, current_pose_.position.y, current_pose_.position.z};
                q_start = getTipOrientation(current_pose_.orientation);
            }
            else{
                const geometry_msgs::msg::Pose last = trajectory_.back().pose;
                p_start = {last.position.x, last.position.y, last.position.z};
                q_start = tf2::Quaternion(last.orientation.x, last.orientation.y, last.orientation.z, last.orientation.w);
            }

            // 1) Go above the cube, rotating the gripper
            std::vector<Sample> segment1 = buildRectilinearSegment(p_start, p_above_cube, q_start, q_cube, false);
            trajectory_.insert(trajectory_.end(), segment1.begin(), segment1.end());
            
            // 2) Go down on the cube
            std::vector<Sample> segment2 = buildRectilinearSegment(p_above_cube, p_cube, q_cube, q_cube, false);
            trajectory_.insert(trajectory_.end(), segment2.begin(), segment2.end());

            addWait(true);

            // 3) Go up with the cube
            std::vector<Sample> segment3 = buildRectilinearSegment(p_cube, p_above_cube, q_cube, q_cube, true);
            trajectory_.insert(trajectory_.end(), segment3.begin(), segment3.end());

            // 4) Go above the target, rotating the gripper. If the cube is already near the target, this segment is
            // too short to rotate: rotate while going down
            tf2::Quaternion q_descent = q_stack;
            if (distFromTarget(cube_pose) < 0.05){ q_descent = q_cube; }

            std::vector<Sample> segment4 = buildRectilinearSegment(p_above_cube, p_above_stack, q_cube, q_descent, true);
            trajectory_.insert(trajectory_.end(), segment4.begin(), segment4.end());

            // 5) Go down on the stack
            std::vector<Sample> segment5 = buildRectilinearSegment(p_above_stack, p_stack, q_descent, q_stack, true);
            trajectory_.insert(trajectory_.end(), segment5.begin(), segment5.end());
            addWait(false);

            // 6) Go up
            std::vector<Sample> segment6 = buildRectilinearSegment(p_stack, p_above_stack, q_stack, q_stack, false);
            trajectory_.insert(trajectory_.end(), segment6.begin(), segment6.end());
        }

        /*------------------------------------------------------------------------------------------------/
        / Sort the found cubes by their distance from the target and build the whole trajectory, one cube /
        / after the other.                                                                                /
        / Without the pose of the target nothing is built.                                                /
        /------------------------------------------------------------------------------------------------*/
        void buildTrajectory(){

            if (!is_target_saved_){
                RCLCPP_ERROR(this->get_logger(), "Error, target's position not saved, aborting....");
                return;
            }
            std::vector<geometry_msgs::msg::Pose> cubes;
            if (is_yellow_saved_){ cubes.push_back(yellow_cube_pose_); }
            if (is_green_saved_){  cubes.push_back(green_cube_pose_); }
            if (is_red_saved_){    cubes.push_back(red_cube_pose_); }
            if (is_blue_saved_){   cubes.push_back(blue_cube_pose_); }

            // The nearest cube to the target goes first: if it is on the target, it must be moved before the others
            std::sort(cubes.begin(), cubes.end(),
                [this](const geometry_msgs::msg::Pose &a, const geometry_msgs::msg::Pose &b){
                    return distFromTarget(a) < distFromTarget(b);
                });

            int i = 0;
            for (const auto &cube : cubes){
                if (i == 0 && isAlreadyPlaced(cube)){
                    RCLCPP_INFO(this->get_logger(), "A cube is already on the target");
                }
                else{
                    addPickAndPlace(cube, i);
                }
                i++;
            }
            RCLCPP_INFO(this->get_logger(), "Trajectory built: %zu samples, %.1f s", trajectory_.size(), trajectory_.size()/Fs_);
        }

        /*------------------------------------------------------------------------------------------------/
        / Called by getCurrentPoseCallback at every simulation step: publish one sample (pose and gripper /
        / command) and move to the next one.                                                              /
        /------------------------------------------------------------------------------------------------*/
        void publishTrajSample(){

            if (trajectory_.empty()){
                return;
            }

            if (idx_ < trajectory_.size()){
                desired_pose_pub_->publish(trajectory_[idx_].pose);

                std_msgs::msg::Bool gripper_msg;
                gripper_msg.data = trajectory_[idx_].gripper_status;
                gripper_cmd_pub_->publish(gripper_msg);

                idx_++;
            }
            // Trajectory finished: print the message only once
            else if (!isDone_){
                RCLCPP_INFO(this->get_logger(), "All trajectories have been completed!");
                isDone_ = true;
            }
        }
       
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr current_pose_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr red_cube_pose_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr green_cube_pose_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr yellow_cube_pose_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr blue_cube_pose_sub_;

        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr target_pose_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr scan_done_sub_;

        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr desired_pose_pub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gripper_cmd_pub_;

        // Saved poses
        geometry_msgs::msg::Pose current_pose_;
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
        bool is_trajectory_built_ = false;
        bool is_scan_done_    = false;
        bool isDone_ = false;

        double sc_d_  = 0.25;
        double sc_dd_ = 0.5;
        double Fs_ = 20; // Simulation step = 50 ms --> one sample per simulation step

        tf2::Quaternion attachPnt_to_tip_ori {-0.707, 0.707, 0, 0}; // Constant rotation from the attach point frame to the tip frame

        std::vector<Sample> trajectory_;
        std::size_t idx_ = 0;

};

/*-------------------------------------------------------------------------------/
/ Start the node and keep it running: all the work is done inside the callbacks. /
/-------------------------------------------------------------------------------*/
int main(int argc, char *argv[]){
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<PickAndPlace>());
    rclcpp::shutdown();
    return 0;
}
