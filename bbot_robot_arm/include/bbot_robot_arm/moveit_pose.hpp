#ifndef moveit_pose_hpp
#define moveit_pose_hpp
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include "robot_msgs/msg/arm_pose.hpp"
#include <std_msgs/msg/float64.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include "robot_msgs/action/grasp.hpp"
#include <mutex>
#include <condition_variable>
#include <deque>
#include <geometry_msgs/msg/pose_stamped.hpp>
namespace moveit_pose{
    class moveit_pose{
        public:
            moveit_pose(std::shared_ptr<rclcpp::Node> Node);
            void moveit_to_Namegoal(const std::string &name);
            bool moveit_to_jointgoal(const std::vector<double> &joints);
            bool moveit_to_posegoal(double x,double y,double z,double roll,double pitch,double yaw,double cartesian_path=false);
            void subposegoal(const robot_msgs::msg::ARMPose &ARMPose);
            bool grippergoal(double angle);

            using Process=robot_msgs::action::Grasp;
            rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID & uuid,std::shared_ptr<const Process::Goal> goal);
            void handle_accepted(std::shared_ptr<rclcpp_action::ServerGoalHandle<Process>> goal_handle);
            void excute(std::shared_ptr<rclcpp_action::ServerGoalHandle<Process>> goal_handle);
            rclcpp_action::CancelResponse handle_cancel(std::shared_ptr<rclcpp_action::ServerGoalHandle<Process>> goal_handle);

            bool wait_for_cv(geometry_msgs::msg::PoseStamped &result,const rclcpp::Time &start);
            bool wait_for_joints_stable();
        private:
            void plan_to_finish(std::shared_ptr<moveit::planning_interface::MoveGroupInterface> &interfaces);
            std::shared_ptr<rclcpp::Node> Node_;
            std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm_;
            std::shared_ptr<moveit::planning_interface::MoveGroupInterface> gripper_;
            rclcpp::Subscription<robot_msgs::msg::ARMPose>::SharedPtr arm_pose;
            rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gripper_pose;

            rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub;

            rclcpp_action::Server<robot_msgs::action::Grasp>::SharedPtr serve_;

            std::mutex pose_lock;
            std::condition_variable pose_variable;
            std::deque<geometry_msgs::msg::PoseStamped> pose;
        };
}

#endif