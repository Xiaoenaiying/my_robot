#ifndef moveit_pose_hpp
#define moveit_pose_hpp
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include "robot_msgs/msg/arm_pose.hpp"
#include <std_msgs/msg/float64.hpp>
namespace moveit_pose{
    class moveit_pose{
        public:
            moveit_pose(std::shared_ptr<rclcpp::Node> Node);
            void moveit_to_Namegoal(const std::string &name);
            void moveit_to_jointgoal(const std::vector<double> &joints);
            void moveit_to_posegoal(double x,double y,double z,double roll,double pitch,double yaw,double cartesian_path=false);
            void subposegoal(const robot_msgs::msg::ARMPose &ARMPose);
            void grippergoal(double angle);
        private:
            void plan_to_finish(std::shared_ptr<moveit::planning_interface::MoveGroupInterface> &interfaces);
            std::shared_ptr<rclcpp::Node> Node_;
            std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm_;
            std::shared_ptr<moveit::planning_interface::MoveGroupInterface> gripper_;
            rclcpp::Subscription<robot_msgs::msg::ARMPose>::SharedPtr arm_pose;
            rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gripper_pose;
        };
}

#endif