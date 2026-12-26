#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include "bbot_robot_arm/moveit_pose.hpp"
#include "robot_msgs/msg/arm_pose.hpp"
#include <functional>
#include <std_msgs/msg/float64.hpp>
/*
 *brief:与机械臂限幅相关（速度，加速度）
*/
moveit_pose::moveit_pose::moveit_pose(std::shared_ptr<rclcpp::Node> Node){
    Node_=Node;
    arm_=std::make_shared<moveit::planning_interface::MoveGroupInterface>(Node_,"arm");
    arm_->setMaxVelocityScalingFactor(1.0);
    arm_->setMaxAccelerationScalingFactor(1.0);
    gripper_=std::make_shared<moveit::planning_interface::MoveGroupInterface>(Node_,"griep");
    gripper_->setMaxVelocityScalingFactor(0.8);
    gripper_->setMaxAccelerationScalingFactor(0.8);
    arm_pose=Node_->create_subscription<robot_msgs::msg::ARMPose>("arm_pose",10,std::bind(&moveit_pose::moveit_pose::subposegoal,this,std::placeholders::_1));
    gripper_pose=Node->create_subscription<std_msgs::msg::Float64>("gripper",10,[this](std_msgs::msg::Float64 msg){ return grippergoal(msg.data);});
}

/*
 *brief:判断机械臂是否运动到目标位姿
 */
void moveit_pose::moveit_pose::plan_to_finish(std::shared_ptr<moveit::planning_interface::MoveGroupInterface> &interfaces){
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool reusult=(interfaces->plan(plan)==moveit::core::MoveItErrorCode::SUCCESS);
    if(reusult){
        interfaces->execute(plan);
    }
}

/*
 *brief:在srdf设置的机械臂位姿组
 *param:name是你自己在SRDF文件里设置的关节角
 */
void moveit_pose::moveit_pose::moveit_to_Namegoal(const std::string &name){
    arm_->setStartStateToCurrentState();
    arm_->setNamedTarget(name);
    plan_to_finish(arm_);
}

/*
 *brief:设置一连串的机械臂关节角度
 *param:joints关节角度
 */
void moveit_pose::moveit_pose::moveit_to_jointgoal(const std::vector<double> &joints){
    arm_->setStartStateToCurrentState();
    arm_->setJointValueTarget(joints);
    plan_to_finish(arm_);
}

/*
 *brief:关节位姿设置

 */
void moveit_pose::moveit_pose::moveit_to_posegoal(double x,double y,double z,double roll,double pitch,double yaw,double cartesian_path){
    //欧拉角转四元数
    tf2::Quaternion q;
    q.setRPY(roll,pitch,yaw);
    q=q.normalize();
    //设置位姿
    geometry_msgs::msg::PoseStamped target_pose;
    target_pose.header.frame_id="arm_base_link";
    target_pose.pose.position.x=x;
    target_pose.pose.position.y=y;
    target_pose.pose.position.z=z;
    target_pose.pose.orientation.x=q.getX();
    target_pose.pose.orientation.y=q.getY();
    target_pose.pose.orientation.z=q.getZ();
    target_pose.pose.orientation.w=q.getW();

    arm_->setStartStateToCurrentState();
    arm_->setPoseReferenceFrame("arm_base_link");
    //笛卡尔路径规划
    if(!cartesian_path){
        arm_->clearPoseTargets();
        arm_->setPositionTarget(x, y, z);
        plan_to_finish(arm_);
    }
    else{
        std::vector<geometry_msgs::msg::Pose> waypoints;
        waypoints.push_back(target_pose.pose);

        moveit_msgs::msg::RobotTrajectory trajectory;//接收执行结果的容器

        double result=arm_->computeCartesianPath(waypoints,0.01,0.0,trajectory);//执行并返回百分比，介于0~1.0

        if(result>0.95){
            arm_->execute(trajectory);
        }
        else{
            RCLCPP_DEBUG(Node_->get_logger(),"笛卡尔路径没有完全解析");
        }
    }
}

void moveit_pose::moveit_pose::subposegoal(const robot_msgs::msg::ARMPose &ARMPose){
    moveit_pose::moveit_pose::moveit_to_posegoal(ARMPose.x,ARMPose.y,ARMPose.z,ARMPose.roll,ARMPose.pitch,ARMPose.yaw,ARMPose.cartesian_path);
}

void moveit_pose::moveit_pose::grippergoal(double angle){
    gripper_->setStartStateToCurrentState();
    gripper_->setJointValueTarget("tool_motor_joint",angle);
    plan_to_finish(gripper_);
}

int main(int argc,const char** argv){
    rclcpp::init(argc,argv);
    auto node=std::make_shared<rclcpp::Node>("moveit_arm");
    auto moveit_pose=moveit_pose::moveit_pose(node);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}