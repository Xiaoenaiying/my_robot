#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include "bbot_robot_arm/moveit_pose.hpp"
#include "robot_msgs/msg/arm_pose.hpp"
#include <functional>
#include <std_msgs/msg/float64.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include "robot_msgs/action/grasp.hpp"
#include <thread>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.h>
#include <cmath>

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

    //动作服务器去执行移动识别抓取的任务
    serve_=rclcpp_action::create_server<Process>(Node_,"/grasp_object",
                std::bind(&moveit_pose::moveit_pose::handle_goal,this,std::placeholders::_1,std::placeholders::_2),
            std::bind(&moveit_pose::moveit_pose::handle_cancel,this,std::placeholders::_1),
            std::bind(&moveit_pose::moveit_pose::handle_accepted,this,std::placeholders::_1));

    //动作服务器反馈拉起的线程函数，需要有订阅者订阅消息
    pose_sub=Node_->create_subscription<geometry_msgs::msg::PoseStamped>("/grasp/object_pose",10,[this](const geometry_msgs::msg::PoseStamped &msg){
        std::lock_guard<std::mutex> guard_lock(pose_lock);
        pose.push_back(msg);
        if(pose.size()>10){
            pose.pop_front();
        }
        pose_variable.notify_one();
    });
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
bool moveit_pose::moveit_pose::moveit_to_jointgoal(const std::vector<double> &joints){
    arm_->setStartStateToCurrentState();
    arm_->setJointValueTarget(joints);
    plan_to_finish(arm_);
    return true;
}

/*
 *brief:关节位姿设置

 */
bool moveit_pose::moveit_pose::moveit_to_posegoal(double x,double y,double z,double roll,double pitch,double yaw,double cartesian_path){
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
        return true;
    }
    else{
        std::vector<geometry_msgs::msg::Pose> waypoints;
        waypoints.push_back(target_pose.pose);

        moveit_msgs::msg::RobotTrajectory trajectory;//接收执行结果的容器

        double result=arm_->computeCartesianPath(waypoints,0.01,0.0,trajectory);//执行并返回百分比，介于0~1.0

        if(result>0.95){
            arm_->execute(trajectory);
            return true;
        }
        else{
            RCLCPP_DEBUG(Node_->get_logger(),"笛卡尔路径没有完全解析");
            return false;
        }
    }
}

void moveit_pose::moveit_pose::subposegoal(const robot_msgs::msg::ARMPose &ARMPose){
    moveit_pose::moveit_pose::moveit_to_posegoal(ARMPose.x,ARMPose.y,ARMPose.z,ARMPose.roll,ARMPose.pitch,ARMPose.yaw,ARMPose.cartesian_path);
}

//客户端发送的请求接收
rclcpp_action::GoalResponse moveit_pose::moveit_pose::handle_goal(const rclcpp_action::GoalUUID & uuid,std::shared_ptr<const Process::Goal> goal){
    (void)uuid;
    (void)goal;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

//任务取消
rclcpp_action::CancelResponse moveit_pose::moveit_pose::handle_cancel(std::shared_ptr<rclcpp_action::ServerGoalHandle<Process>> goal_handle){
    (void)goal_handle;
    RCLCPP_INFO(Node_->get_logger(),"Task canceled");
    return rclcpp_action::CancelResponse::ACCEPT;
}

//反馈执行接收信息，并和自己拉起的任务线程通信
void moveit_pose::moveit_pose::handle_accepted(std::shared_ptr<rclcpp_action::ServerGoalHandle<Process>> goal_handle){
    std::thread(std::bind(&moveit_pose::moveit_pose::excute,this,goal_handle)).detach();
}

//任务处理回调
void moveit_pose::moveit_pose::excute(std::shared_ptr<rclcpp_action::ServerGoalHandle<Process>> goal_handle){
    //到达观察位姿
    //目标位姿的各个舵机关节角
    std::vector<double> observation_joints={0.09, 1.53, 0.47, -0.52, 0.506};
    auto feedback=std::make_shared<Process::Feedback>();
    auto result=std::make_shared<Process::Result>();
    feedback->stage="Observe_the_pose";
    goal_handle->publish_feedback(feedback);
    //到达目标关节角
    if(!moveit_pose::moveit_to_jointgoal(observation_joints)){
        result->success=false;
        result->message="Can't reach target joint angle";
        goal_handle->abort(result);
        return;
    }
    //观察的物块位姿，即末端执行器要到达的位姿
    geometry_msgs::msg::PoseStamped pose_result;
    if(!moveit_pose::wait_for_cv(pose_result,Node_->now())){
        result->success=false;
        result->message="Unable to process images in time";
        goal_handle->abort(result);
        return ;
    }

    //根据观察到的位姿下降，启用笛卡尔路径
    feedback->stage="approach object";
    feedback->object_pose=pose_result;
    goal_handle->publish_feedback(feedback);

    auto p=pose_result.pose.position;
    if(!moveit_pose::moveit_to_posegoal(p.x,p.y,p.z+0.10,0.0,0.0,0.0,true)){
        result->success=false;
        result->message="Not reach the target point";
        goal_handle->abort(result);
        return ;
    }

    //观察的物块位姿,获取对齐物块所需的信息
    geometry_msgs::msg::PoseStamped target_result;
    if(!moveit_pose::wait_for_cv(target_result,Node_->now())){
        result->success=false;
        result->message="Unable to process images in time for the second time";
        goal_handle->abort(result);
        return ;
    }

    //正式下降前把夹爪打开
    double open_gripper=0.9;
    if(!moveit_pose::grippergoal(open_gripper)){
        result->success=false;
        result->message="Gripper open failure";
        goal_handle->abort(result);
        return ;
    }

    //让夹爪对齐物块
    //保留机械臂状态
    auto arm_gripper=arm_->getCurrentState();
    //获取连杆状态
    auto left=arm_gripper->getGlobalLinkTransform("finger_tip_L").translation();
    auto right=arm_gripper->getGlobalLinkTransform("finger_tip_R").translation();

    //计算夹爪yaw角
    double gripper_yaw=std::atan2(right.y()-left.y(),right.x()-left.x());

    //计算物块位姿
    auto q=target_result.pose.position;
    auto q_=target_result.pose.orientation;
    double object_yaw=tf2::getYaw(q_);

    //计算物块yaw角与夹爪yaw角差值,求最短旋转角
    double dleta=std::remainder(object_yaw-gripper_yaw,M_PI/2.0);

    //获取机械臂关节状态
    auto arm_joints=arm_->getCurrentJointValues();
    //调整base_link_4连杆状态
    arm_joints[4]-=dleta;

        //等待稳定
    if(!moveit_pose::wait_for_joints_stable()){
        result->success=false;
        result->message="Unstable";
        goal_handle->abort(result);
        return;
    }

    //调整机械臂base_link_4关节状态
    if(!moveit_pose::moveit_to_jointgoal(arm_joints)){
        result->success=false;
        result->message="Can't change gripper angle";
        goal_handle->abort(result);
        return;
    }

    //等待稳定
    if(!moveit_pose::wait_for_joints_stable()){
        result->success=false;
        result->message="Unstable";
        goal_handle->abort(result);
        return;
    }

    //根据观察到的位姿下降，启用笛卡尔路径
    feedback->stage="Allign object";
    feedback->object_pose=target_result;
    goal_handle->publish_feedback(feedback);

    //使用对齐后的机械臂关节姿态，防止解算失败
    auto target_pose=arm_->getCurrentPose();
    tf2::Quaternion quat(target_pose.pose.orientation.x,target_pose.pose.orientation.y,
        target_pose.pose.orientation.z,target_pose.pose.orientation.w);
        double object_roll_,object_pitch_,object_yaw_;
    tf2::Matrix3x3(quat).getRPY(object_roll_,object_pitch_,object_yaw_);
    if(!moveit_pose::moveit_to_posegoal(q.x,q.y,q.z-0.012,object_roll_,object_pitch_,object_yaw_,true)){
        result->success=false;
        result->message="Not reach the target point";
        goal_handle->abort(result);
        return ;
    }

    //正式抬升前把夹爪闭合
    double close_gripper=0.1;
    if(!moveit_pose::grippergoal(close_gripper)){
        result->success=false;
        result->message="Gripper close failure";
        goal_handle->abort(result);
        return ;
    }

    //抬升
    if(!moveit_pose::moveit_to_posegoal(q.x,q.y,q.z+0.06,object_roll_,object_pitch_,object_yaw_,true)){
        result->success=false;
        result->message="Not reach the lift point";
        goal_handle->abort(result);
        return ;
    }
    
    //放下
    if(!moveit_pose::moveit_to_posegoal(q.x,q.y,q.z-0.007,object_roll_,object_pitch_,object_yaw_,true)){
        result->success=false;
        result->message="Not reach the let go point";
        goal_handle->abort(result);
        return ;
    }

    //把夹爪张开
    if(!moveit_pose::grippergoal(open_gripper)){
        result->success=false;
        result->message="Gripper open failure";
        goal_handle->abort(result);
        return ;
    }
}

//等待图像稳定后采集
bool moveit_pose::moveit_pose::wait_for_cv(geometry_msgs::msg::PoseStamped &result,const rclcpp::Time &start){
    std::unique_lock<std::mutex> guard_lock(pose_lock);
    bool ok=pose_variable.wait_for(guard_lock,std::chrono::seconds(3),[&](){
        return !pose.empty()&&rclcpp::Time(pose.back().header.stamp)>start;
    });
    if(!ok){
        return false;
    }
    result=pose.back();
    return true;
}

//等待关节稳定后执行
bool moveit_pose::moveit_pose::wait_for_joints_stable(){
    std::deque<std::vector<double>> sample;
    auto start=std::chrono::steady_clock::now();
    while(rclcpp::ok()){
        sample.push_back(arm_->getCurrentJointValues());
        if(sample.size()>10){
            sample.pop_front();
        }
        if(sample.size()==10){
            bool starge=true;
            //遍历5个关节
            for(size_t i=0;i<sample.front().size();++i){
                auto min_angle=sample.front()[i];
                auto max_angle=min_angle;
                //在10帧数据流中去寻找同一个关节在前后有没有改变关节角
                for(auto &joints: sample){
                    min_angle=std::min(min_angle,joints[i]);
                    max_angle=std::max(max_angle,joints[i]);
                }

                if(max_angle-min_angle>0.01){
                    starge= false;
                    break;
                }
            }
            if(starge){
                return true;
            }
        }
        if(std::chrono::steady_clock::now()-start>std::chrono::seconds(3)){
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
}


bool moveit_pose::moveit_pose::grippergoal(double angle){
    gripper_->setStartStateToCurrentState();
    gripper_->setJointValueTarget("tool_motor_joint",angle);
    plan_to_finish(gripper_);
    return true;
}

int main(int argc,const char** argv){
    rclcpp::init(argc,argv);
    auto node=std::make_shared<rclcpp::Node>("moveit_arm");
    auto moveit_pose=moveit_pose::moveit_pose(node);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}