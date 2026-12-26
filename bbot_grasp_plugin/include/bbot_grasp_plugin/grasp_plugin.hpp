#ifndef grasp_plugin_HPP
#define grasp_plugin_HPP

// Gazebo 基础
#include <gazebo/gazebo.hh>

// 物理：Model / World / Link / Joint / Collision / PhysicsEngine
#include <gazebo/physics/physics.hh>

// 接触管理
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Contact.hh>

// 事件连接
#include <gazebo/common/Events.hh>
#include <gazebo/common/common.hh>
#include <gazebo/common/Time.hh>

// 位姿/数学（Gazebo 11 / ROS 2 Humble）
#include <ignition/math/Pose3.hh>

// 回调绑定
#include <boost/bind.hpp>   // 或 <functional> + std::bind

// 输出
#include <iostream>
#include <string>

namespace gazebo_plugin{
    class grasp_plugin:public gazebo::ModelPlugin{
        public:
            void Load(gazebo::physics::ModelPtr _model,sdf::ElementPtr _sdf)override;
            ~ grasp_plugin();
        private:
            void Updataevent();//一次循环结束执行的事件
            void attached(gazebo::physics::Collision *block);//抓取事件
            void detach();//断开连接关节，恢复碰撞
            gazebo::physics::ModelPtr _model;//模型model
            gazebo::physics::WorldPtr _world;//世界物理引擎
            gazebo::physics::LinkPtr palm,figgerL,figgerR;//临时关节父连杆，关节左连杆，关节右连杆
            gazebo::physics::JointPtr joint;//末端执行器关节
            gazebo::physics::JointPtr fixedjoint;//临时关节指针，用于把物块挂载到palm
            gazebo::physics::LinkPtr attachedlink;//物块的对象连杆指针
            gazebo::physics::Collision *attachedCollision=nullptr;//抓取时碰撞体指针
            gazebo::event::ConnectionPtr UpdataConn;//事件连接句柄，用于不断更新接收到的信息
            gazebo::common::Time lastchecktime;//上一时刻
            bool attachedstate=false;//抓取状态
            double angle_max=0.2;//抓取角度与绑定物块关节相关
            unsigned int hitcount=0;//抓取稳定次数
    };
}

//导出关节物块绑定插件
GZ_REGISTER_MODEL_PLUGIN(gazebo_plugin::grasp_plugin);




#endif