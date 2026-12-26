#include "bbot_grasp_plugin/grasp_plugin.hpp"
void gazebo_plugin::grasp_plugin::Load(gazebo::physics::ModelPtr _model,sdf::ElementPtr _sdf){
    this->_model=_model;//加载模型
    this->_world=_model->GetWorld();//加载世界
    
    //判断模型是否加载
    if(!this->_model){
        gzerr<<"model not load";
        return ;
    }

    //加载各个连杆和末端执行器关节
    this->palm=this->_model->GetLink("arm_link_4");
    this->figgerL=this->_model->GetLink("finger_tip_L");
    this->figgerR=this->_model->GetLink("finger_tip_R");
    this->joint=this->_model->GetJoint("tool_motor_joint");
    
    //判断各个连杆和末端执行器关节是否加载成功
    if(!this->palm||!this->figgerL||!this->figgerR||!this->joint){
        gzerr<<"model joint load failed";
        return ;
    }

    //对接触对进行保留
    auto ContactManager=this->_world->Physics()->GetContactManager();
    if(ContactManager){
        ContactManager->SetNeverDropContacts(true);//物理引擎不要把接触对从管理器里丢掉
    }

    //定时器循环更新事件
    this->UpdataConn=gazebo::event::Events::ConnectWorldUpdateEnd(boost::bind(&grasp_plugin::Updataevent,this));

    //全部执行成功，打印成功调试信息
    gzdbg<<"model load success";
}


/// @brief:任务结束销毁
gazebo_plugin::grasp_plugin::~grasp_plugin(){
    if(this->attachedstate){
        this->detach();
    }
    this->UpdataConn.reset();//取消Updata注册
}

void gazebo_plugin::grasp_plugin::Updataevent(){
    //固定时间执行
    auto now=this->_world->SimTime();
    if((now-this->lastchecktime).Double()<0.02){
        return ;
    }
    this->lastchecktime=now;

    //读角度，判断，把
    double angle=this->joint->Position(0);

    //先判断前一次抓取是否成功
    if(!this->attachedstate){
        //判断角度，看能否建立绑定关节物块绑定
        if(angle>angle_max){
            this->hitcount=0;
            return ;
        }
        gazebo::physics::Collision *gripperL=nullptr;
        gazebo::physics::Collision *gripperR=nullptr;//左右夹爪
        //通过管理器，进行循环扫描得到关节与物块
        auto ContactManager=this->_world->Physics()->GetContactManager();
        for(unsigned int i=0;i<ContactManager->GetContactCount();++i){
            auto* temp=ContactManager->GetContact(i);//记录碰撞体之间的信息
            //判断临时对象及其内部碰撞体相关信息是否存在
            if(!temp||!temp->collision1||!temp->collision2){
                continue;
            }
            auto c1=temp->collision1;//碰撞体1
            auto c2=temp->collision2;//碰撞体2
            auto m1=c1->GetLink()->GetModel();//获取碰撞体1模型
            auto m2=c2->GetLink()->GetModel();//获取碰撞体2模型
            gazebo::physics::Collision *robot,*objectblock;//把物块和夹爪自身分开
            if(m1==this->_model&&m2==this->_model){
                continue;//碰撞体是否是自身
            }
            //判断物块与夹爪
            else if(m1==this->_model){
                robot=c1;
                objectblock=c2;
            }
            else if(m2==this->_model){
                robot=c2;
                objectblock=c1;
            }
            else{
                continue;
            }

            //物体侧过滤，主要是地板等等
            auto objmodel=objectblock->GetLink()->GetModel();
            if(objmodel==this->_model){
                continue;
            }
            else if(objmodel->IsStatic()){
                continue;//判断是否是静态的东西
            }
            std::string objName=objmodel->GetName();
            //判断要抓取物块是否是该名称
            if(objName.rfind("foam_50mm",0)!=0){
                continue;
            }

            //夹爪侧过滤，判断左右夹爪,哪一边碰到了，就记录到哪一边
            auto gripperName=robot->GetLink()->GetName();
            if(gripperName=="finger_tip_L"){
                gripperL=objectblock;
            }
            else if(gripperName=="finger_tip_R"){
                gripperR=objectblock;
            }
        }
        //左右夹爪的抓取物体都一致,需要多次计数来消除抖动
        if(gripperL&&gripperR&&gripperL->GetLink()==gripperR->GetLink()){
            this->hitcount++;//多次计数，达到指定计数来消抖
            if(this->hitcount>3){
                this->attached(gripperL);
                this->hitcount=0;
            }
        }
        else{
            this->hitcount=0;
        }
    }
    else{
        if(angle>=this->angle_max){
            this->detach();
        }
    }


}


//抓取碰撞体绑定
void gazebo_plugin::grasp_plugin::attached(gazebo::physics::Collision *block){
    if(!block){
        return ;
    }
    auto obj=block->GetLink();//获取物块连杆

    //获取物块在末端执行器坐标系下的位姿
    auto rel=this->palm->WorldPose().Inverse()*obj->WorldPose();

    //建立物理关节绑定
    this->fixedjoint=this->_world->Physics()->CreateJoint("revolute",this->_model);
    this->fixedjoint->Load(this->palm,obj,rel);//动态创建关节,在末端执行器与物块之间
    this->fixedjoint->Init();//初始化关节
    //锁死上下限
    this->fixedjoint->SetUpperLimit(0,0.0);
    this->fixedjoint->SetLowerLimit(0,0.0);

    //碰撞体清空
    this->figgerL->SetCollideMode("none");
    this->figgerR->SetCollideMode("none");

    //更新状态
    this->attachedstate=true;
    this->attachedlink=obj;
    this->attachedCollision=block;
    gzdbg<<obj->GetName()<<"model and block build joint";
}

void gazebo_plugin::grasp_plugin::detach(){
    if(this->fixedjoint){
        this->fixedjoint->Detach();//断开连接
        this->fixedjoint.reset();//置空关节指针
    }

    //恢复左右夹爪碰撞体
    this->figgerL->SetCollideMode("all");
    this->figgerR->SetCollideMode("all");

    //更新状态
    this->attachedstate=false;
    this->attachedlink.reset();
    this->attachedCollision=nullptr;
    this->hitcount=0;

    gzdbg<<"[detach] success";
}