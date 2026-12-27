#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include <robot_cube_recongnition/cube_localizer.hpp>
#include <chrono>
#include <Eigen/Dense>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <string>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

double cube_localizer::percenttile(std::vector<double>& points,int percent){
    //先排序
    std::sort(points.begin(),points.end());
    //求出所在的大致区间
    double idx=(percent/100.0)*(points.size()-1);
    size_t Ulimit=static_cast<size_t>(std::ceil(idx));
    size_t Llimit=static_cast<size_t>(std::floor(idx));
    //偏差
    double frac=idx-(double)Llimit;
    //返回点的距离
    return points[Llimit]*(1.0-frac)+points[Ulimit]*frac;
}

cube_localizer::cube_localizer::cube_localizer():Node("cube_localizer"),Buffer(this->get_clock()),listren_(Buffer){
    //获取正方体物块尺寸
    declare_parameter<double>("cube_length",0.05);
    cube_length=get_parameter("cube_length").as_double();
    //设置QOS参数
    auto qos=rclcpp::SensorDataQoS().keep_last(5);
    auto dq=qos.get_rmw_qos_profile();

    //做多路时间同步
    colcor_sub.subscribe(this,"/camera/color/image_raw",dq);
    depth_sub.subscribe(this,"/camera/depth/image_raw",dq);
    info_sub.subscribe(this,"/camera/color/camera_info",dq);

    //发布物块姿态供moveit计算位姿
    center_image=create_publisher<geometry_msgs::msg::PoseStamped>("/grasp/object_pose",10);

    //发布物块识别框图像(QOS尽力而为)
    debug_image=create_publisher<sensor_msgs::msg::Image>("/camera/opencv_debug",rclcpp::SensorDataQoS());

    // //同步器策略
    // SyncPolicy policy(10);
    // //在0.035秒以内进行匹配
    // policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.035));
    //接收图像
    sync_=std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10),colcor_sub,depth_sub,info_sub);
    //限制匹配时间差
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.05));
    //进缓存等待同步回调
    sync_->registerCallback(std::bind(&cube_localizer::callback,this,std::placeholders::_1,std::placeholders::_2,std::placeholders::_3));

    //创建定时器用于清空原队列覆盖队列
    timer_=this->create_wall_timer(std::chrono::milliseconds(100),std::bind(&cube_localizer::processback,this));

}

/*
 *brief:入队，避免图像时间戳对不上，队列深度设为10
 */
void cube_localizer::cube_localizer::callback(sensor_msgs::msg::Image::ConstSharedPtr camera,
                        sensor_msgs::msg::Image::ConstSharedPtr depth,
                        sensor_msgs::msg::CameraInfo::ConstSharedPtr info){
    RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(),1000,
        "SYNC delay=%.3fs",
        (this->now()-rclcpp::Time(camera->header.stamp)).seconds());
    this->pending.emplace_back(camera,depth,info);
    if(this->pending.size()>3){
        this->pending.pop_front();
    }
}

void cube_localizer::cube_localizer::processback(){
    if(this->pending.empty()){
        return ;
    }
    
    auto camera=std::get<0>(this->pending.front());
    RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(),1000,
        "PROCESS delay=%.3fs,queue=%zu",
        (this->now()-rclcpp::Time(camera->header.stamp)).seconds(),
        this->pending.size());
    auto grasp_window_time=tf2_ros::fromMsg(camera->header.stamp);

    //检查TF是否就绪
    if(!this->Buffer.canTransform("arm_base_link",camera->header.frame_id,grasp_window_time)){
        return ;
    }

    auto redy=this->pending.front();
    this->pending.pop_front();

    this->localize(std::get<0>(redy),std::get<1>(redy),std::get<2>(redy));
}

void cube_localizer::cube_localizer::localize(sensor_msgs::msg::Image::ConstSharedPtr &camera,
            sensor_msgs::msg::Image::ConstSharedPtr &depth,
            sensor_msgs::msg::CameraInfo::ConstSharedPtr &info){
    cv::Mat frame=cv_bridge::toCvCopy(camera,"bgr8")->image;
    cv::Mat depth_frame;
    //统一深度相机尺寸为m
    if(depth->encoding=="16UC1"){
        //把图像复制进行变换
        cv_bridge::toCvCopy(depth,"16UC1")->image.convertTo(depth_frame,CV_32FC1,0.001);
    }
    else if(depth->encoding=="32FC1"){
        depth_frame=cv_bridge::toCvCopy(depth,"32FC1")->image;
    }
    else{
        return ;
    }
    cv::Mat hsv;
    //色域转换（BGR->HSV）
    cv::cvtColor(frame,hsv,cv::COLOR_BGR2HSV);
    //掩膜保留对应色域的图形
    cv::Mat mask;
    // cv::inRange(hsv,cv::Scalar(12, 80, 50), cv::Scalar(42, 255, 255),mask);//纯色黄色
    cv::inRange(hsv,cv::Scalar(115, 70, 50), cv::Scalar(145, 255, 255),mask);//纯色紫色

    //寻找拐点
    std::vector<std::vector<cv::Point>> counts;
    cv::findContours(mask,counts,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
    
    if(counts.empty()){
        return ;
    }

    //保留最大面积轮廓
    auto contour=*std::max_element(counts.begin(),counts.end(),
                [](const auto &a,const auto &b){ return cv::contourArea(a)<cv::contourArea(b);});

    //围成的面积40像素都没有说明大概率不存在
    if(cv::contourArea(contour)<40){
        return ;
    }

    //新建一张全黑画布
    cv::Mat region=cv::Mat::zeros(mask.size(),CV_8U);

    //把得到图形框放到画布上然后填充
    cv::drawContours(region,std::vector<std::vector<cv::Point>>{contour},-1,255,cv::FILLED);

    //腐蚀操作
    cv::erode(region,region,cv::Mat::ones(3,3,CV_8U));

    //获取相机内参fx,fy,cx,cy.焦距与图像中心点
    const double fx=info->k[0]; const double fy=info->k[4];
    const double cx=info->k[2];const double cy=info->k[5];
    if(fx<=0||fy<=0) return ;
    std::vector<cv::Point3d> points;//保存筛选后的深度点
    for(int y=0;y<region.rows;++y){
        for(int x=0;x<region.cols;++x){
            //寻找新画布上白色填充轮廓
            if(region.at<uchar>(y,x)==0){
                continue;
            }
            
            //筛选后的空间内的所有点到相机的垂直距离深度
            float d=depth_frame.at<float>(y,x);
            if((d!=0)&&(d>0.05f)&&(d<5.0f)){
                //通过内参矩阵的反投影公式
                /*
                    |fx 0  cx| |x| |u|
                    |0 fy cy|  |y|=|v|
                    |0 0  0|   |z| |1|
                    z=d即可得到
                */
                points.emplace_back(((x-cx)*d/fx),((y-cy)*d/fy),d);
            }
        }
    }

    //把位于相机坐标系的深度点转到机械臂坐标系下
    geometry_msgs::msg::TransformStamped tf;
    try{
        //查询相机坐标系到机械臂基坐标系坐标变换
        tf=this->Buffer.lookupTransform("arm_base_link",camera->header.frame_id,tf2_ros::fromMsg(camera->header.stamp));
    }
    catch(const tf2::TransformException&s){
        return ;
    }
    auto p=tf.transform.rotation;//旋转向量
    auto t=tf.transform.translation;//平移向量
    for(auto &q : points){
        Eigen::Vector3d  v(q.x,q.y,q.z);//基坐标系
        Eigen::Quaterniond quat(p.w,p.x,p.y,p.z);//旋转
        v=quat*v+Eigen::Vector3d(t.x,t.y,t.z);//经过变换矩阵的点
        q=cv::Point3d(v.x(),v.y(),v.z());//把变换后的矩阵坐标给原坐标系更新
    }

    //opencv画出识别情况
    cv::drawContours(frame,std::vector<std::vector<cv::Point>>{contour},-1,cv::Scalar(255,0,0),2);
    // std::string text="result.point.x:"+std::to_string(result.pose.position.x)
    //                     +"result.point.y:"+std::to_string(result.pose.position.y)+
    //                     "result.point.z:"+std::to_string(result.pose.position.z);
    // cv::putText(frame,text,cv::Point(10,25),cv::FONT_HERSHEY_SIMPLEX,0.55,cv::Scalar(0,255,0),1);
    auto debug_=cv_bridge::CvImage(camera->header,"bgr8",frame).toImageMsg();
    this->debug_image->publish(*debug_);

    //顶面
    std::vector<double> zs;
    for(auto &p:points){
        zs.push_back(p.z);
    }
    if(zs.empty()){
        return ;
    }
    double top_z=percenttile(zs,97);

    //顶面平面点的空间坐标
    std::vector<cv::Point3d> top;
    std::vector<cv::Point2f> top_plane;
    for(auto &p:points){
        //点
        if(std::abs(p.z-top_z)>=0.004){
            continue;
        }
        top.push_back(p);
    }
    if(top.size()<20){
        return ;
    }
    //确定顶面边界
    std::vector<double>xs,ys,z_top;
    for(auto &p:top){
        xs.push_back(p.x);
        ys.push_back(p.y);
        z_top.push_back(p.z);
    }

    //计算上下边界
    double lx=percenttile(xs,2); double Ux=percenttile(xs,98);
    double ly=percenttile(ys,2); double Uy=percenttile(ys,98);

    //上下边界所处的范围太小
    if(Ux-lx<(this->cube_length*0.45)||Uy-ly<(this->cube_length*0.45)){
        return ;
    }
    double center_x=(lx+Ux)/2.0;
    double center_y=(ly+Uy)/2.0;
    //把平面的三维空间转成二维平面
    for(const auto &p:top){
        top_plane.emplace_back(p.x,p.y);
    }

    //图像区域所对应的yaw
    cv::RotatedRect Rect;
    Rect=cv::minAreaRect(top_plane);

    //打包数据发送出去
    geometry_msgs::msg::PoseStamped result;
    result.header.frame_id="arm_base_link";
    result.header.stamp=camera->header.stamp;
    result.pose.position.x=center_x;
    result.pose.position.y=center_y;
    result.pose.position.z=percenttile(z_top,50)-(this->cube_length*0.5);
    tf2::Quaternion quat;
    quat.setRPY(0.0,0.0,Rect.angle*M_PI/180);
    result.pose.orientation.w=quat.w();
    result.pose.orientation.x=quat.x();
    result.pose.orientation.y=quat.y();
    result.pose.orientation.z=quat.z();
    this->center_image->publish(result);

}


int main(int argc,const char* argv[]){
    rclcpp::init(argc,argv);
    auto node=std::make_shared<cube_localizer::cube_localizer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
