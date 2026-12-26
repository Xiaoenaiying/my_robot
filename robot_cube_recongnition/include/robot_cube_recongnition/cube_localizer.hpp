#ifndef cube_localizer_HPP
#define cube_localizer_HPP

#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <deque>
#include <tuple>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
namespace cube_localizer{
    double percenttile(std::vector<double>& points,int percent);
    class cube_localizer:public rclcpp::Node{
        public:
            cube_localizer();
            void callback(sensor_msgs::msg::Image::ConstSharedPtr camera,
                        sensor_msgs::msg::Image::ConstSharedPtr depth,
                        sensor_msgs::msg::CameraInfo::ConstSharedPtr info);
            void processback();
            void localize(sensor_msgs::msg::Image::ConstSharedPtr &camera,
                                        sensor_msgs::msg::Image::ConstSharedPtr &depth,
                                        sensor_msgs::msg::CameraInfo::ConstSharedPtr &info);
            //接收图像的策略
            using SyncPolicy=message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image,
                                                                         sensor_msgs::msg::Image,
                                                                         sensor_msgs::msg::CameraInfo>;
            
            //接收图像相关的
            using Pending_=std::tuple<sensor_msgs::msg::Image::ConstSharedPtr,
                                        sensor_msgs::msg::Image::ConstSharedPtr,
                                        sensor_msgs::msg::CameraInfo::ConstSharedPtr>;
        private:
            tf2_ros::Buffer Buffer;
            tf2_ros::TransformListener listren_;
            rclcpp::TimerBase::SharedPtr timer_;
            message_filters::Subscriber<sensor_msgs::msg::Image> colcor_sub,depth_sub;
            message_filters::Subscriber<sensor_msgs::msg::CameraInfo> info_sub;
            rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr center_image;
            rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image;
            std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
            std::deque<Pending_> pending;
            double cube_length;
    };
}


#endif