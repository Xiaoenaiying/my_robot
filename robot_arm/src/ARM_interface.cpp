#include "ARM_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"  
#include <string>
#include <algorithm>
#include <cmath>
#define duty_MIN 128 
#define duty_MAX 875


hardware_interface::CallbackReturn
    ARM::ARM_interface::on_init(const hardware_interface::HardwareInfo & info){
        if(hardware_interface::SystemInterface::on_init(info)
            !=hardware_interface::CallbackReturn::SUCCESS){
                return hardware_interface::CallbackReturn::ERROR;
            }
            pos_vel.assign(6,0.0);
            state_pos_vel.assign(6,0.0);
            usart_config.device_id="/dev";
            usart_config.device_name=info_.hardware_parameters.at("device_name");
            usart_config.baud_rate=std::stod(info_.hardware_parameters.at("baud_rate"));
            return hardware_interface::CallbackReturn::SUCCESS;
    }

hardware_interface::CallbackReturn
    ARM::ARM_interface::on_configure(const rclcpp_lifecycle::State & previous_state){
        (void)previous_state;
        arm_hardware=std::make_shared<ARM_hardware>();
        if(!arm_hardware->ARM_open(usart_config)){
            return hardware_interface::CallbackReturn::ERROR;
        }
        Initalized=false;
        return hardware_interface::CallbackReturn::SUCCESS;
    }
 
hardware_interface::CallbackReturn
    ARM::ARM_interface::on_activate(const rclcpp_lifecycle::State & previous_state){
        (void)previous_state;
        last_valid_time=std::chrono::steady_clock::now();
        return hardware_interface::CallbackReturn::SUCCESS;
    }

hardware_interface::return_type
    ARM::ARM_interface::read(const rclcpp::Time & time,const rclcpp::Duration & period){
        uint16_t duty;
        //超时检查（实机启动测试时暂时关闭）
        // if(std::chrono::steady_clock::now()-last_valid_time>std::chrono::seconds(3)){
        //     return hardware_interface::return_type::ERROR;
        // }
        if(!arm_hardware->read_request()){
            return hardware_interface::return_type::ERROR;
        }
        if(arm_hardware->ARM_read(temp_data)&&temp_data.Parsed_data.size()==18){
            //丢弃偶发坏帧，只验证数据
            for(int i=0;i<6;++i){
                duty=static_cast<double>((temp_data.Parsed_data[i*3+1])|(temp_data.Parsed_data[i*3+2]<<8));
                //对待偶发故障进行跳过
                if(temp_data.Parsed_data[i*3]!=i+1||duty<duty_MIN||duty>duty_MAX){
                    return hardware_interface::return_type::OK;
                }
            }
            for(int i=0;i<6;++i){
                //判断id头对不对
                if(temp_data.Parsed_data[i*3]!=i+1){
                    return hardware_interface::return_type::ERROR;
                }
                duty=static_cast<double>((temp_data.Parsed_data[i*3+1])|(temp_data.Parsed_data[i*3+2]<<8));
                duty=std::clamp<double>(duty,duty_MIN,duty_MAX);
                double r_angle;
                switch(i){
                    case 5:r_angle=((double)(duty-515))/-4.267;break;
                    case 4:r_angle=((double)(duty-381))/3.623;break;
                    case 3:r_angle=((double)(duty-164))/4.462;break;
                    case 2:r_angle=((double)(duty-316))/3.800;break;
                    case 1:r_angle=((double)(duty-356))/4.933;break;
                    case 0:r_angle=((double)(duty-440))/-5.829;break;
                }
                //这样交给moveit的是弧度
                state_pos_vel[i]=(r_angle*M_PI)/180.0;
            }
            if(!Initalized){
                    pos_vel=state_pos_vel;
                    Initalized=true;
            }
            last_valid_time=std::chrono::steady_clock::now();
        }
        return hardware_interface::return_type::OK;
}

hardware_interface::return_type
    ARM::ARM_interface::write(const rclcpp::Time & time,const rclcpp::Duration & period){
        double angle[6];      
        double duty[6];
        double pulse_v=0.0;//此为电机脉冲
        if(!Initalized){
            return hardware_interface::return_type::OK;
        }
        //通过最小二乘法拟合数据得到线性直线模型
        for(int i=0;i<6;++i){
            angle[i]=(pos_vel[i]*180.0)/M_PI;
            switch(i){
                case 5:duty[i]=-4.267*angle[i]+ 515;break;
                case 4:duty[i]=3.623*angle[i]+ 381;break;
                case 3:duty[i]=4.462*angle[i]+ 164;break;
                case 2:duty[i]=3.800*angle[i]+ 316;break;
                case 1:duty[i]=4.933*angle[i]+ 356;break;
                case 0:duty[i]=-5.829*angle[i]+ 440;break;
            }
            //先判断范围是否正确，在通过lround取整数，再进行类型转换
            pulse_v=std::clamp<double>(duty[i],duty_MIN,duty_MAX);
            pulse[i]=static_cast<uint16_t>(std::lround(pulse_v));
        }
        if(!arm_hardware->ARM_write(pulse,150)){
            return hardware_interface::return_type::ERROR;
        }
        return hardware_interface::return_type::OK;
    }

hardware_interface::CallbackReturn
    ARM::ARM_interface::on_deactivate(const rclcpp_lifecycle::State & previous_state){
        if(!arm_hardware->ARM_stop()){
            return hardware_interface::CallbackReturn::ERROR;
        }
        return hardware_interface::CallbackReturn::SUCCESS;
    }
   
std::vector<hardware_interface::StateInterface> ARM::ARM_interface::export_state_interfaces(){
    std::vector<hardware_interface::StateInterface> interface;
    for(int i=0;i<6;++i){
        interface.emplace_back(
            info_.joints[i].name,
            hardware_interface::HW_IF_POSITION,
            &state_pos_vel[i]
        );
    }
    return interface;
}

std::vector<hardware_interface::CommandInterface> ARM::ARM_interface::export_command_interfaces(){
    std::vector<hardware_interface::CommandInterface> interface;
    for(int i=0;i<6;++i){
        interface.emplace_back(
            info_.joints[i].name,
            hardware_interface::HW_IF_POSITION,
            &pos_vel[i]
        );
    }
    return interface;
}

PLUGINLIB_EXPORT_CLASS(ARM::ARM_interface, hardware_interface::SystemInterface)