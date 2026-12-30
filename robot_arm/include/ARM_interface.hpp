#ifndef origintank_base_interface_HPP 
#define origintank_base_interface_HPP 
#include "hardware_interface/system_interface.hpp"                  // ← 官方基类
#include "../include/my_robot_arm/ARM_hardware.hpp"
#include <vector>
#include <string>
#define M_PI 3.14

namespace ARM{
  class ARM_interface: public hardware_interface :: SystemInterface{
    public:
    //生命周期节点
      hardware_interface::CallbackReturn
        on_configure(const rclcpp_lifecycle::State & previous_state) override;
      hardware_interface::CallbackReturn
        on_activate(const rclcpp_lifecycle::State & previous_state) override;
      hardware_interface::CallbackReturn
        on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
    
    //硬件接口
      hardware_interface::CallbackReturn
        on_init(const hardware_interface::HardwareInfo & info) override;
      hardware_interface::return_type
        read(const rclcpp::Time & time,const rclcpp::Duration & period) override;
      hardware_interface::return_type
        write(const rclcpp::Time & time,const rclcpp::Duration & period) override;
      std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
      std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
    private:
        std::shared_ptr<ARM_hardware> arm_hardware;
        ARM_hardware_config usart_config;
        std::vector<double> pos_vel;
        std::vector<double> state_pos_vel;
        uint16_t pulse[6];
        ARM_hardware_rx_packet temp_data;
        bool Initalized;//用于判断是否进行运动控制
        std::chrono::steady_clock::time_point last_valid_time;
  };
}


#endif //origintank_base_interface_HPP 