#include "../include/my_robot_chassis/origintank_base.h"
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <ctime>
#include <iostream>
#include <sys/poll.h>
#include <condition_variable>

namespace {auto logger=rclcpp::get_logger("origintank");}

/**
 * @brief 初始化底盘
 * @param cmd_port 串口号
 * @return 初始化成功返回true，失败返回false
 */
bool CCodbotBase::init(const std::string cmd_port)
{
  SetGorgePro(cmd_port.c_str());
  if (serialNum < 0) {
    return false;
  }
  flag.store(true);
  int th_read_status = pthread_create(&th_base_read, nullptr, MyReadThread, this);
  if (0 != th_read_status) {
    RCLCPP_ERROR(logger, "can't create base read thread: %d", th_read_status);
    flag.store(false);
    close(serialNum);
    serialNum=-1;
    return false;
  }

  int th_write_status = pthread_create(&th_base_write, nullptr, MyWriteThread, this);
  if (0 != th_write_status) {
    RCLCPP_ERROR(logger, "can't create base write thread: %d", th_write_status);
    flag.store(false);
    close(serialNum);
    serialNum=-1;
    return false;
  }
  return true;
}

/**
 * @brief 设置串口号
 * @param serial_num 串口号
 */
void CCodbotBase::SetGorgePro(const char * serial_num)
{
  serialNum = open(serial_num, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (-1 == serialNum) {
    RCLCPP_ERROR(logger, "Open %s serial port failed: %s", serial_num, strerror(errno));
    return;
  }

  struct termios my_options;
  if (0 != tcgetattr(serialNum, &my_options)) {
    RCLCPP_ERROR(logger, "Get serial port attribute failed: %s", strerror(errno));
    close(serialNum);
    serialNum = -1;
    return;
  }

  tcflush(serialNum, TCIFLUSH);
  cfsetispeed(&my_options, B115200);
  cfsetospeed(&my_options, B115200);

  my_options.c_cflag |= (CLOCAL | CREAD);
  my_options.c_cflag &= ~CSIZE;
  my_options.c_cflag |= CS8;
  my_options.c_cflag &= ~PARENB;
  my_options.c_cflag &= ~CSTOPB;
  my_options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
  my_options.c_oflag &= ~OPOST;
  my_options.c_iflag &= ~(IXON | IXOFF | IXANY);
  my_options.c_iflag &= ~(INLCR | ICRNL | IGNCR);
  my_options.c_cc[VTIME] = 0;
  my_options.c_cc[VMIN] = 0;

  if (0 != tcsetattr(serialNum, TCSANOW, &my_options)) {
    RCLCPP_ERROR(logger, "Set %s serial port failed: %s", serial_num, strerror(errno));
    close(serialNum);
    serialNum = -1;
    return;
  }

  RCLCPP_INFO(logger, "Serial port %s opened at 115200", serial_num);
}

// void CCodbotBase::DiffCallBack(double V,double W)
// {
//   float linear_speed = V;
//   float angular_speed = W;

//   double linear_sign = 0.0;
//   if (linear_speed > 0) {
//     linear_sign = 1.0;
//   } else if (linear_speed < 0) {
//     linear_sign = -1.0;
//   }
//   linear_speed = std::min(std::abs(linear_speed),cmd_vel_linear_max);
//   if (linear_sign != 0.0) {
//     linear_speed = std::max(std::abs(linear_speed),cmd_vel_linear_min);
//   }
//   linear_speed = linear_sign * linear_speed;

//   double angular_sign = 0.0;
//   if (angular_speed > 0) {
//     angular_sign = 1.0;
//   } else if (angular_speed < 0) {
//     angular_sign = -1.0;
//   }
//   angular_speed = std::min(std::abs(angular_speed),cmd_vel_anglar_max);
//   if (angular_sign != 0.0) {
//     angular_speed = std::max(std::abs(angular_speed),cmd_vel_anglar_min);
//   }
//   angular_speed = angular_sign * angular_speed;

//   while (baseCommunication.send_update_flag.load()) {
//   }

//   baseCommunication.writebuff[0] = 0xCD;
//   baseCommunication.writebuff[1] = 0x0A;
//   baseCommunication.writebuff[2] = 0x01;
//   if (linear_speed >= 0) {
//     baseCommunication.writebuff[3] = 0x00;
//   } else {
//     baseCommunication.writebuff[3] = 0x01;
//     linear_speed = -linear_speed;
//   }
//   baseCommunication.writebuff[4] = (static_cast<int>(linear_speed * 1000) >> 8) & 0xff;
//   baseCommunication.writebuff[5] = static_cast<int>(linear_speed * 1000) & 0xff;

//   baseCommunication.writebuff[6] = 0x00;
//   baseCommunication.writebuff[7] = 0x00;
//   baseCommunication.writebuff[8] = 0x00;

//   if (angular_speed > 0) {
//     baseCommunication.writebuff[9] = 0x00;
//   } else {
//     baseCommunication.writebuff[9] = 0x01;
//     angular_speed *= -1;
//   }

//   baseCommunication.writebuff[10] = (static_cast<int>(angular_speed * 100) >> 8) & 0xff;
//   baseCommunication.writebuff[11] = static_cast<int>(angular_speed * 100) & 0xff;
//   baseCommunication.writebuff[12] = 0x00;
//   for (int i = 2; i < 12; i++) {
//     baseCommunication.writebuff[12] ^= baseCommunication.writebuff[i];
//   }

//   baseCommunication.send_update_flag.store(true);
// }

// void CCodbotBase::AckerCallBack(double V,double angle_rad)
// {
//   float linear_x = V;
//   float angle = static_cast<float>(angle_rad* 180.0 / M_PI);

//   double linear_sign = 0.0;
//   if (linear_x > 0) {
//     linear_sign = 1.0;
//   } else if (linear_x < 0) {
//     linear_sign = -1.0;
//   }
//   linear_x = std::min(std::abs(linear_x),cmd_vel_linear_max);
//   if (linear_sign != 0.0) {
//     linear_x = std::max(std::abs(linear_x),cmd_vel_linear_min);
//   }
//   linear_x = linear_sign * linear_x;

//   double angle_sign = 0.0;
//   if (angle > 0) {
//     angle_sign = 1.0;
//   } else if (angle < 0) {
//     angle_sign = -1.0;
//   }
//   angle = std::min(std::abs(angle),cmd_vel_angle_max);
//   if (angle_sign != 0.0) {
//     angle = std::max(std::abs(angle),cmd_vel_angle_min);
//   }
//   angle = (linear_sign != 0.0) ? static_cast<float>(angle_sign * linear_sign * angle)
//                                 : static_cast<float>(angle_sign * angle);

//   while (baseCommunication.send_update_flag.load()) {
//   }

//   baseCommunication.writebuff[0] = 0xCD;
//   baseCommunication.writebuff[1] = 0x0A;
//   baseCommunication.writebuff[2] = 0x01;
//   if (linear_x >= 0) {
//     baseCommunication.writebuff[3] = 0x00;
//   } else {
//     baseCommunication.writebuff[3] = 0x01;
//     linear_x *= -1;
//   }

//   baseCommunication.writebuff[4] = (static_cast<int>(linear_x * 1000) >> 8) & 0xff;
//   baseCommunication.writebuff[5] = static_cast<int>(linear_x * 1000) & 0xff;
//   baseCommunication.writebuff[6] = 0x00;
//   baseCommunication.writebuff[7] = 0x00;
//   baseCommunication.writebuff[8] = 0x00;

//   if (angle >= 0) {
//     baseCommunication.writebuff[9] = 0x00;
//   } else {
//     baseCommunication.writebuff[9] = 0x01;
//     angle *= -1;
//   }

//   baseCommunication.writebuff[10] = (static_cast<int>(angle) >> 8) & 0xff;
//   baseCommunication.writebuff[11] = static_cast<int>(angle) & 0xff;
//   baseCommunication.writebuff[12] = 0x00;
//   for (int i = 2; i < 12; i++) {
//     baseCommunication.writebuff[12] ^= baseCommunication.writebuff[i];
//   }

//   baseCommunication.send_update_flag.store(true);
// }

/*
  
  brief : 麦轮底盘解析函数
  param Vx 线速度X
  param Vy 线速度Y
  param W 角速度
*/
void CCodbotBase::MecanumCallBack(double Vx,double Vy,double W)
{
  float linear_x_speed = Vx;
  float linear_y_speed = Vy;
  float angular_speed = W;

  float linear_max_limit = cmd_vel_linear_max;
  float angular_max_limit =cmd_vel_anglar_max;
  linear_x_speed = std::max(-linear_max_limit, std::min(linear_x_speed, linear_max_limit));
  linear_y_speed = std::max(-linear_max_limit, std::min(linear_y_speed, linear_max_limit));
  angular_speed = std::max(-angular_max_limit, std::min(angular_speed, angular_max_limit));

{
  std::unique_lock<std::mutex> car_write_wait(write_wait);
  write_.wait(car_write_wait,[&]{return !wait_YN;});

  baseCommunication.writebuff[0] = 0xCD;
  baseCommunication.writebuff[1] = 0x0A;
  baseCommunication.writebuff[2] = 0x01;
  if (linear_x_speed >= 0) {
    baseCommunication.writebuff[3] = 0x00;
  } else {
    baseCommunication.writebuff[3] = 0x01;
    linear_x_speed = -linear_x_speed;
  }
  baseCommunication.writebuff[4] = (static_cast<int>(linear_x_speed * 1000) >> 8) & 0xff;
  baseCommunication.writebuff[5] = static_cast<int>(linear_x_speed * 1000) & 0xff;

  if (linear_y_speed >= 0) {
    baseCommunication.writebuff[6] = 0x00;
  } else {
    baseCommunication.writebuff[6] = 0x01;
    linear_y_speed = -linear_y_speed;
  }
  baseCommunication.writebuff[7] = (static_cast<int>(linear_y_speed * 1000) >> 8) & 0xff;
  baseCommunication.writebuff[8] = static_cast<int>(linear_y_speed * 1000) & 0xff;

  if (angular_speed > 0) {
    baseCommunication.writebuff[9] = 0x00;
  } else {
    baseCommunication.writebuff[9] = 0x01;
    angular_speed *= -1;
  }

  baseCommunication.writebuff[10] = (static_cast<int>(angular_speed * 100) >> 8) & 0xff;
  baseCommunication.writebuff[11] = static_cast<int>(angular_speed * 100) & 0xff;
  baseCommunication.writebuff[12] = 0x00;
  for (int i = 2; i < 12; i++) {
    baseCommunication.writebuff[12] ^= baseCommunication.writebuff[i];
  }
  wait_YN=true;
}
  write_.notify_one();//唤醒写线程让写线程去读
}

/*
  brief:读线程通过滑动窗口来读取数据
*/
void * CCodbotBase::MyReadThread(void * pt)
{
  auto * pt_read = static_cast<CCodbotBase *>(pt);
  unsigned char read_buff = 0;
  bool init_yaw_flag = false;
  pollfd poll_fd={.fd=pt_read->serialNum,
                .events=POLLIN};
  while (pt_read->flag.load()) {
    int nread = read(pt_read->serialNum, &read_buff, 1);
    if (nread <= 0) {
      //poll检查是否有数据可读
      poll(&poll_fd,1,1000);
      if(poll_fd.revents&(POLLERR|POLLHUP)){
        RCLCPP_WARN(logger,"当前设备被拔出");
        break;
      }
      continue;
    }

    //通过滑动窗口维护串口数据，通过帧头（前3个Byte）匹配保证数据是否是我们要接收的
    pt_read->ReceiveUpdate(13, pt_read->baseCommunication.carVelRaw, read_buff);
    pt_read->ReceiveUpdate(12, pt_read->baseCommunication.motorVelRaw, read_buff);

    pt_read->ReceiveUpdate(13, pt_read->baseCommunication.imuRpyRaw, read_buff);
    pt_read->ReceiveUpdate(34, pt_read->baseCommunication.imuRaw, read_buff);
    
    pt_read->ReceiveUpdate(6, pt_read->baseCommunication.ultrasonicRaw, read_buff);

    //麦轮速度解析
    if ((0xfd == pt_read->baseCommunication.carVelRaw[0]) &&
      (0x0a == pt_read->baseCommunication.carVelRaw[1]) &&
      (0x02 == pt_read->baseCommunication.carVelRaw[2]))
    {
      if (pt_read->CheckRawData(pt_read->baseCommunication.carVelRaw, 13, 2)) {
        std::lock_guard<std::mutex> car_v_wait(pt_read->data_wait);
        pt_read->currentBaseData.vx =
          (pt_read->baseCommunication.carVelRaw[3] > 0 ? -1.0F : 1.0F) *
          ((pt_read->baseCommunication.carVelRaw[4] * 256 +
          pt_read->baseCommunication.carVelRaw[5]) / 1000.0F);
        pt_read->currentBaseData.vy =
          (pt_read->baseCommunication.carVelRaw[6] > 0 ? -1.0F : 1.0F) *
          ((pt_read->baseCommunication.carVelRaw[7] * 256 +
          pt_read->baseCommunication.carVelRaw[8]) / 1000.0F);
        pt_read->currentBaseData.angler_speed =
          (pt_read->baseCommunication.carVelRaw[9] > 0 ? -1.0F : 1.0F) *
          ((pt_read->baseCommunication.carVelRaw[10] * 256 +
          pt_read->baseCommunication.carVelRaw[11]) / 100.0F);
        if (std::abs(pt_read->currentBaseData.vx) <= 0.01F) {
          pt_read->currentBaseData.vx = 0.0F;
        }
        if (std::abs(pt_read->currentBaseData.vy) <= 0.01F) {
          pt_read->currentBaseData.vy = 0.0F;
        }
        if (std::abs(pt_read->currentBaseData.angler_speed) <= 0.01F) {
          pt_read->currentBaseData.angler_speed = 0.0F;
        }
        pt_read->baseCommunication.recv_update_flag.store(true);
      }
    }

    //麦轮四个轮子速度解析，不可信
    if ((0xfd == pt_read->baseCommunication.motorVelRaw[0]) &&
      (0x09 == pt_read->baseCommunication.motorVelRaw[1]) &&
      (0x03 == pt_read->baseCommunication.motorVelRaw[2]))
    {
      if (pt_read->CheckRawData(pt_read->baseCommunication.motorVelRaw, 12, 3)) {
        std::lock_guard<std::mutex> v_wait(pt_read->data_wait);
        pt_read->currentBaseData.v1 =
          ((pt_read->baseCommunication.motorVelRaw[3] << 8) +
          pt_read->baseCommunication.motorVelRaw[4]) / 1000.0F;
        pt_read->currentBaseData.v2 =
          ((pt_read->baseCommunication.motorVelRaw[5] << 8) +
          pt_read->baseCommunication.motorVelRaw[6]) / 1000.0F;
        pt_read->currentBaseData.v3 =
          ((pt_read->baseCommunication.motorVelRaw[7] << 8) +
          pt_read->baseCommunication.motorVelRaw[8]) / 1000.0F;
        pt_read->currentBaseData.v4 =
          ((pt_read->baseCommunication.motorVelRaw[9] << 8) +
          pt_read->baseCommunication.motorVelRaw[10]) / 1000.0F;
      }
    }

    //yaw角解析
    if ((0xfd == pt_read->baseCommunication.imuRpyRaw[0]) &&
      (0x0a == pt_read->baseCommunication.imuRpyRaw[1]) &&
      (0x05 == pt_read->baseCommunication.imuRpyRaw[2]))
    {
      if (pt_read->CheckRawData(pt_read->baseCommunication.imuRpyRaw, 13, 5)) {
      std::lock_guard<std::mutex> imu_RPY_lock(pt_read->data_wait);
        pt_read->currentBaseData.yaw =
          ((pt_read->baseCommunication.imuRpyRaw[9] > 0 ? -1.0F : 1.0F) *
          ((pt_read->baseCommunication.imuRpyRaw[10] * 256 +
          pt_read->baseCommunication.imuRpyRaw[11]) / 100.0F)) * M_PI / 180.0F;

        if (pt_read->currentBaseData.yaw < 0) {
          pt_read->currentBaseData.yaw += static_cast<float>(2.0 * M_PI);
        }
        if (!init_yaw_flag) {
          pt_read->currentBaseData.init_yaw = pt_read->currentBaseData.yaw;
          pt_read->currentBaseData.curr_orien = 0.0F;
          init_yaw_flag = true;
        } else {
          pt_read->currentBaseData.curr_orien =
            -(pt_read->currentBaseData.yaw - pt_read->currentBaseData.init_yaw);
          if (pt_read->currentBaseData.curr_orien > M_PI) {
            pt_read->currentBaseData.curr_orien -= static_cast<float>(2.0 * M_PI);
          }
          if (pt_read->currentBaseData.curr_orien < -M_PI) {
            pt_read->currentBaseData.curr_orien += static_cast<float>(2.0 * M_PI);
          }
        }
      }
    }
    
    //解析底盘的角速度，加速度，四元数姿态
    if ((0xfd == pt_read->baseCommunication.imuRaw[0]) &&
      (0x1f == pt_read->baseCommunication.imuRaw[1]) &&
      (0x06 == pt_read->baseCommunication.imuRaw[2]))
    {
      if (pt_read->CheckRawData(pt_read->baseCommunication.imuRaw, 34, 6)) {
        std::lock_guard<std::mutex> imu_lock(pt_read->data_wait);
        pt_read->imu_data.angular_velocity_x = -1.0 *
          ((pt_read->baseCommunication.imuRaw[3] > 0 ? -1.0 : 1.0) *
          (((pt_read->baseCommunication.imuRaw[4] << 8) +
          pt_read->baseCommunication.imuRaw[5]) / 1000.0));
        pt_read->imu_data.angular_velocity_y =
          (pt_read->baseCommunication.imuRaw[6] > 0 ? -1.0 : 1.0) *
          (((pt_read->baseCommunication.imuRaw[7] << 8) +
          pt_read->baseCommunication.imuRaw[8]) / 1000.0);
        pt_read->imu_data.angular_velocity_z =
          (pt_read->baseCommunication.imuRaw[9] > 0 ? -1.0 : 1.0) *
          (((pt_read->baseCommunication.imuRaw[10] << 8) +
          pt_read->baseCommunication.imuRaw[11]) / 1000.0);
        }
      if (pt_read->CheckRawData(pt_read->baseCommunication.imuRaw, 34, 6)) {
        std::lock_guard<std::mutex> imu_lock(pt_read->data_wait);
        pt_read->imu_data.linear_acceleration_x = -1.0 *
          ((pt_read->baseCommunication.imuRaw[12] > 0 ? -1.0 : 1.0) *
          (((pt_read->baseCommunication.imuRaw[13] << 8) +
          pt_read->baseCommunication.imuRaw[14]) / 1000.0));
        pt_read->imu_data.linear_acceleration_y =
          (pt_read->baseCommunication.imuRaw[15] > 0 ? -1.0 : 1.0) *
          (((pt_read->baseCommunication.imuRaw[16] << 8) +
          pt_read->baseCommunication.imuRaw[17]) / 1000.0);
        pt_read->imu_data.linear_acceleration_z =
          (pt_read->baseCommunication.imuRaw[18] > 0 ? -1.0 : 1.0) *
          (((pt_read->baseCommunication.imuRaw[19] << 8) +
          pt_read->baseCommunication.imuRaw[20]) / 1000.0);

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, pt_read->currentBaseData.curr_orien);
        pt_read->imu_data.orientation_w = q.w();
        pt_read->imu_data.orientation_x = q.x();
        pt_read->imu_data.orientation_y = q.y();
        pt_read->imu_data.orientation_z = q.z();
      }
    }

    //解析超声波
    if ((0xfd == pt_read->baseCommunication.ultrasonicRaw[0]) &&
      (0x03 == pt_read->baseCommunication.ultrasonicRaw[1]) &&
      (0x08 == pt_read->baseCommunication.ultrasonicRaw[2]))
    {
      if (pt_read->CheckRawData(pt_read->baseCommunication.ultrasonicRaw, 6, 8)) {
        uint16_t raw_distance =
          static_cast<uint16_t>((pt_read->baseCommunication.ultrasonicRaw[3] << 8) |
          pt_read->baseCommunication.ultrasonicRaw[4]);
        pt_read->ultrasonic_range = raw_distance * 0.001; // 转换为米
      }
    }
  }
  return nullptr;
}

/*
  brief:滑动窗口来更新，然后下面通过帧头匹配（即每来个长数组，把整体前移，把接收到数据拼到最后。等帧头数据匹配上。同一时刻只有可能一个长数组匹配上）
  params:data_len数组长度，data_type要移动的数组，new_buf写入的数据。
*/
void CCodbotBase::ReceiveUpdate(int data_len, unsigned char * data_type, unsigned char new_buff)
{
  for (int i = 0; i < data_len - 1; i++) {
    data_type[i] = data_type[i + 1];
  }
  data_type[data_len - 1] = new_buff;
}

/*
  brief:检查数据是否损坏
*/
bool CCodbotBase::CheckRawData(unsigned char * raw_data, int data_num, int current_code)
{
  unsigned char check_num = 0;
  for (int i = 2; i < (data_num - 1); i++) {
    check_num ^= raw_data[i];
  }

  if ((debug_num >> (current_code - 1)) & 0x01) {
    std::cout << "\033[32m#" << current_code << " ";
    for (int i = 0; i < data_num; ++i) {
      printf("%02x ", raw_data[i]);
    }
    std::cout << "\033[0m" << std::endl;
  }

  if (check_num == raw_data[data_num - 1]) {
    return true;
  }

  RCLCPP_WARN(logger, "frame %d xor check failed", current_code);
  return false;
}

/*
  brief:写线程，写入数据
*/
void * CCodbotBase::MyWriteThread(void * th)
{
  auto * pt_write = static_cast<CCodbotBase *>(th);
  unsigned char buff[13] = {0xcd, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  while(pt_write->flag.load()){
    {
      std::unique_lock<std::mutex> lk(pt_write->write_wait);
      pt_write->write_.wait_for(lk,std::chrono::milliseconds(100),[&]{
        return !pt_write->flag.load()||pt_write->wait_YN;});
      if(!pt_write->wait_YN){
        continue;
      }
      std::memcpy(buff,pt_write->baseCommunication.writebuff,13);
      pt_write->wait_YN=false;
    }
      if (pt_write->debug_num & 0x01) {
      std::cout << "\033[32m#1 ";
      for (int i = 0; i < 13; ++i) {
        printf("%02x ", buff[i]);
      }
        std::cout << "\033[0m" << std::endl;
      }
      write(pt_write->serialNum,buff, 13);
      pt_write->write_.notify_one();
      usleep(1000);
    }
    {
      usleep(1000);
    }
  return nullptr;
}

/*
  停止底盘所有线程
*/
bool CCodbotBase::MystopThread(){
    flag.store(false);
    write_.notify_all();
    pthread_join(th_base_read,nullptr);
    pthread_join(th_base_write,nullptr);
    close(serialNum);
    serialNum=-1;
    return true;
}

/*
  brief:读取数据
  params:radius轮子半径,L为lx+ly,vel为收到的每个轮子的线速度，imu为收到的底盘姿态数据,Range接收到的距离值
*/
bool CCodbotBase::readData(double redius,double L,double vel[4],double imu[10],double &Range){
    std::lock_guard<std::mutex> mutex_lock(data_wait);
    vel[0]=(currentBaseData.vx-currentBaseData.vy-(L*currentBaseData.angler_speed))/redius;
    vel[1]=(currentBaseData.vx+currentBaseData.vy-(L*currentBaseData.angler_speed))/redius;
    vel[2]=(currentBaseData.vx+currentBaseData.vy+(L*currentBaseData.angler_speed))/redius;
    vel[3]=(currentBaseData.vx-currentBaseData.vy+(L*currentBaseData.angler_speed))/redius;
    imu[0]=imu_data.linear_acceleration_x;
    imu[1]=imu_data.linear_acceleration_y;
    imu[2]=imu_data.linear_acceleration_z;
    imu[3]=imu_data.angular_velocity_x;
    imu[4]=imu_data.angular_velocity_y;
    imu[5]=imu_data.angular_velocity_z;
    imu[6]=imu_data.orientation_x;
    imu[7]=imu_data.orientation_y;
    imu[8]=imu_data.orientation_z;
    imu[9]=imu_data.orientation_w;
    Range=ultrasonic_range;
    return true;
}
