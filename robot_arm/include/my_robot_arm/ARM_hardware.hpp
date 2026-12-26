#ifndef ARM_hardware_HPP
#define ARM_hardware_HPP

#include <fcntl.h>   // open()、O_RDWR、O_NOCTTY、O_SYNC
#include <unistd.h>  // read()、write()、close()
#include <termios.h>  // 波特率相关
#include <string>
#include <vector>
#include <sys/ioctl.h>
#include <thread>
#include <chrono>

#define APP_PACKET_HEADER                  0x55  /* 通信协议帧头 */

typedef enum
{
	CMD_VERSION_QUERY = 1,
	CMD_SERVO_OFFSET_READ,
	CMD_MULT_SERVO_MOVE,
	CMD_COORDINATE_SET = 4,
	CMD_ACTION_GROUP_RUN = 6,
	CMD_FULL_ACTION_STOP,
	CMD_FULL_ACTION_ERASE,
	CMD_CHASSIS_CONTROL,
	CMD_SERVO_OFFSET_SET,	
	CMD_SERVO_OFFSET_DOWNLOAD,
	CMD_SERVOS_RESET,
	CMD_ANGLE_BACK_READING,
	CMD_ACTION_DOWNLOAD = 25,
	CMD_FUNC_NULL
}AppFunctionStatus;

struct ARM_hardware_config
{
    std::string device_id;
	std::string device_name;
	int baud_rate=9600;
};

struct ARM_hardware_rx_packet{
	int cmd=0;
	std::vector<int> rx_packet;
	std::vector<int> Parsed_data;
};

class ARM_hardware{
public:
    bool ARM_open(const ARM_hardware_config &usart_config);
    bool ARM_read(ARM_hardware_rx_packet &my_robot_rx_packet);
    bool ARM_write(uint16_t duty[6],uint16_t times);
	bool unpack(ARM_hardware_rx_packet &my_robot_rx_packet);
	bool read_request();
	bool ARM_stop();
private:
    int fd_=-1;
    ARM_hardware_config usart_conifg;
	speed_t to_linux_baud(int Baud_rate);
	bool flag;//标志位
	std::vector <uint8_t> tx_last;
};
#endif //ARM_hardware_HPP