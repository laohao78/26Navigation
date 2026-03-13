#ifndef UART_HPP
#define UART_HPP

#include "Params.hpp"
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <libserial/SerialPort.h>
#include <math.h>
#include <string.h>
#include <sys/time.h>
#include <sys/types.h>

using namespace LibSerial;

#define UsbFrameHead 0x42    // USB通信帧头
#define UsbFrameLengthMin 4  // USB通信帧最短长度（字节）
#define UsbFrameLengthMax 30 // USB通信帧最长长度（字节）

namespace wutrm {
inline double now() {
  timeval tv;
  gettimeofday(&tv, NULL);
  return (double)tv.tv_sec + (double)tv.tv_usec / 1000000;
}
} // namespace wutrm
typedef union {
  uint8_t U8_Buff[2];
  uint16_t U16;
} Bint16_Union;

typedef union {
  uint8_t U8_Buff[4];
  float Float;
} Bint32_Union;

typedef union {

  struct _control_flags {
    uint8_t auto_aim : 1;        // 自动瞄准标志
    uint8_t auto_shoot : 1;      // 自动射击标志
    uint8_t exit_auto_aim : 1;   // 退出自动瞄准标志
    uint8_t exit_auto_shoot : 1; // 退出自动射击标志
    uint8_t reserved : 4;        // 保留位
  } bits;
  uint8_t all_flags;

} Control_Flag_t;

typedef struct {
  bool receiveStart;                              // 数据接收开始标志
  uint8_t receiveIndex;                           // 接收序列号
  bool receiveFinished;                           // 接收并校验成功
  uint8_t receiveBuff[UsbFrameLengthMax];         // 临时接收数据区
  uint8_t receiveBuffFinished[UsbFrameLengthMax]; // 校验完成数据区
} Usb_Struct;

typedef struct Gimbal_Position {
  float cur_yaw = 0.0f;
  float cur_pitch = 0.0f;
  uint8_t enemy_color = 0;
} Gimbal_Position_t;

typedef struct Target_Position {
  float tar_yaw = 0.0f;
  float tar_pitch = 0.0f;
  float tar_depth = 0.0f;
} Target_Position_t;

struct GimbalPose {
  float pitch;
  float yaw;
  float roll;
  double timestamp;
  uint8_t enemy_color;

  GimbalPose(float pitch = 0.0, float yaw = 0.0, float roll = 0.0,
             double timestamp = 0.0) {
    this->pitch = pitch;
    this->yaw = yaw;
    this->roll = roll;
    this->timestamp = timestamp;
  }

  GimbalPose operator=(const float init_value) {
    this->pitch = init_value;
    this->yaw = init_value;
    this->roll = init_value;
    this->timestamp = wutrm::now();
    this->enemy_color = wutrm::NONE;
    return *this;
  }

  friend GimbalPose operator-(const GimbalPose &gm1, const GimbalPose gm2) {
    GimbalPose temp{};
    temp.pitch = gm1.pitch - gm2.pitch;
    temp.yaw = gm1.yaw - gm2.yaw;
    temp.roll = gm1.roll - gm2.roll;
    temp.timestamp = wutrm::now();
    temp.enemy_color = gm1.enemy_color;
    return temp;
  }

  friend GimbalPose operator+(const GimbalPose &gm1, const GimbalPose gm2) {
    GimbalPose temp{};
    temp.pitch = gm1.pitch + gm2.pitch;
    temp.yaw = gm1.yaw + gm2.yaw;
    temp.roll = gm1.roll + gm2.roll;
    temp.timestamp = wutrm::now();
    temp.enemy_color = gm1.enemy_color;
    return temp;
  }

  friend GimbalPose operator*(const GimbalPose &gm, const float k) {
    GimbalPose temp{};
    temp.pitch = gm.pitch * k;
    temp.yaw = gm.yaw * k;
    temp.roll = gm.roll * k;
    temp.timestamp = wutrm::now();
    temp.enemy_color = gm.enemy_color;
    return temp;
  }

  friend GimbalPose operator*(const float k, const GimbalPose &gm) {

    GimbalPose temp{};
    temp.pitch = gm.pitch * k;
    temp.yaw = gm.yaw * k;
    temp.roll = gm.roll * k;
    temp.timestamp = wutrm::now();
    temp.enemy_color = gm.enemy_color;
    return temp;
  }

  friend GimbalPose operator/(const GimbalPose &gm, const float k) {
    GimbalPose temp{};
    temp.pitch = gm.pitch / k;
    temp.yaw = gm.yaw / k;
    temp.roll = gm.roll / k;
    temp.timestamp = wutrm::now();
    temp.enemy_color = gm.enemy_color;
    return temp;
  }

  friend std::ostream &operator<<(std::ostream &out, const GimbalPose &gm) {
    out << "[pitch : " << gm.pitch << ", yaw : " << gm.yaw << "]";
    return out;
  }

  float norm() {
    return static_cast<float>(sqrt(pow(this->pitch, 2) + pow(this->yaw, 2)));
  }
};

class Driver {

private:
  std::shared_ptr<SerialPort> _serial_port = nullptr;
  std::string _port_name; // 端口名字
  BaudRate _bps;          // 波特率
  bool isOpen = false;
  Usb_Struct usb_Struct;

private:
  int recv(unsigned char &charBuffer, size_t msTimeout = 0) {
    /*try检测语句块有没有异常。如果没有发生异常,就检测不到。
    如果发生异常，則交给 catch 处理，执行 catch 中的语句* */
    try {
      /*从串口读取一个数据,指定msTimeout时长内,没有收到数据，抛出异常。
      如果msTimeout为0，则该方法将阻塞，直到数据可用为止。*/
      _serial_port->ReadByte(charBuffer,
                             msTimeout); // 可能出现异常的代码段

    } catch (const ReadTimeout &) // catch捕获并处理 try 检测到的异常。
    {
      // std::cerr << "The ReadByte() call has timed out." << std::endl;
      return -2;
    } catch (const NotOpen &) // catch()中指明了当前 catch 可以处理的异常类型
    {
      std::cerr << "Port Not Open ..." << std::endl;
      return -1;
    }
    return 0;
  };

  int send(unsigned char charbuffer) {

    // try检测语句块有没有异常
    try {
      _serial_port->WriteByte(charbuffer); // 写数据到串口
    } catch (const std::runtime_error &) // catch捕获并处理 try 检测到的异常。
    {
      std::cerr << "The Write() runtime_error." << std::endl;
      return -2;
    } catch (const NotOpen &) // catch捕获并处理 try 检测到的异常。
    {
      std::cerr << "Port Not Open ..." << std::endl;
      return -1;
    }
    // _serial_port->DrainWriteBuffer(); //
    // 等待，直到写缓冲区耗尽，然后返回。
    return 0;
  }

  int send(const std::vector<unsigned char> &data) {
    try {
      _serial_port->Write(data);
    } catch (const std::runtime_error &) {
      std::cerr << "The Write() runtime_error." << std::endl;
      return -2;
    } catch (const NotOpen &) {
      std::cerr << "Port Not Open ..." << std::endl;
      return -1;
    }

    _serial_port->DrainWriteBuffer(); // 非阻塞模式下不需要等待缓冲区耗尽

    return 0;
  }

public:
  // 定义构造函数
  Driver(const std::string &port_name, BaudRate bps)
      : _port_name(port_name), _bps(bps){};
  // 定义析构函数
  ~Driver() { this->close(); };

public:
  int open() {
    _serial_port = std::make_shared<SerialPort>();
    if (_serial_port == nullptr) {
      std::cerr << "Serial Create Failed ." << std::endl;
      return -1;
    }
    // try检测语句块有没有异常
    try {
      _serial_port->Open(_port_name);  // 打开串口
      _serial_port->SetBaudRate(_bps); // 设置波特率
      _serial_port->SetCharacterSize(CharacterSize::CHAR_SIZE_8); // 8位数据位
      _serial_port->SetFlowControl(FlowControl::FLOW_CONTROL_NONE); // 设置流控
      _serial_port->SetParity(Parity::PARITY_NONE);                 // 无校验
      _serial_port->SetStopBits(StopBits::STOP_BITS_1); // 1个停止位
    } catch (const OpenFailed &) // catch捕获并处理 try 检测到的异常。
    {
      std::cerr << "Serial port: " << _port_name << "open failed ..."
                << std::endl;

      isOpen = false;
      return -2;
    } catch (const AlreadyOpen &) // catch捕获并处理 try 检测到的异常。
    {
      std::cerr << "Serial port: " << _port_name << "open failed ..."
                << std::endl;
      isOpen = false;
      return -3;
    } catch (...) // catch捕获并处理 try 检测到的异常。
    {
      std::cerr << "Serial port: " << _port_name << " recv exception ..."
                << std::endl;
      isOpen = false;
      return -4;
    }
    _serial_port->FlushIOBuffers();

    usb_Struct.receiveStart = false;
    usb_Struct.receiveIndex = 0;
    usb_Struct.receiveFinished = false;

    isOpen = true;
    return 0;
  };

  int senddata(unsigned char charbuffer) { return send(charbuffer); }
  int recvdata(unsigned char &charBuffer, size_t msTimeout) {
    return recv(charBuffer, msTimeout);
  }

  /**
   * @brief 云台自瞄
   * @param 略
   */
  void shoot_angle(float yaw, float pitch, float depth,
                   const Control_Flag_t &controlFlag) {
    if (isOpen) {
      Bint32_Union yaw_Union;
      Bint32_Union pitch_Union;
      Bint32_Union Depth_Union;

      std::vector<unsigned char> sendBuff(17);
      unsigned char check = 0;

      yaw_Union.Float = yaw;
      pitch_Union.Float = pitch;
      Depth_Union.Float = depth;

      sendBuff[0] = 0x42; // 帧头
      sendBuff[1] = 0x12; // 地址帧
      sendBuff[2] = 17;   // 帧长

      sendBuff[3] = yaw_Union.U8_Buff[0];
      sendBuff[4] = yaw_Union.U8_Buff[1];
      sendBuff[5] = yaw_Union.U8_Buff[2];
      sendBuff[6] = yaw_Union.U8_Buff[3];

      sendBuff[7] = pitch_Union.U8_Buff[0];
      sendBuff[8] = pitch_Union.U8_Buff[1];
      sendBuff[9] = pitch_Union.U8_Buff[2];
      sendBuff[10] = pitch_Union.U8_Buff[3];

      sendBuff[11] = Depth_Union.U8_Buff[0];
      sendBuff[12] = Depth_Union.U8_Buff[1];
      sendBuff[13] = Depth_Union.U8_Buff[2];
      sendBuff[14] = Depth_Union.U8_Buff[3];

      sendBuff[15] = controlFlag.all_flags;
      for (size_t i = 0; i <= 15; i++) {
        check += sendBuff[i];
      }
      sendBuff[16] = check;

      send(sendBuff);

    } else {
      std::cout << "Error: Uart Open failed!!!!" << std::endl;
    }
  }

  /**
   * @brief 蜂鸣器音效
   *
   * @param sound
   * >  1：确认/OK
   * >  2：报警/Warnning
   * >  3：完成/Finish
   * >  4：提示/Ding
   * >  5：开机/Systemstart
   */
  void buzzerSound(unsigned char sound) {
    if (isOpen) {
      std::vector<unsigned char> sendBuff(7);
      ;
      unsigned char check = 0;

      sendBuff[0] = 0x42;  // 帧头
      sendBuff[1] = 0x04;  // 地址
      sendBuff[2] = 5;     // 帧长
      sendBuff[3] = sound; // 音效

      for (size_t i = 0; i < 4; i++) {
        check += sendBuff[i];
      }
      sendBuff[4] = check;

      send(sendBuff);
    } else {
      std::cout << "Error: Uart Open failed!!!!" << std::endl;
    }
  }

  /**
   * @brief 串口接收下位机比赛开始信号
   *
   */
  bool receiveStartSignal(void) {
    uint8_t resByte;
    int ret = 0;

    ret = recvdata(resByte, 3000);

    if (ret == 0) {
      if (resByte == (int)UsbFrameHead && !usb_Struct.receiveStart) // 帧头检测
      {
        usb_Struct.receiveStart = true;
        usb_Struct.receiveBuff[0] = resByte;
        usb_Struct.receiveBuff[2] = UsbFrameLengthMin;
        usb_Struct.receiveIndex = 1;
      } else if (usb_Struct.receiveIndex == 2) // 数据长度
      {

        usb_Struct.receiveBuff[usb_Struct.receiveIndex] = resByte;
        usb_Struct.receiveIndex++;

        if (resByte > UsbFrameLengthMax ||
            resByte < UsbFrameLengthMin) // 帧长校验
        {
          usb_Struct.receiveBuff[2] = UsbFrameLengthMin;
          usb_Struct.receiveIndex = 0;
          usb_Struct.receiveStart = false;
        }
      } else if (usb_Struct.receiveStart &&
                 usb_Struct.receiveIndex < UsbFrameLengthMax) {
        usb_Struct.receiveBuff[usb_Struct.receiveIndex] = resByte;
        usb_Struct.receiveIndex++;
      }

      // 帧接收完毕
      if ((usb_Struct.receiveIndex >= UsbFrameLengthMax ||
           usb_Struct.receiveIndex >= usb_Struct.receiveBuff[2]) &&
          usb_Struct.receiveIndex >= UsbFrameLengthMin) {

        uint8_t check = 0;
        uint8_t length = UsbFrameLengthMin;

        length = usb_Struct.receiveBuff[2];
        for (int i = 0; i < length - 1; i++)
          check += usb_Struct.receiveBuff[i];

        if (check == usb_Struct.receiveBuff[length - 1]) // 校验位
        {
          memcpy(usb_Struct.receiveBuffFinished, usb_Struct.receiveBuff,
                 UsbFrameLengthMax);
          usb_Struct.receiveFinished = true;

          usb_Struct.receiveIndex = 0;
          usb_Struct.receiveStart = false;

          // 任务开始指令
          if (0x21 == (int)usb_Struct.receiveBuffFinished[1]) {
            return true;
          }
        } else {
          usb_Struct.receiveIndex = 0;
          usb_Struct.receiveStart = false;
          return false;
        }
      }
    }
    return false;
  }

  void Unpack_Gimbal_Data(GimbalPose *gimbalData) {
    if (usb_Struct.receiveBuffFinished[0] != 0x42 ||
        usb_Struct.receiveBuffFinished[1] != 0x21) {
      return;
    }

    // uint8_t receivedChecksum = 0x00;
    // for (int i = 0; i < 12; i++)
    // 	receivedChecksum += usb_Struct.receiveBuffFinished[i];

    // if (receivedChecksum == usb_Struct.receiveBuffFinished[12])
    {
      uint8_t *yawDataPtr = &usb_Struct.receiveBuffFinished[3];
      uint8_t *pitchDataPtr = &usb_Struct.receiveBuffFinished[7];

      float cur_yaw, cur_pitch;
      memcpy(&cur_yaw, yawDataPtr, sizeof(float));
      memcpy(&cur_pitch, pitchDataPtr, sizeof(float));

      uint8_t enemy_color = usb_Struct.receiveBuffFinished[11];

      // 将数据填充到gimbalData结构体中
      gimbalData->yaw = cur_yaw;
      gimbalData->pitch = cur_pitch;
      gimbalData->enemy_color = enemy_color;
    }
  }

  void close() {
    if (_serial_port != nullptr) {
      /*关闭串口。串口的所有设置将会丢失，并且不能在串口上执行更多的I/O操作。*/
      _serial_port->Close();
      _serial_port = nullptr;
    }
  };
};

#endif