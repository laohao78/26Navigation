#pragma once

#include <iostream>
#include <libserial/SerialPort.h>
#include <string>
#include <vector>
#include <memory>
#include <cstring>
#include <limits>

using namespace LibSerial;

typedef union
{
    uint8_t U8_Buff[4];
    float Float;
} Bint32_Union;

typedef union
{
    uint8_t U8_Buff[2];
    uint16_t UInt16;
} Bint16_Union;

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

class Driver
{
private:
    std::shared_ptr<SerialPort> _serial_port = nullptr;
    std::string _port_name;
    BaudRate _bps;
    bool isOpen = false;

    // 串口发送单个字节
    int send(unsigned char byte)
    {
        try
        {
            _serial_port->WriteByte(byte);
        }
        catch (const std::runtime_error &)
        {
            std::cerr << "Serial write runtime_error." << std::endl;
            return -2;
        }
        catch (const NotOpen &)
        {
            std::cerr << "Serial port not open." << std::endl;
            return -1;
        }
        return 0;
    }

    // 串口发送字节数组
    int send(const std::vector<unsigned char> &data)
    {
        try
        {
            _serial_port->Write(data);
            // std::cout << "[Driver] Sent good " << std::endl;
        }
        catch (const std::runtime_error &)
        {
            std::cerr << "Serial write runtime_error." << std::endl;
            return -2;
        }
        catch (const NotOpen &)
        {
            std::cerr << "Serial port not open." << std::endl;
            return -1;
        }

        _serial_port->DrainWriteBuffer(); // 等待写缓冲区耗尽
        return 0;
    }

public:
    Driver(const std::string &port_name, BaudRate bps)
        : _port_name(port_name), _bps(bps) {

        }
    ~Driver() { close(); }

    // 打开串口
    int open()
    {
        _serial_port = std::make_shared<SerialPort>();
        try
        {
            _serial_port->Open(_port_name);
            _serial_port->SetBaudRate(_bps);
            _serial_port->SetCharacterSize(CharacterSize::CHAR_SIZE_8);
            _serial_port->SetFlowControl(FlowControl::FLOW_CONTROL_NONE);
            _serial_port->SetParity(Parity::PARITY_NONE);
            _serial_port->SetStopBits(StopBits::STOP_BITS_1);
        }
        catch (...)
        {
            std::cerr << "Failed to open serial port: " << _port_name << std::endl;
            isOpen = false;
            return -1;
        }

        _serial_port->FlushIOBuffers();
        isOpen = true;
        return 0;
    }

    // 关闭串口
    void close()
    {
        if (_serial_port != nullptr)
        {
            _serial_port->Close();
            _serial_port = nullptr;
            isOpen = false;
        }
    }

    // 通过串口发送下位机协议数据（vy_set + vx_set + CRC8）
    void nav_data(float vx, float vy, float wz, float yaw, float pitch, float depth, const Control_Flag_t &controlFlag)
    {
        if (!isOpen)
        {
            std::cerr << "Serial port not open!" << std::endl;
            return;
        }

        //下位机死区0.05
        //if(vx>0.15) vx=0.15;
        //else if(vx<-0.15) vx=-0.15;
        //if(vy>0.15) vy=0.15;   
        //else if(vy<-0.15) vy=-0.15;
        //if(wz>0.3) wz=0.3;   
        //else if(wz<-0.3) wz=-0.3;
        //下位机0.0021

        std::cout << "\033[32m[Driver] Send cmd_vel_chassis: vx=" << vx 
          << " m/s, vy=" << vy 
          << " m/s, wz=" << wz 
          << " rad/s\033[0m" << std::endl;

        Bint32_Union vy_union, vx_union, wz_union, yaw_Union, pitch_Union, Depth_Union;
        vx_union.Float = vx;
        vy_union.Float = vy;//thth
        wz_union.Float = wz;

        yaw_Union.Float = yaw;
        pitch_Union.Float = pitch;
        Depth_Union.Float = depth;

        std::vector<unsigned char> buf(26);
        buf[0] = vx_union.U8_Buff[0];
        buf[1] = vx_union.U8_Buff[1];
        buf[2] = vx_union.U8_Buff[2];
        buf[3] = vx_union.U8_Buff[3];

        buf[4] = vy_union.U8_Buff[0];
        buf[5] = vy_union.U8_Buff[1];
        buf[6] = vy_union.U8_Buff[2];
        buf[7] = vy_union.U8_Buff[3];

        buf[8] = wz_union.U8_Buff[0];
        buf[9] = wz_union.U8_Buff[1];
        buf[10] = wz_union.U8_Buff[2];
        buf[11] = wz_union.U8_Buff[3];

        buf[12] = yaw_Union.U8_Buff[0];
        buf[13] = yaw_Union.U8_Buff[1];
        buf[14] = yaw_Union.U8_Buff[2];
        buf[15] = yaw_Union.U8_Buff[3];

        buf[16] = pitch_Union.U8_Buff[0];
        buf[17] = pitch_Union.U8_Buff[1];
        buf[18] = pitch_Union.U8_Buff[2];
        buf[19] = pitch_Union.U8_Buff[3];

        buf[20] = Depth_Union.U8_Buff[0];
        buf[21] = Depth_Union.U8_Buff[1];
        buf[22] = Depth_Union.U8_Buff[2];
        buf[23] = Depth_Union.U8_Buff[3];

        buf[24] = controlFlag.all_flags;
        // 计算 CRC8 (多项式 0x07)
        uint8_t crc = 0;
        for (int i = 0; i < 25; i++)
        {
            crc ^= buf[i];
            for (int j = 0; j < 8; j++)
            {
                if (crc & 0x80)
                    crc = (crc << 1) ^ 0x07;
                else
                    crc <<= 1;
            }
        }
        buf[25] = crc;

        send(buf);
    }
    
    // 串口接收单字节（可添加超时）
    int recvdata(unsigned char &byte, size_t msTimeout = 0)
    {
        try
        {
            _serial_port->ReadByte(byte, msTimeout);
        }
        catch (const ReadTimeout &)
        {
            return -2;
        }
        catch (const NotOpen &)
        {
            return -1;
        }
        return 0;
    }
    
    int recv_nav_data(float& pitch, float& yaw, float& depth,uint8_t& game_progress,
        uint16_t& stage_remain_time,
        uint16_t& ally_7_robot_hp,size_t msTimeout = 0)
    {
        // 检查串口是否打开
        if (!isOpen)
        {
            std::cerr << "Serial port not open when receiving nav data!" << std::endl;
            return -1;
        }

        std::vector<unsigned char> recv_buf(18);
        for (int i = 0; i < 18; i++)
        {
            int ret = recvdata(recv_buf[i], msTimeout);
            if (ret != 0)
            {
                // std::cerr << "Failed to receive byte " << i << ", error code: " << ret << std::endl;
                return -2;
            }
        }

        // 校验CRC8（沿用原有发送端的CRC计算逻辑）
        uint8_t crc = 0;
        for (int i = 0; i < 17; i++)
        {
            crc ^= recv_buf[i];
            for (int j = 0; j < 8; j++)
            {
                if (crc & 0x80)
                    crc = (crc << 1) ^ 0x07;
                else
                    crc <<= 1;
            }
        }
        if (crc != recv_buf[17])
        {
            std::cerr << "CRC check failed! Calculated: " << (int)crc << ", Received: " << (int)recv_buf[17] << std::endl;
            return -3;
        }

        // 解析浮点型速度数据
        Bint32_Union  yaw_Union, pitch_Union, Depth_Union;
        // v1.2.0 0x0001 比赛状态数据
        uint8_t game_progress_temp;
        Bint16_Union stage_remain_time_union;
        // v1.2.0 0x0003 机器人血量数据
        Bint16_Union ally_7_robot_hp_union;

        yaw_Union.U8_Buff[0] = recv_buf[0];
        yaw_Union.U8_Buff[1] = recv_buf[1];
        yaw_Union.U8_Buff[2] = recv_buf[2];
        yaw_Union.U8_Buff[3] = recv_buf[3];

        pitch_Union.U8_Buff[0] = recv_buf[4];
        pitch_Union.U8_Buff[1] = recv_buf[5];
        pitch_Union.U8_Buff[2] = recv_buf[6];
        pitch_Union.U8_Buff[3] = recv_buf[7];

        Depth_Union.U8_Buff[0] = recv_buf[8];
        Depth_Union.U8_Buff[1] = recv_buf[9];
        Depth_Union.U8_Buff[2] = recv_buf[10];
        Depth_Union.U8_Buff[3] = recv_buf[11];

        game_progress_temp = recv_buf[12]; // v1.2.0 0x0001 比赛状态数据
        stage_remain_time_union.U8_Buff[0] = recv_buf[13]; //
        stage_remain_time_union.U8_Buff[1] = recv_buf[14];
        ally_7_robot_hp_union.U8_Buff[0] = recv_buf[15];
        ally_7_robot_hp_union.U8_Buff[1] = recv_buf[16];

        // 赋值输出参数
        yaw = yaw_Union.Float;
        pitch = pitch_Union.Float;
        depth = Depth_Union.Float;

        // game_progress = game_progress_temp;
        game_progress = 4;
        stage_remain_time = stage_remain_time_union.UInt16;
        ally_7_robot_hp = ally_7_robot_hp_union.UInt16;

        return 0;
    }

};