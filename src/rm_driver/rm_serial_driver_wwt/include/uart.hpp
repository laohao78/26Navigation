#pragma once

#include <iostream>
#include <libserial/SerialPort.h>
#include <string>
#include <vector>
#include <memory>
#include <cstring>
#include <limits>
#include <thread>
#include <atomic>
#include <functional>

using namespace LibSerial;

typedef union
{
    uint8_t U8_Buff[4];
    float Float;
} Bint32_Union;

class Driver
{
public:
    using NavDataCallback = std::function<void(float vx, float vy, float wz)>;

private:
    // 串口
    std::shared_ptr<SerialPort> _serial_port = nullptr;
    std::string _port_name;
    BaudRate _bps;
    bool isOpen = false;

    // 接收线程
    std::thread _recv_thread;
    std::atomic<bool> _running{false};

    // 回调
    NavDataCallback _nav_callback;

    // ========== 发送 ==========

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

    int send(const std::vector<unsigned char> &data)
    {
        try
        {
            _serial_port->Write(data);
            std::cout << "[Driver] Sent good" << std::endl;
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
        _serial_port->DrainWriteBuffer();
        return 0;
    }

    // ========== 接收底层 ==========

    int recvdata(unsigned char &byte, size_t msTimeout = 100)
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

    // ========== 帧解析 ==========

    int parse_nav_data()
    {
        std::vector<unsigned char> buf(13);
        for (int i = 0; i < 13; i++)
        {
            if (recvdata(buf[i], 100) != 0)
                return -1;
        }

        // CRC 计算时把帧头 0x11 也纳入
        uint8_t crc = 0;
        unsigned char header = 0x11;

        // 先处理帧头
        crc ^= header;
        for (int j = 0; j < 8; j++)
        {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0x07;
            else
                crc <<= 1;
        }
        // 再处理数据字节 buf[0~11]
        for (int i = 0; i < 12; i++)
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

        if (crc != buf[12])
        {
            std::cerr << "[Driver] NAV CRC mismatch! expected="
                      << (int)crc << " got=" << (int)buf[12] << std::endl;
            return -1;
        }

        Bint32_Union vx_u, vy_u, wz_u;
        memcpy(vx_u.U8_Buff, &buf[0], 4);
        memcpy(vy_u.U8_Buff, &buf[4], 4);
        memcpy(wz_u.U8_Buff, &buf[8], 4);

        if (_nav_callback)
            _nav_callback(vx_u.Float, -vy_u.Float, wz_u.Float);

        return 0;
    }
    // 后续新增 parse_xxx() 在这里添加

    // ========== 接收主循环 ==========

    void recv_loop()
    {
        while (_running)
        {
            unsigned char header;
            if (recvdata(header, 100) != 0)
                continue;

            switch (header)
            {
            case 0x11:
                parse_nav_data();
                break;
            // 后续新增 case 0xXX 在这里添加
            default:
                std::cerr << "[Driver] Unknown header: 0x"
                          << std::hex << (int)header << std::dec << std::endl;
                break;
            }
        }
    }

public:
    Driver(const std::string &port_name, BaudRate bps)
        : _port_name(port_name), _bps(bps) {}

    ~Driver() { close(); }

    // ========== 串口开关 ==========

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

    void close()
    {
        _running = false;
        if (_recv_thread.joinable())
            _recv_thread.join();
        if (_serial_port != nullptr)
        {
            _serial_port->Close();
            _serial_port = nullptr;
            isOpen = false;
        }
    }

    // ========== 启动接收 ==========

    void start_recv(NavDataCallback nav_cb)
    {
        _nav_callback = nav_cb;
        _running = true;
        _recv_thread = std::thread(&Driver::recv_loop, this);
    }

    // ========== 发送接口 ==========

    void send_nav_data(float vx, float vy, float wz)
    {
        if (!isOpen)
        {
            std::cerr << "Serial port not open!" << std::endl;
            return;
        }

        Bint32_Union vy_union, vx_union, wz_union;
        vy_union.Float = -vy;
        vx_union.Float = vx;
        wz_union.Float = wz;

        std::vector<unsigned char> buf(14);
        buf[0] = 0x11;
        buf[1] = vx_union.U8_Buff[0];
        buf[2] = vx_union.U8_Buff[1];
        buf[3] = vx_union.U8_Buff[2];
        buf[4] = vx_union.U8_Buff[3];
        buf[5] = vy_union.U8_Buff[0];
        buf[6] = vy_union.U8_Buff[1];
        buf[7] = vy_union.U8_Buff[2];
        buf[8] = vy_union.U8_Buff[3];
        buf[9] = wz_union.U8_Buff[0];
        buf[10] = wz_union.U8_Buff[1];
        buf[11] = wz_union.U8_Buff[2];
        buf[12] = wz_union.U8_Buff[3];

        uint8_t crc = 0;
        for (size_t i = 0; i < buf.size() - 1; i++) //  跳过CRC位本身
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
        buf[13] = crc;
        send(buf);
    }
};