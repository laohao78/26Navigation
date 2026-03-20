#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/u_int16.hpp"
#include "uart.hpp"
#include <memory>
#include <limits>
#include <mutex>
#include <thread>
#include <atomic>

class RMSerialDriver : public rclcpp::Node
{
public:
    RMSerialDriver()
        : Node("rm_serial_driver"),
          cmd_vx(0.0f), cmd_vy(0.0f), cmd_wz(0.0f),
          cmd_yaw(0.0f), cmd_pitch(0.0f), cmd_depth(0.0f),
          cmd_decision_wz(0.0f)
    {
        vx_limit_ = this->declare_parameter("vx_limit", 1.0f);
        vy_limit_ = this->declare_parameter("vy_limit", 1.0f);
        wz_limit_ = this->declare_parameter("wz_limit", 1.0f);
        // 超过此时间（秒）未收到新速度指令，则自动清零；0 表示禁用
        cmd_vel_timeout_ = this->declare_parameter("cmd_vel_timeout", 0.5);

        std::string port = this->declare_parameter<std::string>("port", "/dev/ttyACM0");

        // 初始化"上次收到速度指令"时间为当前时刻
        last_cmd_vel_time_ = this->now();
        last_wz_time_      = this->now(); 
        // 初始化串口
        driver_ = std::make_shared<Driver>(port, BaudRate::BAUD_115200);
        if (driver_->open() != 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open serial port!");
        } else {
            RCLCPP_INFO(this->get_logger(), "Serial port opened successfully.");
        }

        // 订阅底盘速度
        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            std::bind(&RMSerialDriver::cmdVelCallback, this, std::placeholders::_1));

        // 订阅云台位姿指令: data = [yaw, pitch, depth]
        gimbal_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/cmd_gimbal", 10,
            std::bind(&RMSerialDriver::gimbalCmdCallback, this, std::placeholders::_1));

        // 订阅控制标志位
        flags_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
            "/cmd_control_flags", 10,
            std::bind(&RMSerialDriver::flagsCallback, this, std::placeholders::_1));

        // 订阅 wz 覆盖
        wz_sub_ = this->create_subscription<std_msgs::msg::Float32>(
            "/cmd_vel_wz", 10,
            std::bind(&RMSerialDriver::wz_CmdCallback, this, std::placeholders::_1));

        // 发布下位机反馈数据
        pub_gimbal_state_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("feedback_gimbal_state", 10);
        pub_game_progress_ = this->create_publisher<std_msgs::msg::UInt8>("feedback_game_progress", 10);
        pub_remain_time_   = this->create_publisher<std_msgs::msg::UInt16>("feedback_stage_remain_time", 10);
        pub_ally_hp_       = this->create_publisher<std_msgs::msg::UInt16>("feedback_ally_7_hp", 10);

        recv_running_ = true;
        recv_thread_ = std::thread(&RMSerialDriver::recvLoop, this);

        // 发送定时器 20ms（50Hz）
        tx_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&RMSerialDriver::sendSerialData, this));
    }

    ~RMSerialDriver()
    {
        // ★ 关闭前发送一帧零速，确保下位机停止运动
        if (driver_) {
            Control_Flag_t zero_flag{};
            zero_flag.all_flags = 0;
            RCLCPP_INFO(this->get_logger(), "[Shutdown] Sending zero velocity before closing.");
            driver_->nav_data(0.f, 0.f, 0.f, cmd_yaw, cmd_pitch, cmd_depth, zero_flag);
        }

        recv_running_ = false;
        if (recv_thread_.joinable()) recv_thread_.join();
        if (driver_) driver_->close();
    }

private:
    // -------- 订阅回调 --------

    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        cmd_vx = std::clamp(static_cast<float>(msg->linear.x),  -vx_limit_, vx_limit_);
        cmd_vy = std::clamp(static_cast<float>(msg->linear.y),  -vy_limit_, vy_limit_);
        cmd_wz = std::clamp(static_cast<float>(msg->angular.z), -wz_limit_, wz_limit_);
        // ★ 更新最后收到速度指令的时间
        last_cmd_vel_time_ = this->now();
        RCLCPP_DEBUG(this->get_logger(),
            "[cmd_vel] vx=%.3f  vy=%.3f  wz=%.3f", cmd_vx, cmd_vy, cmd_wz);
    }

    // /cmd_gimbal: Float32MultiArray, data=[yaw, pitch, depth]
    void gimbalCmdCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        if (msg->data.size() < 3) {
            RCLCPP_WARN(this->get_logger(),
                "[cmd_gimbal] 需要3个元素 [yaw, pitch, depth]，实际收到 %zu 个", msg->data.size());
            return;
        }
        std::lock_guard<std::mutex> lk(mutex_);
        cmd_yaw   = msg->data[0];
        cmd_pitch = msg->data[1];
        cmd_depth = msg->data[2];
        RCLCPP_DEBUG(this->get_logger(),
            "[cmd_gimbal] yaw=%.3f  pitch=%.3f  depth=%.3f", cmd_yaw, cmd_pitch, cmd_depth);
    }

    // /cmd_control_flags: UInt8 → Control_Flag_t.all_flags
    void flagsCallback(const std_msgs::msg::UInt8::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        control_flag_.all_flags = msg->data;
        RCLCPP_DEBUG(this->get_logger(),
            "[flags] 0x%02X  auto_aim=%d  auto_shoot=%d  exit_aim=%d  exit_shoot=%d",
            control_flag_.all_flags,
            control_flag_.bits.auto_aim,
            control_flag_.bits.auto_shoot,
            control_flag_.bits.exit_auto_aim,
            control_flag_.bits.exit_auto_shoot);
    }

    // 外部 wz 覆盖回调
    void wz_CmdCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        cmd_decision_wz = std::clamp(msg->data, -wz_limit_, wz_limit_);
        last_wz_time_ = this->now();   // ★ 新增
        RCLCPP_DEBUG(this->get_logger(), "[cmd_decision_wz] wz=%.3f (override)", cmd_decision_wz);
    }

    // -------- 发送定时器（50Hz）--------
    void sendSerialData()
    {
        if (!driver_) return;
        std::lock_guard<std::mutex> data_lk(mutex_);

        if (cmd_vel_timeout_ > 0.0) {
            double dt_vel = (this->now() - last_cmd_vel_time_).seconds();
            if (dt_vel > cmd_vel_timeout_) {
                if (cmd_vx != 0.f || cmd_vy != 0.f)
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                        "[Timeout] No /cmd_vel for %.2f s, zeroing vx/vy.", dt_vel);
                cmd_vx = 0.f;
                cmd_vy = 0.f;
                cmd_wz = 0.f;
            }

            double dt_wz = (this->now() - last_wz_time_).seconds();
            if (dt_wz > cmd_vel_timeout_) {
                if (cmd_decision_wz != 0.f)
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                        "[Timeout] No /cmd_vel_wz for %.2f s, zeroing wz.", dt_wz);
                cmd_decision_wz = 0.f;
            }
        }

        driver_->nav_data(cmd_vx, cmd_vy, cmd_decision_wz,
                        cmd_yaw, cmd_pitch, cmd_depth,
                        control_flag_);
    }
    void recvLoop()
    {
        while (recv_running_) {
            float    pitch = 0.f, yaw = 0.f, depth = 0.f;
            uint8_t  game_progress     = 0;
            uint16_t stage_remain_time = 0;
            uint16_t ally_7_hp         = 0;

            int ret = driver_->recv_nav_data(
                pitch, yaw, depth,
                game_progress, stage_remain_time, ally_7_hp,
                50 /* ms timeout */);

            if (ret == 0) {
                RCLCPP_INFO(this->get_logger(),
                    "\033[35m[RX] pitch=%.3f  yaw=%.3f  depth=%.3f  |  "
                    "game_progress=%u  remain_time=%u s  ally_7_hp=%u\033[0m",
                    pitch, yaw, depth,
                    game_progress, stage_remain_time, ally_7_hp);

                // 发布云台反馈 [pitch, yaw, depth]
                std_msgs::msg::Float32MultiArray gimbal_msg;
                gimbal_msg.data = {pitch, yaw, depth};
                pub_gimbal_state_->publish(gimbal_msg);

                std_msgs::msg::UInt8 gp_msg;
                gp_msg.data = game_progress;
                pub_game_progress_->publish(gp_msg);

                std_msgs::msg::UInt16 rt_msg;
                rt_msg.data = stage_remain_time;
                pub_remain_time_->publish(rt_msg);

                std_msgs::msg::UInt16 hp_msg;
                hp_msg.data = ally_7_hp;
                pub_ally_hp_->publish(hp_msg);

            } else if (ret == -2) {
                // 超时，继续循环
            } else if (ret == -3) {
                static int crc_warn_cnt = 0;
                if (++crc_warn_cnt % 20 == 1) {
                    RCLCPP_WARN(this->get_logger(), "[RX] CRC 校验失败，丢弃本帧");
                }
            } else {
                static int err_cnt = 0;
                if (++err_cnt % 20 == 1) {
                    RCLCPP_ERROR(this->get_logger(), "[RX] 接收错误，code=%d", ret);
                }
            }
        }
    }

    // -------- 成员变量 --------
    std::shared_ptr<Driver> driver_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr         cmd_vel_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr  gimbal_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr              flags_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr            wz_sub_;

    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_gimbal_state_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr             pub_game_progress_;
    rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr            pub_remain_time_;
    rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr            pub_ally_hp_;

    std::thread       recv_thread_;
    std::atomic<bool> recv_running_{false};
    rclcpp::TimerBase::SharedPtr tx_timer_;

    std::mutex     mutex_;
    float          cmd_vx, cmd_vy, cmd_wz, cmd_decision_wz;
    float          cmd_yaw, cmd_pitch, cmd_depth;
    Control_Flag_t control_flag_{};

    float  vx_limit_;
    float  vy_limit_;
    float  wz_limit_;
    double cmd_vel_timeout_;          // ★ 新增：速度超时阈值（秒）
    rclcpp::Time last_cmd_vel_time_;  // ★ 新增：上次收到速度指令的时间
    rclcpp::Time last_wz_time_;      // ★ 新增
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RMSerialDriver>());
    rclcpp::shutdown();
    return 0;
}