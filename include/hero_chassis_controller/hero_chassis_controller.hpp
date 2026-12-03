// Copyright 2026 clock0723
#pragma once

#include <control_toolbox/pid.h>
#include <controller_interface/controller.h>
#include <dynamic_reconfigure/server.h>
#include <geometry_msgs/Twist.h>
#include <hardware_interface/joint_command_interface.h>
#include <nav_msgs/Odometry.h>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <ros/node_handle.h>
#include <std_msgs/Float64.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_listener.h>

#include <atomic>
#include <memory>
#include <string>

#include <hero_chassis_controller/HeroChassisControllerConfig.h>

#include "hero_chassis_controller/algorithm.hpp"

namespace hero_chassis_controller
{
/*!
 * 底盘控制器：读 /cmd_vel，解算四轮目标转速，PID 出力矩。
 */
class HeroChassisController
  : public controller_interface::Controller<hardware_interface::EffortJointInterface>
{
 public:
  /*!
   * 默认构造。
   */
  HeroChassisController() = default;

  /*!
   * 默认析构。
   */
  ~HeroChassisController() override = default;

  /*!
   * 读参数、拿关节句柄、初始化 PID 和话题。
   * @return 初始化成功返回 true。
   */
  bool init(hardware_interface::EffortJointInterface* effort_joint_interface,
            ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh) override;
  void starting(const ros::Time& time) override;
  void update(const ros::Time& time, const ros::Duration& period) override;
  void stopping(const ros::Time& time) override;

 private:
  /*!
   * 收到 /cmd_vel 后换算到 base_link 并存进缓冲区。
   * @param msg 收到的速度指令。
   */
  void cmdVelCallback(const geometry_msgs::Twist& msg);

  /*!
   * 从缓冲区取速度指令，超过 cmd_vel_timeout 没更新就当停车。
   * @param time 本周期的时间。
   * @return 要执行的速度指令。
   */
  geometry_msgs::Twist readCommand(const ros::Time& time);

  /*!
   * 底盘速度换成四轮目标转速，再做加速度限幅。
   * @param cmd 速度指令。
   * @param period 控制周期，单位 s。
   * @return 限幅后的四轮目标转速。
   */
  WheelVelocity computeWheelTarget(const geometry_msgs::Twist& cmd, double period);

  /*!
   * 读四个轮子的实际转速，不做滤波，里程计要用原始值。
   * @return 四轮转速，单位 rad/s。
   */
  WheelVelocity readWheelVelocity();

  /*!
   * 把四轮的目标转速和实际转速发到话题上。
   * @param target 目标转速。
   * @param current 实际转速。
   */
  void publishWheelStates(const WheelVelocity& target, const WheelVelocity& current);

  /*!
   * 轮速换成底盘速度，积分出位姿，再发布里程计和 tf。
   * @param time 本周期的时间。
   * @param velocity 四轮实际转速。
   * @param period 控制周期，单位 s。
   */
  void publishOdometry(const ros::Time& time, const WheelVelocity& velocity, double period);

  /*!
   * 四个轮子各跑一遍 PID。
   * @param error 四轮转速误差。
   * @param current 四轮实际转速。
   * @param period 控制周期。
   */
  void controlWheels(const WheelVelocity& error, const WheelVelocity& current,
                     const ros::Duration& period);

  /*!
   * 单个轮子：算力矩、限幅、算功率发话题、下发力矩。
   * @param pid 这个轮子的 PID。
   * @param joint 这个轮子的关节句柄。
   * @param power_publisher 功率话题发布器。
   * @param error 转速误差。
   * @param speed 实际转速。
   * @param period 控制周期。
   */
  void controlWheel(control_toolbox::Pid& pid, hardware_interface::JointHandle& joint,
                    Float64Publisher& power_publisher, double error, double speed,
                    const ros::Duration& period);

  /*!
   * 限制目标轮速每个周期最多变多少，避免突然加速。
   * @param target 目标轮速。
   * @param period 控制周期，单位 s。
   * @return 限幅后的目标轮速。
   */
  WheelVelocity limitTargetAcceleration(const WheelVelocity& target, double period);

  hardware_interface::JointHandle left_front_joint_;
  hardware_interface::JointHandle right_front_joint_;
  hardware_interface::JointHandle left_back_joint_;
  hardware_interface::JointHandle right_back_joint_;

  control_toolbox::Pid left_front_pid_;
  control_toolbox::Pid right_front_pid_;
  control_toolbox::Pid left_back_pid_;
  control_toolbox::Pid right_back_pid_;

  //! /cmd_vel 订阅器
  ros::Subscriber cmd_vel_subscriber_;
  ros::Publisher odom_publisher_;
  tf::TransformBroadcaster tf_broadcaster_;
  tf::TransformListener tf_listener_;
  realtime_tools::RealtimeBuffer<geometry_msgs::Twist> cmd_vel_buffer_;
  std::atomic<double> last_cmd_seconds_{0.0};  //!< 上次收到指令的时间，用来判断超时
  //! 四轮目标转速话题
  std::unique_ptr<Float64Publisher> target_left_front_wheel_velocity_publisher_;
  std::unique_ptr<Float64Publisher> target_right_front_wheel_velocity_publisher_;
  std::unique_ptr<Float64Publisher> target_left_back_wheel_velocity_publisher_;
  std::unique_ptr<Float64Publisher> target_right_back_wheel_velocity_publisher_;
  //! 四轮实际转速话题
  std::unique_ptr<Float64Publisher> current_left_front_wheel_velocity_publisher_;
  std::unique_ptr<Float64Publisher> current_right_front_wheel_velocity_publisher_;
  std::unique_ptr<Float64Publisher> current_left_back_wheel_velocity_publisher_;
  std::unique_ptr<Float64Publisher> current_right_back_wheel_velocity_publisher_;
  //! 四轮功率话题
  std::unique_ptr<Float64Publisher> left_front_wheel_power_publisher_;
  std::unique_ptr<Float64Publisher> right_front_wheel_power_publisher_;
  std::unique_ptr<Float64Publisher> left_back_wheel_power_publisher_;
  std::unique_ptr<Float64Publisher> right_back_wheel_power_publisher_;
  //! 纯算法对象
  Algorithm algorithm_;
  bool global_cmd_{false};                 //!< 指令是否用全局坐标系表达
  std::string frame_{"odom"};              //!< 全局坐标系名字
  double cmd_vel_timeout_{0.5};            //!< 多久收不到指令就当停车，单位 s
  ChassisPose pose_{0.0, 0.0, 0.0};        //!< 积分出来的位姿
  WheelVelocity last_target_{0.0, 0.0, 0.0, 0.0};  //!< 上一周期的目标轮速，加速度限幅要用
  double acceleration_limit_{25.0};        //!< 目标轮速每周期最大变化量，单位 rad/s²
  double effort_limit_{5.0};               //!< 单个轮子的力矩上限，单位 N·m
  double power_limit_{80.0};               //!< 单个轮子的功率上限，单位 W
  std::atomic<double> cutoff_frequency_{0.0};  //!< rqt_reconfigure 改的滤波截止频率，单位 Hz
  std::shared_ptr<dynamic_reconfigure::Server<HeroChassisControllerConfig>> reconfigure_server_;
};

}  // namespace hero_chassis_controller
