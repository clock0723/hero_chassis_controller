// Copyright 2026 clock0723
#pragma once

#include <realtime_tools/realtime_publisher.h>
#include <std_msgs/Float64.h>

namespace hero_chassis_controller
{
//! 发一个 float64 话题的发布器，名字太长，起个短别名
using Float64Publisher = realtime_tools::RealtimePublisher<std_msgs::Float64>;

/*!
 * 底盘速度：x、y 方向线速度（m/s）和绕 z 轴角速度（rad/s）。
 */
struct ChassisVelocity
{
  double velocity_x;
  double velocity_y;
  double yaw_rate;
};

/*!
 * 底盘位姿：相对 odom 的坐标（m）和朝向角（rad）。
 */
struct ChassisPose
{
  double x;
  double y;
  double yaw;
};

/*!
 * 四个轮子的转速（rad/s），顺序是左前、右前、左后、右后。
 */
struct WheelVelocity
{
  double left_front;
  double right_front;
  double left_back;
  double right_back;
};

/*!
 * 算法类：只做运动学、滤波、限幅这些纯计算，不碰 ROS 和硬件。
 */
class Algorithm
{
 public:
  /*!
   * 存下轮子半径和底盘半长、半宽，后面所有换算都用它们。
   */
  void setWheelData(double wheel_r, double half_distance_x, double half_distance_y);

  /*!
   * 逆运动学：底盘速度换成四个轮子的目标转速。
   * @param chassis_velocity 底盘速度。
   * @return 四轮转速，单位 rad/s。
   */
  WheelVelocity calculateWheelVelocities(const ChassisVelocity& chassis_velocity) const;

  /*!
   * 正运动学：四轮转速换回底盘速度。
   * @param wheel_velocities 四轮转速。
   * @return 底盘速度。
   */
  ChassisVelocity calculateChassisVelocity(const WheelVelocity& wheel_velocities) const;

  /*!
   * 用一阶积分把速度累加成位姿。
   * @param velocity 当前底盘速度。
   * @param pose 上一周期的位姿。
   * @param dt 距离上一周期的时间，单位 s。
   * @return 新的位姿。
   */
  ChassisPose calculateOdometry(const ChassisVelocity& velocity, const ChassisPose& pose,
                                double dt) const;

  /*!
   * 目标转速减实际转速，得到每个轮子的 PID 输入。
   */
  WheelVelocity calculateVelocityError(const WheelVelocity& target_velocity,
                                       const WheelVelocity& current_velocity) const;

  /*!
   * 单个轮子的功率限幅：力矩乘转速超过上限时按比例缩力矩。
   * @param effort 力矩，单位 N·m。
   * @param speed 转速，单位 rad/s。
   * @param power_limit 允许的最大功率，单位 W。
   * @return 限幅后的力矩。
   */
  double limitPower(double effort, double speed, double power_limit) const;

  /*!
   * 轮速一阶低通滤波，用来压掉编码器的毛刺。
   * @param measured 本周期的原始轮速。
   * @param cutoff 截止频率（Hz），小于等于 0 表示不滤波。
   * @param period 控制周期，单位 s。
   * @return 滤波后的轮速。
   */
  WheelVelocity filterWheelVelocity(const WheelVelocity& measured, double cutoff, double period);

  /*!
   * 把目标轮速和实际轮速发到两个话题上。
   */
  void publishWheelVelocity(Float64Publisher& target_publisher, Float64Publisher& current_publisher,
                            double target_velocity, double current_velocity) const;

  /*!
   * 把一个轮子的功率发到话题上，方便 rqt_plot 画曲线。
   */
  void publishWheelPower(Float64Publisher& publisher, double power) const;

 private:
  double wheel_r_{0.07625};      //!< 轮子半径，单位 m
  double half_distance_x_{0.4};  //!< 底盘中心到轮心的纵向距离，单位 m
  double half_distance_y_{0.4};  //!< 底盘中心到轮心的横向距离，单位 m
  //! 上一周期的滤波结果，低通要靠它接着算
  WheelVelocity filtered_velocity_{0.0, 0.0, 0.0, 0.0};
};

}  // namespace hero_chassis_controller
