// Copyright 2026 clock0723
#include "hero_chassis_controller/algorithm.hpp"

#include <cmath>

namespace hero_chassis_controller
{
/*!
 * 存下轮子半径和底盘半长、半宽。
 */
void Algorithm::setWheelData(double wheel_r, double half_distance_x, double half_distance_y)
{
  wheel_r_ = wheel_r;
  half_distance_x_ = half_distance_x;
  half_distance_y_ = half_distance_y;
}

/*!
 * 逆运动学：底盘速度换成四个轮子的目标转速。
 */
WheelVelocity Algorithm::calculateWheelVelocities(const ChassisVelocity& chassis_velocity) const
{
  const double turn_radius = (half_distance_x_ + half_distance_y_) / 2.0;
  const double vx = chassis_velocity.velocity_x;
  const double vy = chassis_velocity.velocity_y;
  const double wz = chassis_velocity.yaw_rate;

  WheelVelocity wheel_velocity;
  wheel_velocity.left_front = (vx - vy - turn_radius * wz) / wheel_r_;
  wheel_velocity.right_front = (vx + vy + turn_radius * wz) / wheel_r_;
  wheel_velocity.left_back = (vx + vy - turn_radius * wz) / wheel_r_;
  wheel_velocity.right_back = (vx - vy + turn_radius * wz) / wheel_r_;
  return wheel_velocity;
}

/*!
 * 正运动学：四轮转速换回底盘速度。
 */
ChassisVelocity Algorithm::calculateChassisVelocity(const WheelVelocity& wheel_velocities) const
{
  const double turn_radius = (half_distance_x_ + half_distance_y_) / 2.0;
  const double lf = wheel_velocities.left_front;
  const double rf = wheel_velocities.right_front;
  const double lb = wheel_velocities.left_back;
  const double rb = wheel_velocities.right_back;

  ChassisVelocity chassis_velocity;
  chassis_velocity.velocity_x = wheel_r_ * (lf + rf + lb + rb) / 4.0;
  chassis_velocity.velocity_y = wheel_r_ * (-lf + rf + lb - rb) / 4.0;
  chassis_velocity.yaw_rate = wheel_r_ * (-lf + rf - lb + rb) / (4.0 * turn_radius);
  return chassis_velocity;
}

/*!
 * 用一阶积分把速度累加成位姿。
 */
ChassisPose Algorithm::calculateOdometry(const ChassisVelocity& velocity, const ChassisPose& pose,
                                         double dt) const
{
  const double forward = velocity.velocity_x * dt;
  const double side = velocity.velocity_y * dt;
  ChassisPose next_pose;
  next_pose.x = pose.x + forward * std::cos(pose.yaw) - side * std::sin(pose.yaw);
  next_pose.y = pose.y + forward * std::sin(pose.yaw) + side * std::cos(pose.yaw);
  next_pose.yaw = pose.yaw + velocity.yaw_rate * dt;
  return next_pose;
}

/*!
 * 目标转速减实际转速，得到每个轮子的 PID 输入。
 */
WheelVelocity Algorithm::calculateVelocityError(const WheelVelocity& target_velocity,
                                                const WheelVelocity& current_velocity) const
{
  WheelVelocity error;
  error.left_front = target_velocity.left_front - current_velocity.left_front;
  error.right_front = target_velocity.right_front - current_velocity.right_front;
  error.left_back = target_velocity.left_back - current_velocity.left_back;
  error.right_back = target_velocity.right_back - current_velocity.right_back;
  return error;
}

/*!
 * 单个轮子的功率限幅：力矩乘转速超过上限时按比例缩力矩。
 */
double Algorithm::limitPower(double effort, double speed, double power_limit) const
{
  const double power = std::fabs(effort * speed);
  if (power <= power_limit)
    return effort;
  return effort * power_limit / power;
}

/*!
 * 轮速一阶低通滤波，用来压掉编码器的毛刺。
 */
WheelVelocity Algorithm::filterWheelVelocity(const WheelVelocity& measured, double cutoff,
                                             double period)
{
  if (cutoff <= 0.0)
    return measured;

  const double time_constant = 1.0 / (2.0 * M_PI * cutoff);
  const double weight = period / (time_constant + period);
  filtered_velocity_.left_front += weight * (measured.left_front - filtered_velocity_.left_front);
  filtered_velocity_.right_front +=
      weight * (measured.right_front - filtered_velocity_.right_front);
  filtered_velocity_.left_back += weight * (measured.left_back - filtered_velocity_.left_back);
  filtered_velocity_.right_back += weight * (measured.right_back - filtered_velocity_.right_back);
  return filtered_velocity_;
}

/*!
 * 把目标轮速和实际轮速发到两个话题上。
 */
void Algorithm::publishWheelVelocity(Float64Publisher& target_publisher,
                                     Float64Publisher& current_publisher, double target_velocity,
                                     double current_velocity) const
{
  if (target_publisher.trylock())
  {
    target_publisher.msg_.data = target_velocity;
    target_publisher.unlockAndPublish();
  }

  if (current_publisher.trylock())
  {
    current_publisher.msg_.data = current_velocity;
    current_publisher.unlockAndPublish();
  }
}

/*!
 * 把一个轮子的功率发到话题上，方便 rqt_plot 画曲线。
 */
void Algorithm::publishWheelPower(Float64Publisher& publisher, double power) const
{
  if (publisher.trylock())
  {
    publisher.msg_.data = power;
    publisher.unlockAndPublish();
  }
}

}  // namespace hero_chassis_controller
