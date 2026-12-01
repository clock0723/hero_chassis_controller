// Copyright 2026 clock0723
#include "ros_package_template/hero_chassis_controller.hpp"

#include <algorithm>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>

namespace hero_chassis_controller
{
namespace
{
// 把 value 卡在 [-range, range] 之间
double limit(double value, double range)
{
  return std::max(-range, std::min(range, value));
}
}  // namespace

// 读参数、拿关节句柄、初始化 PID 和话题
bool HeroChassisController::init(hardware_interface::EffortJointInterface* effort_joint_interface,
                                 ros::NodeHandle& /*root_nh*/, ros::NodeHandle& controller_nh)
{
  // 读取底盘几何和限幅参数
  double wheel_r = 0.07625;
  double half_distance_x = 0.4;
  double half_distance_y = 0.4;
  controller_nh.param("wheel_r", wheel_r, wheel_r);
  controller_nh.param("half_distance_x", half_distance_x, half_distance_x);
  controller_nh.param("half_distance_y", half_distance_y, half_distance_y);
  controller_nh.param("use_global_velocity", global_cmd_, false);
  controller_nh.param("global_frame", frame_, frame_);
  controller_nh.param("cmd_vel_timeout", cmd_vel_timeout_, cmd_vel_timeout_);
  controller_nh.param("acceleration_limit", acceleration_limit_, acceleration_limit_);
  controller_nh.param("effort_limit", effort_limit_, effort_limit_);
  controller_nh.param("power_limit", power_limit_, power_limit_);
  algorithm_.setWheelData(wheel_r, half_distance_x, half_distance_y);

  // 拿到四个轮子的关节句柄
  left_front_joint_ = effort_joint_interface->getHandle("left_front_wheel_joint");
  right_front_joint_ = effort_joint_interface->getHandle("right_front_wheel_joint");
  left_back_joint_ = effort_joint_interface->getHandle("left_back_wheel_joint");
  right_back_joint_ = effort_joint_interface->getHandle("right_back_wheel_joint");

  // 每个轮子一个 PID，参数在各自的子命名空间下
  ros::NodeHandle left_front_pid_node(controller_nh, "left_front_wheel_joint_pid");
  ros::NodeHandle right_front_pid_node(controller_nh, "right_front_wheel_joint_pid");
  ros::NodeHandle left_back_pid_node(controller_nh, "left_back_wheel_joint_pid");
  ros::NodeHandle right_back_pid_node(controller_nh, "right_back_wheel_joint_pid");
  left_front_pid_.init(left_front_pid_node);
  right_front_pid_.init(right_front_pid_node);
  left_back_pid_.init(left_back_pid_node);
  right_back_pid_.init(right_back_pid_node);

  // 速度指令订阅和里程计发布
  cmd_vel_subscriber_ =
      controller_nh.subscribe("/cmd_vel", 1, &HeroChassisController::cmdVelCallback, this);
  odom_publisher_ = controller_nh.advertise<nav_msgs::Odometry>("/odom", 50);
  cmd_vel_buffer_.writeFromNonRT(geometry_msgs::Twist());

  // 每个轮子的目标转速和实际转速话题，方便用 rqt_plot 看曲线
  target_left_front_wheel_velocity_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_velocity/target/left_front", 1));
  target_right_front_wheel_velocity_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_velocity/target/right_front", 1));
  target_left_back_wheel_velocity_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_velocity/target/left_back", 1));
  target_right_back_wheel_velocity_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_velocity/target/right_back", 1));
  current_left_front_wheel_velocity_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_velocity/current/left_front", 1));
  current_right_front_wheel_velocity_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_velocity/current/right_front", 1));
  current_left_back_wheel_velocity_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_velocity/current/left_back", 1));
  current_right_back_wheel_velocity_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_velocity/current/right_back", 1));
  left_front_wheel_power_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_power/left_front", 1));
  right_front_wheel_power_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_power/right_front", 1));
  left_back_wheel_power_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_power/left_back", 1));
  right_back_wheel_power_publisher_.reset(
      new realtime_tools::RealtimePublisher<std_msgs::Float64>(controller_nh, "wheel_power/right_back", 1));

  // 动态参数：rqt_reconfigure 里改截止频率，控制周期内直接生效
  reconfigure_server_.reset(new dynamic_reconfigure::Server<HeroChassisControllerConfig>(controller_nh));
  reconfigure_server_->setCallback([this](HeroChassisControllerConfig& config, uint32_t) {
    cutoff_frequency_.store(config.cutoff_frequency);
  });

  return true;
}

// 控制器启动时清掉历史状态
void HeroChassisController::starting(const ros::Time& /*time*/)
{
  left_front_pid_.reset();
  right_front_pid_.reset();
  left_back_pid_.reset();
  right_back_pid_.reset();
  pose_ = {0.0, 0.0, 0.0};
  last_cmd_seconds_ = 0.0;
  last_target_ = {0.0, 0.0, 0.0, 0.0};
}

// 每个控制周期跑一次：读指令、算目标、跑 PID、下发力矩
void HeroChassisController::update(const ros::Time& time, const ros::Duration& period)
{
  const geometry_msgs::Twist cmd = readCommand(time);
  const WheelVelocity target = computeWheelTarget(cmd, period.toSec());
  const WheelVelocity current = readWheelVelocity(period.toSec());
  const WheelVelocity error = algorithm_.calculateVelocityError(target, current);

  publishWheelStates(target, current);
  publishOdometry(time, current, period.toSec());
  controlWheels(error, current, period);
}

// 从缓冲区取 /cmd_vel，太久没更新就当停车
geometry_msgs::Twist HeroChassisController::readCommand(const ros::Time& time)
{
  geometry_msgs::Twist cmd = *cmd_vel_buffer_.readFromRT();
  if (time.toSec() - last_cmd_seconds_.load() > cmd_vel_timeout_)
    cmd = geometry_msgs::Twist();
  return cmd;
}

// 底盘速度换成轮速，再限制每个周期最多变多少
WheelVelocity HeroChassisController::computeWheelTarget(const geometry_msgs::Twist& cmd, double period)
{
  ChassisVelocity chassis_velocity;
  chassis_velocity.velocity_x = cmd.linear.x;
  chassis_velocity.velocity_y = cmd.linear.y;
  chassis_velocity.yaw_rate = cmd.angular.z;
  const WheelVelocity target = algorithm_.calculateWheelVelocities(chassis_velocity);
  return limitTargetAcceleration(target, period);
}

// 读四个轮子的实际转速，并按截止频率做低通滤波
WheelVelocity HeroChassisController::readWheelVelocity(double period)
{
  WheelVelocity current;
  current.left_front = left_front_joint_.getVelocity();
  current.right_front = right_front_joint_.getVelocity();
  current.left_back = left_back_joint_.getVelocity();
  current.right_back = right_back_joint_.getVelocity();
  return algorithm_.filterWheelVelocity(current, cutoff_frequency_.load(), period);
}

// 把四个轮子的目标和实际转速发到话题上
void HeroChassisController::publishWheelStates(const WheelVelocity& target, const WheelVelocity& current)
{
  algorithm_.publishWheelVelocity(*target_left_front_wheel_velocity_publisher_,
                                  *current_left_front_wheel_velocity_publisher_, target.left_front, current.left_front);
  algorithm_.publishWheelVelocity(*target_right_front_wheel_velocity_publisher_,
                                  *current_right_front_wheel_velocity_publisher_, target.right_front,
                                  current.right_front);
  algorithm_.publishWheelVelocity(*target_left_back_wheel_velocity_publisher_,
                                  *current_left_back_wheel_velocity_publisher_, target.left_back, current.left_back);
  algorithm_.publishWheelVelocity(*target_right_back_wheel_velocity_publisher_,
                                  *current_right_back_wheel_velocity_publisher_, target.right_back, current.right_back);
}

// 轮速换成底盘速度，积分出位姿，再发布里程计和 tf
void HeroChassisController::publishOdometry(const ros::Time& time, const WheelVelocity& current, double period)
{
  const ChassisVelocity velocity = algorithm_.calculateChassisVelocity(current);
  pose_ = algorithm_.calculateOdometry(velocity, pose_, period);

  geometry_msgs::Quaternion orientation;
  orientation.x = 0.0;
  orientation.y = 0.0;
  orientation.z = std::sin(pose_.yaw / 2.0);
  orientation.w = std::cos(pose_.yaw / 2.0);

  nav_msgs::Odometry odom;
  odom.header.stamp = time;
  odom.header.frame_id = "odom";
  odom.child_frame_id = "base_link";
  odom.pose.pose.position.x = pose_.x;
  odom.pose.pose.position.y = pose_.y;
  odom.pose.pose.orientation = orientation;
  odom.twist.twist.linear.x = velocity.velocity_x;
  odom.twist.twist.linear.y = velocity.velocity_y;
  odom.twist.twist.angular.z = velocity.yaw_rate;
  odom_publisher_.publish(odom);

  tf::Transform transform;
  transform.setOrigin(tf::Vector3(pose_.x, pose_.y, 0.0));
  tf::Quaternion rotation;
  rotation.setRPY(0.0, 0.0, pose_.yaw);
  transform.setRotation(rotation);
  tf_broadcaster_.sendTransform(tf::StampedTransform(transform, time, "odom", "base_link"));
}

// 四个轮子各跑一遍 PID，再依次做力矩限幅、功率限制、发功率、下发力矩
void HeroChassisController::controlWheels(const WheelVelocity& error, const WheelVelocity& current,
                                          const ros::Duration& period)
{
  controlWheel(left_front_pid_, left_front_joint_, *left_front_wheel_power_publisher_, error.left_front,
               current.left_front, period);
  controlWheel(right_front_pid_, right_front_joint_, *right_front_wheel_power_publisher_, error.right_front,
               current.right_front, period);
  controlWheel(left_back_pid_, left_back_joint_, *left_back_wheel_power_publisher_, error.left_back, current.left_back,
               period);
  controlWheel(right_back_pid_, right_back_joint_, *right_back_wheel_power_publisher_, error.right_back,
               current.right_back, period);
}

// 一个轮子：算力矩、限幅、算功率发话题、下发力矩
void HeroChassisController::controlWheel(control_toolbox::Pid& pid, hardware_interface::JointHandle& joint,
                                         realtime_tools::RealtimePublisher<std_msgs::Float64>& power_publisher,
                                         double error, double speed, const ros::Duration& period)
{
  double effort = limit(pid.computeCommand(error, period), effort_limit_);
  effort = algorithm_.limitPower(effort, speed, power_limit_);
  const double power = effort * speed;

  algorithm_.publishWheelPower(power_publisher, power);
  joint.setCommand(effort);
}

// 限制目标轮速每个周期最多变多少，避免突然加速
WheelVelocity HeroChassisController::limitTargetAcceleration(const WheelVelocity& target, double period)
{
  const double max_change = acceleration_limit_ * period;
  WheelVelocity limited;
  limited.left_front = last_target_.left_front + limit(target.left_front - last_target_.left_front, max_change);
  limited.right_front = last_target_.right_front + limit(target.right_front - last_target_.right_front, max_change);
  limited.left_back = last_target_.left_back + limit(target.left_back - last_target_.left_back, max_change);
  limited.right_back = last_target_.right_back + limit(target.right_back - last_target_.right_back, max_change);
  last_target_ = limited;
  return limited;
}

// 控制器停止时把力矩清零
void HeroChassisController::stopping(const ros::Time& /*time*/)
{
  left_front_joint_.setCommand(0.0);
  right_front_joint_.setCommand(0.0);
  left_back_joint_.setCommand(0.0);
  right_back_joint_.setCommand(0.0);
}

// 收到 /cmd_vel 后换算到 base_link 并存进缓冲区
void HeroChassisController::cmdVelCallback(const geometry_msgs::Twist& msg)
{
  geometry_msgs::Twist cmd = msg;

  if (global_cmd_)
  {
    const tf::Stamped<tf::Vector3> linear(tf::Vector3(msg.linear.x, msg.linear.y, msg.linear.z), ros::Time(0), frame_);
    const tf::Stamped<tf::Vector3> angular(tf::Vector3(msg.angular.x, msg.angular.y, msg.angular.z), ros::Time(0),
                                           frame_);
    tf::Stamped<tf::Vector3> base_linear;
    tf::Stamped<tf::Vector3> base_angular;

    try
    {
      tf_listener_.transformVector("base_link", linear, base_linear);
      tf_listener_.transformVector("base_link", angular, base_angular);
    }
    catch (const tf::TransformException&)
    {
      cmd_vel_buffer_.writeFromNonRT(geometry_msgs::Twist());
      return;
    }

    cmd.linear.x = base_linear.x();
    cmd.linear.y = base_linear.y();
    cmd.linear.z = base_linear.z();
    cmd.angular.x = base_angular.x();
    cmd.angular.y = base_angular.y();
    cmd.angular.z = base_angular.z();
  }

  cmd_vel_buffer_.writeFromNonRT(cmd);
  last_cmd_seconds_ = ros::Time::now().toSec();
}

}  // namespace hero_chassis_controller

PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::HeroChassisController, controller_interface::ControllerBase)
