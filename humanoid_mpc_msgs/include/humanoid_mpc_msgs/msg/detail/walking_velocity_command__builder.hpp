// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from humanoid_mpc_msgs:msg/WalkingVelocityCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "humanoid_mpc_msgs/msg/walking_velocity_command.hpp"


#ifndef HUMANOID_MPC_MSGS__MSG__DETAIL__WALKING_VELOCITY_COMMAND__BUILDER_HPP_
#define HUMANOID_MPC_MSGS__MSG__DETAIL__WALKING_VELOCITY_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "humanoid_mpc_msgs/msg/detail/walking_velocity_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace humanoid_mpc_msgs
{

namespace msg
{

namespace builder
{

class Init_WalkingVelocityCommand_angular_velocity_z
{
public:
  explicit Init_WalkingVelocityCommand_angular_velocity_z(::humanoid_mpc_msgs::msg::WalkingVelocityCommand & msg)
  : msg_(msg)
  {}
  ::humanoid_mpc_msgs::msg::WalkingVelocityCommand angular_velocity_z(::humanoid_mpc_msgs::msg::WalkingVelocityCommand::_angular_velocity_z_type arg)
  {
    msg_.angular_velocity_z = std::move(arg);
    return std::move(msg_);
  }

private:
  ::humanoid_mpc_msgs::msg::WalkingVelocityCommand msg_;
};

class Init_WalkingVelocityCommand_desired_pelvis_height
{
public:
  explicit Init_WalkingVelocityCommand_desired_pelvis_height(::humanoid_mpc_msgs::msg::WalkingVelocityCommand & msg)
  : msg_(msg)
  {}
  Init_WalkingVelocityCommand_angular_velocity_z desired_pelvis_height(::humanoid_mpc_msgs::msg::WalkingVelocityCommand::_desired_pelvis_height_type arg)
  {
    msg_.desired_pelvis_height = std::move(arg);
    return Init_WalkingVelocityCommand_angular_velocity_z(msg_);
  }

private:
  ::humanoid_mpc_msgs::msg::WalkingVelocityCommand msg_;
};

class Init_WalkingVelocityCommand_linear_velocity_y
{
public:
  explicit Init_WalkingVelocityCommand_linear_velocity_y(::humanoid_mpc_msgs::msg::WalkingVelocityCommand & msg)
  : msg_(msg)
  {}
  Init_WalkingVelocityCommand_desired_pelvis_height linear_velocity_y(::humanoid_mpc_msgs::msg::WalkingVelocityCommand::_linear_velocity_y_type arg)
  {
    msg_.linear_velocity_y = std::move(arg);
    return Init_WalkingVelocityCommand_desired_pelvis_height(msg_);
  }

private:
  ::humanoid_mpc_msgs::msg::WalkingVelocityCommand msg_;
};

class Init_WalkingVelocityCommand_linear_velocity_x
{
public:
  Init_WalkingVelocityCommand_linear_velocity_x()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_WalkingVelocityCommand_linear_velocity_y linear_velocity_x(::humanoid_mpc_msgs::msg::WalkingVelocityCommand::_linear_velocity_x_type arg)
  {
    msg_.linear_velocity_x = std::move(arg);
    return Init_WalkingVelocityCommand_linear_velocity_y(msg_);
  }

private:
  ::humanoid_mpc_msgs::msg::WalkingVelocityCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::humanoid_mpc_msgs::msg::WalkingVelocityCommand>()
{
  return humanoid_mpc_msgs::msg::builder::Init_WalkingVelocityCommand_linear_velocity_x();
}

}  // namespace humanoid_mpc_msgs

#endif  // HUMANOID_MPC_MSGS__MSG__DETAIL__WALKING_VELOCITY_COMMAND__BUILDER_HPP_
