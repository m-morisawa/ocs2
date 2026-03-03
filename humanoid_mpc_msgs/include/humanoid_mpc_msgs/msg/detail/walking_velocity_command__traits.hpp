// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from humanoid_mpc_msgs:msg/WalkingVelocityCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "humanoid_mpc_msgs/msg/walking_velocity_command.hpp"


#ifndef HUMANOID_MPC_MSGS__MSG__DETAIL__WALKING_VELOCITY_COMMAND__TRAITS_HPP_
#define HUMANOID_MPC_MSGS__MSG__DETAIL__WALKING_VELOCITY_COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "humanoid_mpc_msgs/msg/detail/walking_velocity_command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace humanoid_mpc_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const WalkingVelocityCommand & msg,
  std::ostream & out)
{
  out << "{";
  // member: linear_velocity_x
  {
    out << "linear_velocity_x: ";
    rosidl_generator_traits::value_to_yaml(msg.linear_velocity_x, out);
    out << ", ";
  }

  // member: linear_velocity_y
  {
    out << "linear_velocity_y: ";
    rosidl_generator_traits::value_to_yaml(msg.linear_velocity_y, out);
    out << ", ";
  }

  // member: desired_pelvis_height
  {
    out << "desired_pelvis_height: ";
    rosidl_generator_traits::value_to_yaml(msg.desired_pelvis_height, out);
    out << ", ";
  }

  // member: angular_velocity_z
  {
    out << "angular_velocity_z: ";
    rosidl_generator_traits::value_to_yaml(msg.angular_velocity_z, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const WalkingVelocityCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: linear_velocity_x
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "linear_velocity_x: ";
    rosidl_generator_traits::value_to_yaml(msg.linear_velocity_x, out);
    out << "\n";
  }

  // member: linear_velocity_y
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "linear_velocity_y: ";
    rosidl_generator_traits::value_to_yaml(msg.linear_velocity_y, out);
    out << "\n";
  }

  // member: desired_pelvis_height
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "desired_pelvis_height: ";
    rosidl_generator_traits::value_to_yaml(msg.desired_pelvis_height, out);
    out << "\n";
  }

  // member: angular_velocity_z
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "angular_velocity_z: ";
    rosidl_generator_traits::value_to_yaml(msg.angular_velocity_z, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const WalkingVelocityCommand & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace humanoid_mpc_msgs

namespace rosidl_generator_traits
{

[[deprecated("use humanoid_mpc_msgs::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const humanoid_mpc_msgs::msg::WalkingVelocityCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  humanoid_mpc_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use humanoid_mpc_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const humanoid_mpc_msgs::msg::WalkingVelocityCommand & msg)
{
  return humanoid_mpc_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<humanoid_mpc_msgs::msg::WalkingVelocityCommand>()
{
  return "humanoid_mpc_msgs::msg::WalkingVelocityCommand";
}

template<>
inline const char * name<humanoid_mpc_msgs::msg::WalkingVelocityCommand>()
{
  return "humanoid_mpc_msgs/msg/WalkingVelocityCommand";
}

template<>
struct has_fixed_size<humanoid_mpc_msgs::msg::WalkingVelocityCommand>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<humanoid_mpc_msgs::msg::WalkingVelocityCommand>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<humanoid_mpc_msgs::msg::WalkingVelocityCommand>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // HUMANOID_MPC_MSGS__MSG__DETAIL__WALKING_VELOCITY_COMMAND__TRAITS_HPP_
