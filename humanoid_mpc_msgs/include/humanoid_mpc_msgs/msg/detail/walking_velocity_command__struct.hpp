// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from humanoid_mpc_msgs:msg/WalkingVelocityCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "humanoid_mpc_msgs/msg/walking_velocity_command.hpp"


#ifndef HUMANOID_MPC_MSGS__MSG__DETAIL__WALKING_VELOCITY_COMMAND__STRUCT_HPP_
#define HUMANOID_MPC_MSGS__MSG__DETAIL__WALKING_VELOCITY_COMMAND__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__humanoid_mpc_msgs__msg__WalkingVelocityCommand __attribute__((deprecated))
#else
# define DEPRECATED__humanoid_mpc_msgs__msg__WalkingVelocityCommand __declspec(deprecated)
#endif

namespace humanoid_mpc_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct WalkingVelocityCommand_
{
  using Type = WalkingVelocityCommand_<ContainerAllocator>;

  explicit WalkingVelocityCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->linear_velocity_x = 0.0;
      this->linear_velocity_y = 0.0;
      this->desired_pelvis_height = 0.0;
      this->angular_velocity_z = 0.0;
    }
  }

  explicit WalkingVelocityCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->linear_velocity_x = 0.0;
      this->linear_velocity_y = 0.0;
      this->desired_pelvis_height = 0.0;
      this->angular_velocity_z = 0.0;
    }
  }

  // field types and members
  using _linear_velocity_x_type =
    double;
  _linear_velocity_x_type linear_velocity_x;
  using _linear_velocity_y_type =
    double;
  _linear_velocity_y_type linear_velocity_y;
  using _desired_pelvis_height_type =
    double;
  _desired_pelvis_height_type desired_pelvis_height;
  using _angular_velocity_z_type =
    double;
  _angular_velocity_z_type angular_velocity_z;

  // setters for named parameter idiom
  Type & set__linear_velocity_x(
    const double & _arg)
  {
    this->linear_velocity_x = _arg;
    return *this;
  }
  Type & set__linear_velocity_y(
    const double & _arg)
  {
    this->linear_velocity_y = _arg;
    return *this;
  }
  Type & set__desired_pelvis_height(
    const double & _arg)
  {
    this->desired_pelvis_height = _arg;
    return *this;
  }
  Type & set__angular_velocity_z(
    const double & _arg)
  {
    this->angular_velocity_z = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__humanoid_mpc_msgs__msg__WalkingVelocityCommand
    std::shared_ptr<humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__humanoid_mpc_msgs__msg__WalkingVelocityCommand
    std::shared_ptr<humanoid_mpc_msgs::msg::WalkingVelocityCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const WalkingVelocityCommand_ & other) const
  {
    if (this->linear_velocity_x != other.linear_velocity_x) {
      return false;
    }
    if (this->linear_velocity_y != other.linear_velocity_y) {
      return false;
    }
    if (this->desired_pelvis_height != other.desired_pelvis_height) {
      return false;
    }
    if (this->angular_velocity_z != other.angular_velocity_z) {
      return false;
    }
    return true;
  }
  bool operator!=(const WalkingVelocityCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct WalkingVelocityCommand_

// alias to use template instance with default allocator
using WalkingVelocityCommand =
  humanoid_mpc_msgs::msg::WalkingVelocityCommand_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace humanoid_mpc_msgs

#endif  // HUMANOID_MPC_MSGS__MSG__DETAIL__WALKING_VELOCITY_COMMAND__STRUCT_HPP_
