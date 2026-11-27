// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from auv_nav_msgs:msg/ManipulatorState.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__STRUCT_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__auv_nav_msgs__msg__ManipulatorState __attribute__((deprecated))
#else
# define DEPRECATED__auv_nav_msgs__msg__ManipulatorState __declspec(deprecated)
#endif

namespace auv_nav_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ManipulatorState_
{
  using Type = ManipulatorState_<ContainerAllocator>;

  explicit ManipulatorState_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->extension = 0.0;
      this->extension_command = 0.0;
      this->finger_command = 0.0;
      this->fingers_closed = false;
      this->fingers_open = false;
      this->ball_present = false;
      this->visual_possession = false;
      this->visual_check_available = false;
      this->stalled = false;
      this->state = "";
      this->last_event = "";
    }
  }

  explicit ManipulatorState_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    state(_alloc),
    last_event(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->extension = 0.0;
      this->extension_command = 0.0;
      this->finger_command = 0.0;
      this->fingers_closed = false;
      this->fingers_open = false;
      this->ball_present = false;
      this->visual_possession = false;
      this->visual_check_available = false;
      this->stalled = false;
      this->state = "";
      this->last_event = "";
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _extension_type =
    double;
  _extension_type extension;
  using _extension_command_type =
    double;
  _extension_command_type extension_command;
  using _finger_positions_type =
    std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>>;
  _finger_positions_type finger_positions;
  using _finger_command_type =
    double;
  _finger_command_type finger_command;
  using _fingers_closed_type =
    bool;
  _fingers_closed_type fingers_closed;
  using _fingers_open_type =
    bool;
  _fingers_open_type fingers_open;
  using _ball_present_type =
    bool;
  _ball_present_type ball_present;
  using _visual_possession_type =
    bool;
  _visual_possession_type visual_possession;
  using _visual_check_available_type =
    bool;
  _visual_check_available_type visual_check_available;
  using _stalled_type =
    bool;
  _stalled_type stalled;
  using _state_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _state_type state;
  using _last_event_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _last_event_type last_event;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__extension(
    const double & _arg)
  {
    this->extension = _arg;
    return *this;
  }
  Type & set__extension_command(
    const double & _arg)
  {
    this->extension_command = _arg;
    return *this;
  }
  Type & set__finger_positions(
    const std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>> & _arg)
  {
    this->finger_positions = _arg;
    return *this;
  }
  Type & set__finger_command(
    const double & _arg)
  {
    this->finger_command = _arg;
    return *this;
  }
  Type & set__fingers_closed(
    const bool & _arg)
  {
    this->fingers_closed = _arg;
    return *this;
  }
  Type & set__fingers_open(
    const bool & _arg)
  {
    this->fingers_open = _arg;
    return *this;
  }
  Type & set__ball_present(
    const bool & _arg)
  {
    this->ball_present = _arg;
    return *this;
  }
  Type & set__visual_possession(
    const bool & _arg)
  {
    this->visual_possession = _arg;
    return *this;
  }
  Type & set__visual_check_available(
    const bool & _arg)
  {
    this->visual_check_available = _arg;
    return *this;
  }
  Type & set__stalled(
    const bool & _arg)
  {
    this->stalled = _arg;
    return *this;
  }
  Type & set__state(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->state = _arg;
    return *this;
  }
  Type & set__last_event(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->last_event = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator> *;
  using ConstRawPtr =
    const auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__auv_nav_msgs__msg__ManipulatorState
    std::shared_ptr<auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__auv_nav_msgs__msg__ManipulatorState
    std::shared_ptr<auv_nav_msgs::msg::ManipulatorState_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ManipulatorState_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->extension != other.extension) {
      return false;
    }
    if (this->extension_command != other.extension_command) {
      return false;
    }
    if (this->finger_positions != other.finger_positions) {
      return false;
    }
    if (this->finger_command != other.finger_command) {
      return false;
    }
    if (this->fingers_closed != other.fingers_closed) {
      return false;
    }
    if (this->fingers_open != other.fingers_open) {
      return false;
    }
    if (this->ball_present != other.ball_present) {
      return false;
    }
    if (this->visual_possession != other.visual_possession) {
      return false;
    }
    if (this->visual_check_available != other.visual_check_available) {
      return false;
    }
    if (this->stalled != other.stalled) {
      return false;
    }
    if (this->state != other.state) {
      return false;
    }
    if (this->last_event != other.last_event) {
      return false;
    }
    return true;
  }
  bool operator!=(const ManipulatorState_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ManipulatorState_

// alias to use template instance with default allocator
using ManipulatorState =
  auv_nav_msgs::msg::ManipulatorState_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__STRUCT_HPP_
