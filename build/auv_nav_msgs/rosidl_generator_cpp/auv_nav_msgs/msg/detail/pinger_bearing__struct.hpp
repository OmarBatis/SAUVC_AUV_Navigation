// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from auv_nav_msgs:msg/PingerBearing.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__PINGER_BEARING__STRUCT_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__PINGER_BEARING__STRUCT_HPP_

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
// Member 'direction'
#include "geometry_msgs/msg/detail/vector3__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__auv_nav_msgs__msg__PingerBearing __attribute__((deprecated))
#else
# define DEPRECATED__auv_nav_msgs__msg__PingerBearing __declspec(deprecated)
#endif

namespace auv_nav_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct PingerBearing_
{
  using Type = PingerBearing_<ContainerAllocator>;

  explicit PingerBearing_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init),
    direction(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->valid = false;
      this->frequency_hz = 0.0f;
      this->snr_db = 0.0f;
      this->angular_std_rad = 0.0f;
      this->reason = "";
    }
  }

  explicit PingerBearing_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    direction(_alloc, _init),
    reason(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->valid = false;
      this->frequency_hz = 0.0f;
      this->snr_db = 0.0f;
      this->angular_std_rad = 0.0f;
      this->reason = "";
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _valid_type =
    bool;
  _valid_type valid;
  using _frequency_hz_type =
    float;
  _frequency_hz_type frequency_hz;
  using _snr_db_type =
    float;
  _snr_db_type snr_db;
  using _direction_type =
    geometry_msgs::msg::Vector3_<ContainerAllocator>;
  _direction_type direction;
  using _angular_std_rad_type =
    float;
  _angular_std_rad_type angular_std_rad;
  using _reason_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _reason_type reason;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__valid(
    const bool & _arg)
  {
    this->valid = _arg;
    return *this;
  }
  Type & set__frequency_hz(
    const float & _arg)
  {
    this->frequency_hz = _arg;
    return *this;
  }
  Type & set__snr_db(
    const float & _arg)
  {
    this->snr_db = _arg;
    return *this;
  }
  Type & set__direction(
    const geometry_msgs::msg::Vector3_<ContainerAllocator> & _arg)
  {
    this->direction = _arg;
    return *this;
  }
  Type & set__angular_std_rad(
    const float & _arg)
  {
    this->angular_std_rad = _arg;
    return *this;
  }
  Type & set__reason(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->reason = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    auv_nav_msgs::msg::PingerBearing_<ContainerAllocator> *;
  using ConstRawPtr =
    const auv_nav_msgs::msg::PingerBearing_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::PingerBearing_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::PingerBearing_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::PingerBearing_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::PingerBearing_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::PingerBearing_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::PingerBearing_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::PingerBearing_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::PingerBearing_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__auv_nav_msgs__msg__PingerBearing
    std::shared_ptr<auv_nav_msgs::msg::PingerBearing_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__auv_nav_msgs__msg__PingerBearing
    std::shared_ptr<auv_nav_msgs::msg::PingerBearing_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const PingerBearing_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->valid != other.valid) {
      return false;
    }
    if (this->frequency_hz != other.frequency_hz) {
      return false;
    }
    if (this->snr_db != other.snr_db) {
      return false;
    }
    if (this->direction != other.direction) {
      return false;
    }
    if (this->angular_std_rad != other.angular_std_rad) {
      return false;
    }
    if (this->reason != other.reason) {
      return false;
    }
    return true;
  }
  bool operator!=(const PingerBearing_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct PingerBearing_

// alias to use template instance with default allocator
using PingerBearing =
  auv_nav_msgs::msg::PingerBearing_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__PINGER_BEARING__STRUCT_HPP_
