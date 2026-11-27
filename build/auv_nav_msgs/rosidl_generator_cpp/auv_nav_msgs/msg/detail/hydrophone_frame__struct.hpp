// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from auv_nav_msgs:msg/HydrophoneFrame.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__STRUCT_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__STRUCT_HPP_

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
# define DEPRECATED__auv_nav_msgs__msg__HydrophoneFrame __attribute__((deprecated))
#else
# define DEPRECATED__auv_nav_msgs__msg__HydrophoneFrame __declspec(deprecated)
#endif

namespace auv_nav_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct HydrophoneFrame_
{
  using Type = HydrophoneFrame_<ContainerAllocator>;

  explicit HydrophoneFrame_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->sample_rate = 0.0f;
      this->channels = 0;
      this->samples_per_channel = 0ul;
    }
  }

  explicit HydrophoneFrame_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->sample_rate = 0.0f;
      this->channels = 0;
      this->samples_per_channel = 0ul;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _sample_rate_type =
    float;
  _sample_rate_type sample_rate;
  using _channels_type =
    uint16_t;
  _channels_type channels;
  using _samples_per_channel_type =
    uint32_t;
  _samples_per_channel_type samples_per_channel;
  using _samples_type =
    std::vector<float, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<float>>;
  _samples_type samples;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__sample_rate(
    const float & _arg)
  {
    this->sample_rate = _arg;
    return *this;
  }
  Type & set__channels(
    const uint16_t & _arg)
  {
    this->channels = _arg;
    return *this;
  }
  Type & set__samples_per_channel(
    const uint32_t & _arg)
  {
    this->samples_per_channel = _arg;
    return *this;
  }
  Type & set__samples(
    const std::vector<float, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<float>> & _arg)
  {
    this->samples = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator> *;
  using ConstRawPtr =
    const auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__auv_nav_msgs__msg__HydrophoneFrame
    std::shared_ptr<auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__auv_nav_msgs__msg__HydrophoneFrame
    std::shared_ptr<auv_nav_msgs::msg::HydrophoneFrame_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const HydrophoneFrame_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->sample_rate != other.sample_rate) {
      return false;
    }
    if (this->channels != other.channels) {
      return false;
    }
    if (this->samples_per_channel != other.samples_per_channel) {
      return false;
    }
    if (this->samples != other.samples) {
      return false;
    }
    return true;
  }
  bool operator!=(const HydrophoneFrame_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct HydrophoneFrame_

// alias to use template instance with default allocator
using HydrophoneFrame =
  auv_nav_msgs::msg::HydrophoneFrame_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__STRUCT_HPP_
