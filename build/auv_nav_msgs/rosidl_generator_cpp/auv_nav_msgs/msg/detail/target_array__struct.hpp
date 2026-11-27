// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from auv_nav_msgs:msg/TargetArray.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__TARGET_ARRAY__STRUCT_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__TARGET_ARRAY__STRUCT_HPP_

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
// Member 'targets'
#include "auv_nav_msgs/msg/detail/target__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__auv_nav_msgs__msg__TargetArray __attribute__((deprecated))
#else
# define DEPRECATED__auv_nav_msgs__msg__TargetArray __declspec(deprecated)
#endif

namespace auv_nav_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct TargetArray_
{
  using Type = TargetArray_<ContainerAllocator>;

  explicit TargetArray_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    (void)_init;
  }

  explicit TargetArray_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _targets_type =
    std::vector<auv_nav_msgs::msg::Target_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<auv_nav_msgs::msg::Target_<ContainerAllocator>>>;
  _targets_type targets;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__targets(
    const std::vector<auv_nav_msgs::msg::Target_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<auv_nav_msgs::msg::Target_<ContainerAllocator>>> & _arg)
  {
    this->targets = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    auv_nav_msgs::msg::TargetArray_<ContainerAllocator> *;
  using ConstRawPtr =
    const auv_nav_msgs::msg::TargetArray_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::TargetArray_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::TargetArray_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::TargetArray_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::TargetArray_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::TargetArray_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::TargetArray_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::TargetArray_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::TargetArray_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__auv_nav_msgs__msg__TargetArray
    std::shared_ptr<auv_nav_msgs::msg::TargetArray_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__auv_nav_msgs__msg__TargetArray
    std::shared_ptr<auv_nav_msgs::msg::TargetArray_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const TargetArray_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->targets != other.targets) {
      return false;
    }
    return true;
  }
  bool operator!=(const TargetArray_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct TargetArray_

// alias to use template instance with default allocator
using TargetArray =
  auv_nav_msgs::msg::TargetArray_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__TARGET_ARRAY__STRUCT_HPP_
