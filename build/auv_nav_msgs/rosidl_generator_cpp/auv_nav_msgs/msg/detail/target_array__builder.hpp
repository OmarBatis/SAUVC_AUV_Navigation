// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auv_nav_msgs:msg/TargetArray.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__TARGET_ARRAY__BUILDER_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__TARGET_ARRAY__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auv_nav_msgs/msg/detail/target_array__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auv_nav_msgs
{

namespace msg
{

namespace builder
{

class Init_TargetArray_targets
{
public:
  explicit Init_TargetArray_targets(::auv_nav_msgs::msg::TargetArray & msg)
  : msg_(msg)
  {}
  ::auv_nav_msgs::msg::TargetArray targets(::auv_nav_msgs::msg::TargetArray::_targets_type arg)
  {
    msg_.targets = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auv_nav_msgs::msg::TargetArray msg_;
};

class Init_TargetArray_header
{
public:
  Init_TargetArray_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_TargetArray_targets header(::auv_nav_msgs::msg::TargetArray::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_TargetArray_targets(msg_);
  }

private:
  ::auv_nav_msgs::msg::TargetArray msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auv_nav_msgs::msg::TargetArray>()
{
  return auv_nav_msgs::msg::builder::Init_TargetArray_header();
}

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__TARGET_ARRAY__BUILDER_HPP_
