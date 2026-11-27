// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auv_nav_msgs:msg/BallObservationArray.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__BUILDER_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auv_nav_msgs/msg/detail/ball_observation_array__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auv_nav_msgs
{

namespace msg
{

namespace builder
{

class Init_BallObservationArray_balls
{
public:
  explicit Init_BallObservationArray_balls(::auv_nav_msgs::msg::BallObservationArray & msg)
  : msg_(msg)
  {}
  ::auv_nav_msgs::msg::BallObservationArray balls(::auv_nav_msgs::msg::BallObservationArray::_balls_type arg)
  {
    msg_.balls = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservationArray msg_;
};

class Init_BallObservationArray_header
{
public:
  Init_BallObservationArray_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_BallObservationArray_balls header(::auv_nav_msgs::msg::BallObservationArray::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_BallObservationArray_balls(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservationArray msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auv_nav_msgs::msg::BallObservationArray>()
{
  return auv_nav_msgs::msg::builder::Init_BallObservationArray_header();
}

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__BUILDER_HPP_
