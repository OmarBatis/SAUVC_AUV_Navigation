// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auv_nav_msgs:msg/PingerEstimate.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__PINGER_ESTIMATE__BUILDER_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__PINGER_ESTIMATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auv_nav_msgs/msg/detail/pinger_estimate__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auv_nav_msgs
{

namespace msg
{

namespace builder
{

class Init_PingerEstimate_reason
{
public:
  explicit Init_PingerEstimate_reason(::auv_nav_msgs::msg::PingerEstimate & msg)
  : msg_(msg)
  {}
  ::auv_nav_msgs::msg::PingerEstimate reason(::auv_nav_msgs::msg::PingerEstimate::_reason_type arg)
  {
    msg_.reason = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerEstimate msg_;
};

class Init_PingerEstimate_baseline_m
{
public:
  explicit Init_PingerEstimate_baseline_m(::auv_nav_msgs::msg::PingerEstimate & msg)
  : msg_(msg)
  {}
  Init_PingerEstimate_reason baseline_m(::auv_nav_msgs::msg::PingerEstimate::_baseline_m_type arg)
  {
    msg_.baseline_m = std::move(arg);
    return Init_PingerEstimate_reason(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerEstimate msg_;
};

class Init_PingerEstimate_observations
{
public:
  explicit Init_PingerEstimate_observations(::auv_nav_msgs::msg::PingerEstimate & msg)
  : msg_(msg)
  {}
  Init_PingerEstimate_baseline_m observations(::auv_nav_msgs::msg::PingerEstimate::_observations_type arg)
  {
    msg_.observations = std::move(arg);
    return Init_PingerEstimate_baseline_m(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerEstimate msg_;
};

class Init_PingerEstimate_covariance
{
public:
  explicit Init_PingerEstimate_covariance(::auv_nav_msgs::msg::PingerEstimate & msg)
  : msg_(msg)
  {}
  Init_PingerEstimate_observations covariance(::auv_nav_msgs::msg::PingerEstimate::_covariance_type arg)
  {
    msg_.covariance = std::move(arg);
    return Init_PingerEstimate_observations(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerEstimate msg_;
};

class Init_PingerEstimate_position
{
public:
  explicit Init_PingerEstimate_position(::auv_nav_msgs::msg::PingerEstimate & msg)
  : msg_(msg)
  {}
  Init_PingerEstimate_covariance position(::auv_nav_msgs::msg::PingerEstimate::_position_type arg)
  {
    msg_.position = std::move(arg);
    return Init_PingerEstimate_covariance(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerEstimate msg_;
};

class Init_PingerEstimate_valid
{
public:
  explicit Init_PingerEstimate_valid(::auv_nav_msgs::msg::PingerEstimate & msg)
  : msg_(msg)
  {}
  Init_PingerEstimate_position valid(::auv_nav_msgs::msg::PingerEstimate::_valid_type arg)
  {
    msg_.valid = std::move(arg);
    return Init_PingerEstimate_position(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerEstimate msg_;
};

class Init_PingerEstimate_header
{
public:
  Init_PingerEstimate_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_PingerEstimate_valid header(::auv_nav_msgs::msg::PingerEstimate::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_PingerEstimate_valid(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerEstimate msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auv_nav_msgs::msg::PingerEstimate>()
{
  return auv_nav_msgs::msg::builder::Init_PingerEstimate_header();
}

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__PINGER_ESTIMATE__BUILDER_HPP_
