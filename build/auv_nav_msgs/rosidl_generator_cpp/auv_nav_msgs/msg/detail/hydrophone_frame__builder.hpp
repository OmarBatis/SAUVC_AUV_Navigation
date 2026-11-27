// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auv_nav_msgs:msg/HydrophoneFrame.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__BUILDER_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auv_nav_msgs/msg/detail/hydrophone_frame__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auv_nav_msgs
{

namespace msg
{

namespace builder
{

class Init_HydrophoneFrame_samples
{
public:
  explicit Init_HydrophoneFrame_samples(::auv_nav_msgs::msg::HydrophoneFrame & msg)
  : msg_(msg)
  {}
  ::auv_nav_msgs::msg::HydrophoneFrame samples(::auv_nav_msgs::msg::HydrophoneFrame::_samples_type arg)
  {
    msg_.samples = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auv_nav_msgs::msg::HydrophoneFrame msg_;
};

class Init_HydrophoneFrame_samples_per_channel
{
public:
  explicit Init_HydrophoneFrame_samples_per_channel(::auv_nav_msgs::msg::HydrophoneFrame & msg)
  : msg_(msg)
  {}
  Init_HydrophoneFrame_samples samples_per_channel(::auv_nav_msgs::msg::HydrophoneFrame::_samples_per_channel_type arg)
  {
    msg_.samples_per_channel = std::move(arg);
    return Init_HydrophoneFrame_samples(msg_);
  }

private:
  ::auv_nav_msgs::msg::HydrophoneFrame msg_;
};

class Init_HydrophoneFrame_channels
{
public:
  explicit Init_HydrophoneFrame_channels(::auv_nav_msgs::msg::HydrophoneFrame & msg)
  : msg_(msg)
  {}
  Init_HydrophoneFrame_samples_per_channel channels(::auv_nav_msgs::msg::HydrophoneFrame::_channels_type arg)
  {
    msg_.channels = std::move(arg);
    return Init_HydrophoneFrame_samples_per_channel(msg_);
  }

private:
  ::auv_nav_msgs::msg::HydrophoneFrame msg_;
};

class Init_HydrophoneFrame_sample_rate
{
public:
  explicit Init_HydrophoneFrame_sample_rate(::auv_nav_msgs::msg::HydrophoneFrame & msg)
  : msg_(msg)
  {}
  Init_HydrophoneFrame_channels sample_rate(::auv_nav_msgs::msg::HydrophoneFrame::_sample_rate_type arg)
  {
    msg_.sample_rate = std::move(arg);
    return Init_HydrophoneFrame_channels(msg_);
  }

private:
  ::auv_nav_msgs::msg::HydrophoneFrame msg_;
};

class Init_HydrophoneFrame_header
{
public:
  Init_HydrophoneFrame_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_HydrophoneFrame_sample_rate header(::auv_nav_msgs::msg::HydrophoneFrame::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_HydrophoneFrame_sample_rate(msg_);
  }

private:
  ::auv_nav_msgs::msg::HydrophoneFrame msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auv_nav_msgs::msg::HydrophoneFrame>()
{
  return auv_nav_msgs::msg::builder::Init_HydrophoneFrame_header();
}

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__BUILDER_HPP_
