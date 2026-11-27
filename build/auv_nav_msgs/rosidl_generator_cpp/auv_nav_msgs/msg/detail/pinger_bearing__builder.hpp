// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auv_nav_msgs:msg/PingerBearing.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__PINGER_BEARING__BUILDER_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__PINGER_BEARING__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auv_nav_msgs/msg/detail/pinger_bearing__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auv_nav_msgs
{

namespace msg
{

namespace builder
{

class Init_PingerBearing_reason
{
public:
  explicit Init_PingerBearing_reason(::auv_nav_msgs::msg::PingerBearing & msg)
  : msg_(msg)
  {}
  ::auv_nav_msgs::msg::PingerBearing reason(::auv_nav_msgs::msg::PingerBearing::_reason_type arg)
  {
    msg_.reason = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerBearing msg_;
};

class Init_PingerBearing_angular_std_rad
{
public:
  explicit Init_PingerBearing_angular_std_rad(::auv_nav_msgs::msg::PingerBearing & msg)
  : msg_(msg)
  {}
  Init_PingerBearing_reason angular_std_rad(::auv_nav_msgs::msg::PingerBearing::_angular_std_rad_type arg)
  {
    msg_.angular_std_rad = std::move(arg);
    return Init_PingerBearing_reason(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerBearing msg_;
};

class Init_PingerBearing_direction
{
public:
  explicit Init_PingerBearing_direction(::auv_nav_msgs::msg::PingerBearing & msg)
  : msg_(msg)
  {}
  Init_PingerBearing_angular_std_rad direction(::auv_nav_msgs::msg::PingerBearing::_direction_type arg)
  {
    msg_.direction = std::move(arg);
    return Init_PingerBearing_angular_std_rad(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerBearing msg_;
};

class Init_PingerBearing_snr_db
{
public:
  explicit Init_PingerBearing_snr_db(::auv_nav_msgs::msg::PingerBearing & msg)
  : msg_(msg)
  {}
  Init_PingerBearing_direction snr_db(::auv_nav_msgs::msg::PingerBearing::_snr_db_type arg)
  {
    msg_.snr_db = std::move(arg);
    return Init_PingerBearing_direction(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerBearing msg_;
};

class Init_PingerBearing_frequency_hz
{
public:
  explicit Init_PingerBearing_frequency_hz(::auv_nav_msgs::msg::PingerBearing & msg)
  : msg_(msg)
  {}
  Init_PingerBearing_snr_db frequency_hz(::auv_nav_msgs::msg::PingerBearing::_frequency_hz_type arg)
  {
    msg_.frequency_hz = std::move(arg);
    return Init_PingerBearing_snr_db(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerBearing msg_;
};

class Init_PingerBearing_valid
{
public:
  explicit Init_PingerBearing_valid(::auv_nav_msgs::msg::PingerBearing & msg)
  : msg_(msg)
  {}
  Init_PingerBearing_frequency_hz valid(::auv_nav_msgs::msg::PingerBearing::_valid_type arg)
  {
    msg_.valid = std::move(arg);
    return Init_PingerBearing_frequency_hz(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerBearing msg_;
};

class Init_PingerBearing_header
{
public:
  Init_PingerBearing_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_PingerBearing_valid header(::auv_nav_msgs::msg::PingerBearing::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_PingerBearing_valid(msg_);
  }

private:
  ::auv_nav_msgs::msg::PingerBearing msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auv_nav_msgs::msg::PingerBearing>()
{
  return auv_nav_msgs::msg::builder::Init_PingerBearing_header();
}

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__PINGER_BEARING__BUILDER_HPP_
