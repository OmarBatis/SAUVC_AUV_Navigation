// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auv_nav_msgs:msg/BallObservation.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__BUILDER_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auv_nav_msgs/msg/detail/ball_observation__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auv_nav_msgs
{

namespace msg
{

namespace builder
{

class Init_BallObservation_method
{
public:
  explicit Init_BallObservation_method(::auv_nav_msgs::msg::BallObservation & msg)
  : msg_(msg)
  {}
  ::auv_nav_msgs::msg::BallObservation method(::auv_nav_msgs::msg::BallObservation::_method_type arg)
  {
    msg_.method = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

class Init_BallObservation_confidence
{
public:
  explicit Init_BallObservation_confidence(::auv_nav_msgs::msg::BallObservation & msg)
  : msg_(msg)
  {}
  Init_BallObservation_method confidence(::auv_nav_msgs::msg::BallObservation::_confidence_type arg)
  {
    msg_.confidence = std::move(arg);
    return Init_BallObservation_method(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

class Init_BallObservation_pixel_radius
{
public:
  explicit Init_BallObservation_pixel_radius(::auv_nav_msgs::msg::BallObservation & msg)
  : msg_(msg)
  {}
  Init_BallObservation_confidence pixel_radius(::auv_nav_msgs::msg::BallObservation::_pixel_radius_type arg)
  {
    msg_.pixel_radius = std::move(arg);
    return Init_BallObservation_confidence(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

class Init_BallObservation_pixel_v
{
public:
  explicit Init_BallObservation_pixel_v(::auv_nav_msgs::msg::BallObservation & msg)
  : msg_(msg)
  {}
  Init_BallObservation_pixel_radius pixel_v(::auv_nav_msgs::msg::BallObservation::_pixel_v_type arg)
  {
    msg_.pixel_v = std::move(arg);
    return Init_BallObservation_pixel_radius(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

class Init_BallObservation_pixel_u
{
public:
  explicit Init_BallObservation_pixel_u(::auv_nav_msgs::msg::BallObservation & msg)
  : msg_(msg)
  {}
  Init_BallObservation_pixel_v pixel_u(::auv_nav_msgs::msg::BallObservation::_pixel_u_type arg)
  {
    msg_.pixel_u = std::move(arg);
    return Init_BallObservation_pixel_v(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

class Init_BallObservation_position_covariance
{
public:
  explicit Init_BallObservation_position_covariance(::auv_nav_msgs::msg::BallObservation & msg)
  : msg_(msg)
  {}
  Init_BallObservation_pixel_u position_covariance(::auv_nav_msgs::msg::BallObservation::_position_covariance_type arg)
  {
    msg_.position_covariance = std::move(arg);
    return Init_BallObservation_pixel_u(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

class Init_BallObservation_position
{
public:
  explicit Init_BallObservation_position(::auv_nav_msgs::msg::BallObservation & msg)
  : msg_(msg)
  {}
  Init_BallObservation_position_covariance position(::auv_nav_msgs::msg::BallObservation::_position_type arg)
  {
    msg_.position = std::move(arg);
    return Init_BallObservation_position_covariance(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

class Init_BallObservation_flare_colour
{
public:
  explicit Init_BallObservation_flare_colour(::auv_nav_msgs::msg::BallObservation & msg)
  : msg_(msg)
  {}
  Init_BallObservation_position flare_colour(::auv_nav_msgs::msg::BallObservation::_flare_colour_type arg)
  {
    msg_.flare_colour = std::move(arg);
    return Init_BallObservation_position(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

class Init_BallObservation_context
{
public:
  explicit Init_BallObservation_context(::auv_nav_msgs::msg::BallObservation & msg)
  : msg_(msg)
  {}
  Init_BallObservation_flare_colour context(::auv_nav_msgs::msg::BallObservation::_context_type arg)
  {
    msg_.context = std::move(arg);
    return Init_BallObservation_flare_colour(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

class Init_BallObservation_label
{
public:
  explicit Init_BallObservation_label(::auv_nav_msgs::msg::BallObservation & msg)
  : msg_(msg)
  {}
  Init_BallObservation_context label(::auv_nav_msgs::msg::BallObservation::_label_type arg)
  {
    msg_.label = std::move(arg);
    return Init_BallObservation_context(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

class Init_BallObservation_camera
{
public:
  explicit Init_BallObservation_camera(::auv_nav_msgs::msg::BallObservation & msg)
  : msg_(msg)
  {}
  Init_BallObservation_label camera(::auv_nav_msgs::msg::BallObservation::_camera_type arg)
  {
    msg_.camera = std::move(arg);
    return Init_BallObservation_label(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

class Init_BallObservation_observed_at
{
public:
  Init_BallObservation_observed_at()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_BallObservation_camera observed_at(::auv_nav_msgs::msg::BallObservation::_observed_at_type arg)
  {
    msg_.observed_at = std::move(arg);
    return Init_BallObservation_camera(msg_);
  }

private:
  ::auv_nav_msgs::msg::BallObservation msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auv_nav_msgs::msg::BallObservation>()
{
  return auv_nav_msgs::msg::builder::Init_BallObservation_observed_at();
}

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__BUILDER_HPP_
