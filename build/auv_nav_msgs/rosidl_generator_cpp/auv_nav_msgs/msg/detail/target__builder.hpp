// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auv_nav_msgs:msg/Target.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__TARGET__BUILDER_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__TARGET__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auv_nav_msgs/msg/detail/target__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auv_nav_msgs
{

namespace msg
{

namespace builder
{

class Init_Target_method
{
public:
  explicit Init_Target_method(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  ::auv_nav_msgs::msg::Target method(::auv_nav_msgs::msg::Target::_method_type arg)
  {
    msg_.method = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_camera
{
public:
  explicit Init_Target_camera(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_method camera(::auv_nav_msgs::msg::Target::_camera_type arg)
  {
    msg_.camera = std::move(arg);
    return Init_Target_method(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_height
{
public:
  explicit Init_Target_height(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_camera height(::auv_nav_msgs::msg::Target::_height_type arg)
  {
    msg_.height = std::move(arg);
    return Init_Target_camera(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_radius
{
public:
  explicit Init_Target_radius(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_height radius(::auv_nav_msgs::msg::Target::_radius_type arg)
  {
    msg_.radius = std::move(arg);
    return Init_Target_height(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_normal_valid
{
public:
  explicit Init_Target_normal_valid(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_radius normal_valid(::auv_nav_msgs::msg::Target::_normal_valid_type arg)
  {
    msg_.normal_valid = std::move(arg);
    return Init_Target_radius(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_normal
{
public:
  explicit Init_Target_normal(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_normal_valid normal(::auv_nav_msgs::msg::Target::_normal_type arg)
  {
    msg_.normal = std::move(arg);
    return Init_Target_normal_valid(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_position_covariance
{
public:
  explicit Init_Target_position_covariance(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_normal position_covariance(::auv_nav_msgs::msg::Target::_position_covariance_type arg)
  {
    msg_.position_covariance = std::move(arg);
    return Init_Target_normal(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_position
{
public:
  explicit Init_Target_position(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_position_covariance position(::auv_nav_msgs::msg::Target::_position_type arg)
  {
    msg_.position = std::move(arg);
    return Init_Target_position_covariance(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_range_from_camera
{
public:
  explicit Init_Target_range_from_camera(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_position range_from_camera(::auv_nav_msgs::msg::Target::_range_from_camera_type arg)
  {
    msg_.range_from_camera = std::move(arg);
    return Init_Target_position(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_confidence
{
public:
  explicit Init_Target_confidence(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_range_from_camera confidence(::auv_nav_msgs::msg::Target::_confidence_type arg)
  {
    msg_.confidence = std::move(arg);
    return Init_Target_range_from_camera(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_label
{
public:
  explicit Init_Target_label(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_confidence label(::auv_nav_msgs::msg::Target::_label_type arg)
  {
    msg_.label = std::move(arg);
    return Init_Target_confidence(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_class_id
{
public:
  explicit Init_Target_class_id(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_label class_id(::auv_nav_msgs::msg::Target::_class_id_type arg)
  {
    msg_.class_id = std::move(arg);
    return Init_Target_label(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_hits
{
public:
  explicit Init_Target_hits(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_class_id hits(::auv_nav_msgs::msg::Target::_hits_type arg)
  {
    msg_.hits = std::move(arg);
    return Init_Target_class_id(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_track_id
{
public:
  explicit Init_Target_track_id(::auv_nav_msgs::msg::Target & msg)
  : msg_(msg)
  {}
  Init_Target_hits track_id(::auv_nav_msgs::msg::Target::_track_id_type arg)
  {
    msg_.track_id = std::move(arg);
    return Init_Target_hits(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

class Init_Target_observed_at
{
public:
  Init_Target_observed_at()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Target_track_id observed_at(::auv_nav_msgs::msg::Target::_observed_at_type arg)
  {
    msg_.observed_at = std::move(arg);
    return Init_Target_track_id(msg_);
  }

private:
  ::auv_nav_msgs::msg::Target msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auv_nav_msgs::msg::Target>()
{
  return auv_nav_msgs::msg::builder::Init_Target_observed_at();
}

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__TARGET__BUILDER_HPP_
