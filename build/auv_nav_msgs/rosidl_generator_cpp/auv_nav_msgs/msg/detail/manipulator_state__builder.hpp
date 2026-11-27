// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auv_nav_msgs:msg/ManipulatorState.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__BUILDER_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auv_nav_msgs/msg/detail/manipulator_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auv_nav_msgs
{

namespace msg
{

namespace builder
{

class Init_ManipulatorState_last_event
{
public:
  explicit Init_ManipulatorState_last_event(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  ::auv_nav_msgs::msg::ManipulatorState last_event(::auv_nav_msgs::msg::ManipulatorState::_last_event_type arg)
  {
    msg_.last_event = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_state
{
public:
  explicit Init_ManipulatorState_state(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  Init_ManipulatorState_last_event state(::auv_nav_msgs::msg::ManipulatorState::_state_type arg)
  {
    msg_.state = std::move(arg);
    return Init_ManipulatorState_last_event(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_stalled
{
public:
  explicit Init_ManipulatorState_stalled(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  Init_ManipulatorState_state stalled(::auv_nav_msgs::msg::ManipulatorState::_stalled_type arg)
  {
    msg_.stalled = std::move(arg);
    return Init_ManipulatorState_state(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_visual_check_available
{
public:
  explicit Init_ManipulatorState_visual_check_available(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  Init_ManipulatorState_stalled visual_check_available(::auv_nav_msgs::msg::ManipulatorState::_visual_check_available_type arg)
  {
    msg_.visual_check_available = std::move(arg);
    return Init_ManipulatorState_stalled(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_visual_possession
{
public:
  explicit Init_ManipulatorState_visual_possession(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  Init_ManipulatorState_visual_check_available visual_possession(::auv_nav_msgs::msg::ManipulatorState::_visual_possession_type arg)
  {
    msg_.visual_possession = std::move(arg);
    return Init_ManipulatorState_visual_check_available(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_ball_present
{
public:
  explicit Init_ManipulatorState_ball_present(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  Init_ManipulatorState_visual_possession ball_present(::auv_nav_msgs::msg::ManipulatorState::_ball_present_type arg)
  {
    msg_.ball_present = std::move(arg);
    return Init_ManipulatorState_visual_possession(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_fingers_open
{
public:
  explicit Init_ManipulatorState_fingers_open(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  Init_ManipulatorState_ball_present fingers_open(::auv_nav_msgs::msg::ManipulatorState::_fingers_open_type arg)
  {
    msg_.fingers_open = std::move(arg);
    return Init_ManipulatorState_ball_present(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_fingers_closed
{
public:
  explicit Init_ManipulatorState_fingers_closed(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  Init_ManipulatorState_fingers_open fingers_closed(::auv_nav_msgs::msg::ManipulatorState::_fingers_closed_type arg)
  {
    msg_.fingers_closed = std::move(arg);
    return Init_ManipulatorState_fingers_open(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_finger_command
{
public:
  explicit Init_ManipulatorState_finger_command(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  Init_ManipulatorState_fingers_closed finger_command(::auv_nav_msgs::msg::ManipulatorState::_finger_command_type arg)
  {
    msg_.finger_command = std::move(arg);
    return Init_ManipulatorState_fingers_closed(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_finger_positions
{
public:
  explicit Init_ManipulatorState_finger_positions(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  Init_ManipulatorState_finger_command finger_positions(::auv_nav_msgs::msg::ManipulatorState::_finger_positions_type arg)
  {
    msg_.finger_positions = std::move(arg);
    return Init_ManipulatorState_finger_command(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_extension_command
{
public:
  explicit Init_ManipulatorState_extension_command(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  Init_ManipulatorState_finger_positions extension_command(::auv_nav_msgs::msg::ManipulatorState::_extension_command_type arg)
  {
    msg_.extension_command = std::move(arg);
    return Init_ManipulatorState_finger_positions(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_extension
{
public:
  explicit Init_ManipulatorState_extension(::auv_nav_msgs::msg::ManipulatorState & msg)
  : msg_(msg)
  {}
  Init_ManipulatorState_extension_command extension(::auv_nav_msgs::msg::ManipulatorState::_extension_type arg)
  {
    msg_.extension = std::move(arg);
    return Init_ManipulatorState_extension_command(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

class Init_ManipulatorState_header
{
public:
  Init_ManipulatorState_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ManipulatorState_extension header(::auv_nav_msgs::msg::ManipulatorState::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_ManipulatorState_extension(msg_);
  }

private:
  ::auv_nav_msgs::msg::ManipulatorState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auv_nav_msgs::msg::ManipulatorState>()
{
  return auv_nav_msgs::msg::builder::Init_ManipulatorState_header();
}

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__BUILDER_HPP_
