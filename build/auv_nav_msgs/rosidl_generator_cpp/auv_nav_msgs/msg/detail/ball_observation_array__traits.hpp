// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from auv_nav_msgs:msg/BallObservationArray.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__TRAITS_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "auv_nav_msgs/msg/detail/ball_observation_array__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"
// Member 'balls'
#include "auv_nav_msgs/msg/detail/ball_observation__traits.hpp"

namespace auv_nav_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const BallObservationArray & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: balls
  {
    if (msg.balls.size() == 0) {
      out << "balls: []";
    } else {
      out << "balls: [";
      size_t pending_items = msg.balls.size();
      for (auto item : msg.balls) {
        to_flow_style_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const BallObservationArray & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: header
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "header:\n";
    to_block_style_yaml(msg.header, out, indentation + 2);
  }

  // member: balls
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.balls.size() == 0) {
      out << "balls: []\n";
    } else {
      out << "balls:\n";
      for (auto item : msg.balls) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const BallObservationArray & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace auv_nav_msgs

namespace rosidl_generator_traits
{

[[deprecated("use auv_nav_msgs::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const auv_nav_msgs::msg::BallObservationArray & msg,
  std::ostream & out, size_t indentation = 0)
{
  auv_nav_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use auv_nav_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const auv_nav_msgs::msg::BallObservationArray & msg)
{
  return auv_nav_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<auv_nav_msgs::msg::BallObservationArray>()
{
  return "auv_nav_msgs::msg::BallObservationArray";
}

template<>
inline const char * name<auv_nav_msgs::msg::BallObservationArray>()
{
  return "auv_nav_msgs/msg/BallObservationArray";
}

template<>
struct has_fixed_size<auv_nav_msgs::msg::BallObservationArray>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<auv_nav_msgs::msg::BallObservationArray>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<auv_nav_msgs::msg::BallObservationArray>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__TRAITS_HPP_
