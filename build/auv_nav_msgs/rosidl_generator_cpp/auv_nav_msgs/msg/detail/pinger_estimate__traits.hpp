// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from auv_nav_msgs:msg/PingerEstimate.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__PINGER_ESTIMATE__TRAITS_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__PINGER_ESTIMATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "auv_nav_msgs/msg/detail/pinger_estimate__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"
// Member 'position'
#include "geometry_msgs/msg/detail/point__traits.hpp"

namespace auv_nav_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const PingerEstimate & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: valid
  {
    out << "valid: ";
    rosidl_generator_traits::value_to_yaml(msg.valid, out);
    out << ", ";
  }

  // member: position
  {
    out << "position: ";
    to_flow_style_yaml(msg.position, out);
    out << ", ";
  }

  // member: covariance
  {
    if (msg.covariance.size() == 0) {
      out << "covariance: []";
    } else {
      out << "covariance: [";
      size_t pending_items = msg.covariance.size();
      for (auto item : msg.covariance) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: observations
  {
    out << "observations: ";
    rosidl_generator_traits::value_to_yaml(msg.observations, out);
    out << ", ";
  }

  // member: baseline_m
  {
    out << "baseline_m: ";
    rosidl_generator_traits::value_to_yaml(msg.baseline_m, out);
    out << ", ";
  }

  // member: reason
  {
    out << "reason: ";
    rosidl_generator_traits::value_to_yaml(msg.reason, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const PingerEstimate & msg,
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

  // member: valid
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "valid: ";
    rosidl_generator_traits::value_to_yaml(msg.valid, out);
    out << "\n";
  }

  // member: position
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "position:\n";
    to_block_style_yaml(msg.position, out, indentation + 2);
  }

  // member: covariance
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.covariance.size() == 0) {
      out << "covariance: []\n";
    } else {
      out << "covariance:\n";
      for (auto item : msg.covariance) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: observations
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "observations: ";
    rosidl_generator_traits::value_to_yaml(msg.observations, out);
    out << "\n";
  }

  // member: baseline_m
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "baseline_m: ";
    rosidl_generator_traits::value_to_yaml(msg.baseline_m, out);
    out << "\n";
  }

  // member: reason
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "reason: ";
    rosidl_generator_traits::value_to_yaml(msg.reason, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const PingerEstimate & msg, bool use_flow_style = false)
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
  const auv_nav_msgs::msg::PingerEstimate & msg,
  std::ostream & out, size_t indentation = 0)
{
  auv_nav_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use auv_nav_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const auv_nav_msgs::msg::PingerEstimate & msg)
{
  return auv_nav_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<auv_nav_msgs::msg::PingerEstimate>()
{
  return "auv_nav_msgs::msg::PingerEstimate";
}

template<>
inline const char * name<auv_nav_msgs::msg::PingerEstimate>()
{
  return "auv_nav_msgs/msg/PingerEstimate";
}

template<>
struct has_fixed_size<auv_nav_msgs::msg::PingerEstimate>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<auv_nav_msgs::msg::PingerEstimate>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<auv_nav_msgs::msg::PingerEstimate>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AUV_NAV_MSGS__MSG__DETAIL__PINGER_ESTIMATE__TRAITS_HPP_
