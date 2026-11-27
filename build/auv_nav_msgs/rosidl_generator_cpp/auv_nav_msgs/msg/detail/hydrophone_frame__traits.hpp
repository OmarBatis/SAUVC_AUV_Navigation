// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from auv_nav_msgs:msg/HydrophoneFrame.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__TRAITS_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "auv_nav_msgs/msg/detail/hydrophone_frame__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace auv_nav_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const HydrophoneFrame & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: sample_rate
  {
    out << "sample_rate: ";
    rosidl_generator_traits::value_to_yaml(msg.sample_rate, out);
    out << ", ";
  }

  // member: channels
  {
    out << "channels: ";
    rosidl_generator_traits::value_to_yaml(msg.channels, out);
    out << ", ";
  }

  // member: samples_per_channel
  {
    out << "samples_per_channel: ";
    rosidl_generator_traits::value_to_yaml(msg.samples_per_channel, out);
    out << ", ";
  }

  // member: samples
  {
    if (msg.samples.size() == 0) {
      out << "samples: []";
    } else {
      out << "samples: [";
      size_t pending_items = msg.samples.size();
      for (auto item : msg.samples) {
        rosidl_generator_traits::value_to_yaml(item, out);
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
  const HydrophoneFrame & msg,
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

  // member: sample_rate
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sample_rate: ";
    rosidl_generator_traits::value_to_yaml(msg.sample_rate, out);
    out << "\n";
  }

  // member: channels
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "channels: ";
    rosidl_generator_traits::value_to_yaml(msg.channels, out);
    out << "\n";
  }

  // member: samples_per_channel
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "samples_per_channel: ";
    rosidl_generator_traits::value_to_yaml(msg.samples_per_channel, out);
    out << "\n";
  }

  // member: samples
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.samples.size() == 0) {
      out << "samples: []\n";
    } else {
      out << "samples:\n";
      for (auto item : msg.samples) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const HydrophoneFrame & msg, bool use_flow_style = false)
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
  const auv_nav_msgs::msg::HydrophoneFrame & msg,
  std::ostream & out, size_t indentation = 0)
{
  auv_nav_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use auv_nav_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const auv_nav_msgs::msg::HydrophoneFrame & msg)
{
  return auv_nav_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<auv_nav_msgs::msg::HydrophoneFrame>()
{
  return "auv_nav_msgs::msg::HydrophoneFrame";
}

template<>
inline const char * name<auv_nav_msgs::msg::HydrophoneFrame>()
{
  return "auv_nav_msgs/msg/HydrophoneFrame";
}

template<>
struct has_fixed_size<auv_nav_msgs::msg::HydrophoneFrame>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<auv_nav_msgs::msg::HydrophoneFrame>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<auv_nav_msgs::msg::HydrophoneFrame>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__TRAITS_HPP_
