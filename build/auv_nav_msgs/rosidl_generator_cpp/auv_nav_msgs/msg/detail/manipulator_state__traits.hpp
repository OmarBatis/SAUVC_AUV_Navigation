// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from auv_nav_msgs:msg/ManipulatorState.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__TRAITS_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "auv_nav_msgs/msg/detail/manipulator_state__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace auv_nav_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const ManipulatorState & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: extension
  {
    out << "extension: ";
    rosidl_generator_traits::value_to_yaml(msg.extension, out);
    out << ", ";
  }

  // member: extension_command
  {
    out << "extension_command: ";
    rosidl_generator_traits::value_to_yaml(msg.extension_command, out);
    out << ", ";
  }

  // member: finger_positions
  {
    if (msg.finger_positions.size() == 0) {
      out << "finger_positions: []";
    } else {
      out << "finger_positions: [";
      size_t pending_items = msg.finger_positions.size();
      for (auto item : msg.finger_positions) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: finger_command
  {
    out << "finger_command: ";
    rosidl_generator_traits::value_to_yaml(msg.finger_command, out);
    out << ", ";
  }

  // member: fingers_closed
  {
    out << "fingers_closed: ";
    rosidl_generator_traits::value_to_yaml(msg.fingers_closed, out);
    out << ", ";
  }

  // member: fingers_open
  {
    out << "fingers_open: ";
    rosidl_generator_traits::value_to_yaml(msg.fingers_open, out);
    out << ", ";
  }

  // member: ball_present
  {
    out << "ball_present: ";
    rosidl_generator_traits::value_to_yaml(msg.ball_present, out);
    out << ", ";
  }

  // member: visual_possession
  {
    out << "visual_possession: ";
    rosidl_generator_traits::value_to_yaml(msg.visual_possession, out);
    out << ", ";
  }

  // member: visual_check_available
  {
    out << "visual_check_available: ";
    rosidl_generator_traits::value_to_yaml(msg.visual_check_available, out);
    out << ", ";
  }

  // member: stalled
  {
    out << "stalled: ";
    rosidl_generator_traits::value_to_yaml(msg.stalled, out);
    out << ", ";
  }

  // member: state
  {
    out << "state: ";
    rosidl_generator_traits::value_to_yaml(msg.state, out);
    out << ", ";
  }

  // member: last_event
  {
    out << "last_event: ";
    rosidl_generator_traits::value_to_yaml(msg.last_event, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const ManipulatorState & msg,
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

  // member: extension
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "extension: ";
    rosidl_generator_traits::value_to_yaml(msg.extension, out);
    out << "\n";
  }

  // member: extension_command
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "extension_command: ";
    rosidl_generator_traits::value_to_yaml(msg.extension_command, out);
    out << "\n";
  }

  // member: finger_positions
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.finger_positions.size() == 0) {
      out << "finger_positions: []\n";
    } else {
      out << "finger_positions:\n";
      for (auto item : msg.finger_positions) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: finger_command
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "finger_command: ";
    rosidl_generator_traits::value_to_yaml(msg.finger_command, out);
    out << "\n";
  }

  // member: fingers_closed
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "fingers_closed: ";
    rosidl_generator_traits::value_to_yaml(msg.fingers_closed, out);
    out << "\n";
  }

  // member: fingers_open
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "fingers_open: ";
    rosidl_generator_traits::value_to_yaml(msg.fingers_open, out);
    out << "\n";
  }

  // member: ball_present
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "ball_present: ";
    rosidl_generator_traits::value_to_yaml(msg.ball_present, out);
    out << "\n";
  }

  // member: visual_possession
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "visual_possession: ";
    rosidl_generator_traits::value_to_yaml(msg.visual_possession, out);
    out << "\n";
  }

  // member: visual_check_available
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "visual_check_available: ";
    rosidl_generator_traits::value_to_yaml(msg.visual_check_available, out);
    out << "\n";
  }

  // member: stalled
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "stalled: ";
    rosidl_generator_traits::value_to_yaml(msg.stalled, out);
    out << "\n";
  }

  // member: state
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "state: ";
    rosidl_generator_traits::value_to_yaml(msg.state, out);
    out << "\n";
  }

  // member: last_event
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "last_event: ";
    rosidl_generator_traits::value_to_yaml(msg.last_event, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const ManipulatorState & msg, bool use_flow_style = false)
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
  const auv_nav_msgs::msg::ManipulatorState & msg,
  std::ostream & out, size_t indentation = 0)
{
  auv_nav_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use auv_nav_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const auv_nav_msgs::msg::ManipulatorState & msg)
{
  return auv_nav_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<auv_nav_msgs::msg::ManipulatorState>()
{
  return "auv_nav_msgs::msg::ManipulatorState";
}

template<>
inline const char * name<auv_nav_msgs::msg::ManipulatorState>()
{
  return "auv_nav_msgs/msg/ManipulatorState";
}

template<>
struct has_fixed_size<auv_nav_msgs::msg::ManipulatorState>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<auv_nav_msgs::msg::ManipulatorState>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<auv_nav_msgs::msg::ManipulatorState>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__TRAITS_HPP_
