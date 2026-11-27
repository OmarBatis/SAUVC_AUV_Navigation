// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from auv_nav_msgs:msg/BallObservation.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__TRAITS_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "auv_nav_msgs/msg/detail/ball_observation__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'observed_at'
#include "builtin_interfaces/msg/detail/time__traits.hpp"
// Member 'position'
#include "geometry_msgs/msg/detail/point__traits.hpp"

namespace auv_nav_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const BallObservation & msg,
  std::ostream & out)
{
  out << "{";
  // member: observed_at
  {
    out << "observed_at: ";
    to_flow_style_yaml(msg.observed_at, out);
    out << ", ";
  }

  // member: camera
  {
    out << "camera: ";
    rosidl_generator_traits::value_to_yaml(msg.camera, out);
    out << ", ";
  }

  // member: label
  {
    out << "label: ";
    rosidl_generator_traits::value_to_yaml(msg.label, out);
    out << ", ";
  }

  // member: context
  {
    out << "context: ";
    rosidl_generator_traits::value_to_yaml(msg.context, out);
    out << ", ";
  }

  // member: flare_colour
  {
    out << "flare_colour: ";
    rosidl_generator_traits::value_to_yaml(msg.flare_colour, out);
    out << ", ";
  }

  // member: position
  {
    out << "position: ";
    to_flow_style_yaml(msg.position, out);
    out << ", ";
  }

  // member: position_covariance
  {
    if (msg.position_covariance.size() == 0) {
      out << "position_covariance: []";
    } else {
      out << "position_covariance: [";
      size_t pending_items = msg.position_covariance.size();
      for (auto item : msg.position_covariance) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: pixel_u
  {
    out << "pixel_u: ";
    rosidl_generator_traits::value_to_yaml(msg.pixel_u, out);
    out << ", ";
  }

  // member: pixel_v
  {
    out << "pixel_v: ";
    rosidl_generator_traits::value_to_yaml(msg.pixel_v, out);
    out << ", ";
  }

  // member: pixel_radius
  {
    out << "pixel_radius: ";
    rosidl_generator_traits::value_to_yaml(msg.pixel_radius, out);
    out << ", ";
  }

  // member: confidence
  {
    out << "confidence: ";
    rosidl_generator_traits::value_to_yaml(msg.confidence, out);
    out << ", ";
  }

  // member: method
  {
    out << "method: ";
    rosidl_generator_traits::value_to_yaml(msg.method, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const BallObservation & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: observed_at
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "observed_at:\n";
    to_block_style_yaml(msg.observed_at, out, indentation + 2);
  }

  // member: camera
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "camera: ";
    rosidl_generator_traits::value_to_yaml(msg.camera, out);
    out << "\n";
  }

  // member: label
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "label: ";
    rosidl_generator_traits::value_to_yaml(msg.label, out);
    out << "\n";
  }

  // member: context
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "context: ";
    rosidl_generator_traits::value_to_yaml(msg.context, out);
    out << "\n";
  }

  // member: flare_colour
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "flare_colour: ";
    rosidl_generator_traits::value_to_yaml(msg.flare_colour, out);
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

  // member: position_covariance
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.position_covariance.size() == 0) {
      out << "position_covariance: []\n";
    } else {
      out << "position_covariance:\n";
      for (auto item : msg.position_covariance) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: pixel_u
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pixel_u: ";
    rosidl_generator_traits::value_to_yaml(msg.pixel_u, out);
    out << "\n";
  }

  // member: pixel_v
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pixel_v: ";
    rosidl_generator_traits::value_to_yaml(msg.pixel_v, out);
    out << "\n";
  }

  // member: pixel_radius
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pixel_radius: ";
    rosidl_generator_traits::value_to_yaml(msg.pixel_radius, out);
    out << "\n";
  }

  // member: confidence
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "confidence: ";
    rosidl_generator_traits::value_to_yaml(msg.confidence, out);
    out << "\n";
  }

  // member: method
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "method: ";
    rosidl_generator_traits::value_to_yaml(msg.method, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const BallObservation & msg, bool use_flow_style = false)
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
  const auv_nav_msgs::msg::BallObservation & msg,
  std::ostream & out, size_t indentation = 0)
{
  auv_nav_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use auv_nav_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const auv_nav_msgs::msg::BallObservation & msg)
{
  return auv_nav_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<auv_nav_msgs::msg::BallObservation>()
{
  return "auv_nav_msgs::msg::BallObservation";
}

template<>
inline const char * name<auv_nav_msgs::msg::BallObservation>()
{
  return "auv_nav_msgs/msg/BallObservation";
}

template<>
struct has_fixed_size<auv_nav_msgs::msg::BallObservation>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<auv_nav_msgs::msg::BallObservation>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<auv_nav_msgs::msg::BallObservation>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__TRAITS_HPP_
