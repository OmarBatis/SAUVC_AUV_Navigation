// generated from rosidl_typesupport_fastrtps_cpp/resource/idl__rosidl_typesupport_fastrtps_cpp.hpp.em
// with input from auv_nav_msgs:msg/BallObservationArray.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_

#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_interface/macros.h"
#include "auv_nav_msgs/msg/rosidl_typesupport_fastrtps_cpp__visibility_control.h"
#include "auv_nav_msgs/msg/detail/ball_observation_array__struct.hpp"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

#include "fastcdr/Cdr.h"

namespace auv_nav_msgs
{

namespace msg
{

namespace typesupport_fastrtps_cpp
{

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_auv_nav_msgs
cdr_serialize(
  const auv_nav_msgs::msg::BallObservationArray & ros_message,
  eprosima::fastcdr::Cdr & cdr);

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_auv_nav_msgs
cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  auv_nav_msgs::msg::BallObservationArray & ros_message);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_auv_nav_msgs
get_serialized_size(
  const auv_nav_msgs::msg::BallObservationArray & ros_message,
  size_t current_alignment);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_auv_nav_msgs
max_serialized_size_BallObservationArray(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

}  // namespace typesupport_fastrtps_cpp

}  // namespace msg

}  // namespace auv_nav_msgs

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_auv_nav_msgs
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, auv_nav_msgs, msg, BallObservationArray)();

#ifdef __cplusplus
}
#endif

#endif  // AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_
