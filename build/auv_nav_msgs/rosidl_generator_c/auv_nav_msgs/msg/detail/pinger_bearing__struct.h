// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from auv_nav_msgs:msg/PingerBearing.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__PINGER_BEARING__STRUCT_H_
#define AUV_NAV_MSGS__MSG__DETAIL__PINGER_BEARING__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'direction'
#include "geometry_msgs/msg/detail/vector3__struct.h"
// Member 'reason'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/PingerBearing in the package auv_nav_msgs.
typedef struct auv_nav_msgs__msg__PingerBearing
{
  std_msgs__msg__Header header;
  bool valid;
  float frequency_hz;
  float snr_db;
  geometry_msgs__msg__Vector3 direction;
  float angular_std_rad;
  rosidl_runtime_c__String reason;
} auv_nav_msgs__msg__PingerBearing;

// Struct for a sequence of auv_nav_msgs__msg__PingerBearing.
typedef struct auv_nav_msgs__msg__PingerBearing__Sequence
{
  auv_nav_msgs__msg__PingerBearing * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} auv_nav_msgs__msg__PingerBearing__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AUV_NAV_MSGS__MSG__DETAIL__PINGER_BEARING__STRUCT_H_
