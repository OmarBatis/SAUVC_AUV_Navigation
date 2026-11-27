// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from auv_nav_msgs:msg/Target.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__TARGET__STRUCT_H_
#define AUV_NAV_MSGS__MSG__DETAIL__TARGET__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'observed_at'
#include "builtin_interfaces/msg/detail/time__struct.h"
// Member 'label'
// Member 'camera'
// Member 'method'
#include "rosidl_runtime_c/string.h"
// Member 'position'
#include "geometry_msgs/msg/detail/point__struct.h"
// Member 'normal'
#include "geometry_msgs/msg/detail/vector3__struct.h"

/// Struct defined in msg/Target in the package auv_nav_msgs.
/**
  * Geometry is expressed in TargetArray.header.frame_id; SI units.
 */
typedef struct auv_nav_msgs__msg__Target
{
  builtin_interfaces__msg__Time observed_at;
  uint32_t track_id;
  uint16_t hits;
  uint8_t class_id;
  rosidl_runtime_c__String label;
  float confidence;
  /// Euclidean camera-to-target range when last observed, in metres.
  float range_from_camera;
  geometry_msgs__msg__Point position;
  double position_covariance[9];
  geometry_msgs__msg__Vector3 normal;
  bool normal_valid;
  float radius;
  float height;
  rosidl_runtime_c__String camera;
  rosidl_runtime_c__String method;
} auv_nav_msgs__msg__Target;

// Struct for a sequence of auv_nav_msgs__msg__Target.
typedef struct auv_nav_msgs__msg__Target__Sequence
{
  auv_nav_msgs__msg__Target * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} auv_nav_msgs__msg__Target__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AUV_NAV_MSGS__MSG__DETAIL__TARGET__STRUCT_H_
