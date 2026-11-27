// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from auv_nav_msgs:msg/BallObservation.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__STRUCT_H_
#define AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__STRUCT_H_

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
// Member 'camera'
// Member 'label'
// Member 'context'
// Member 'flare_colour'
// Member 'method'
#include "rosidl_runtime_c/string.h"
// Member 'position'
#include "geometry_msgs/msg/detail/point__struct.h"

/// Struct defined in msg/BallObservation in the package auv_nav_msgs.
/**
  * One ball observation from the separate ball-perception module (not the
  * three-class Flare/Gate/Drum detector). Position is metric, in base_link.
 */
typedef struct auv_nav_msgs__msg__BallObservation
{
  builtin_interfaces__msg__Time observed_at;
  /// front | down | back | up
  rosidl_runtime_c__String camera;
  /// payload_ball | golf_ball
  rosidl_runtime_c__String label;
  /// in_claw | in_drum | on_floor | on_flare | free | unknown
  rosidl_runtime_c__String context;
  /// golf balls: colour of the rod below (red|yellow|blue|unknown)
  rosidl_runtime_c__String flare_colour;
  /// base_link
  geometry_msgs__msg__Point position;
  double position_covariance[9];
  double pixel_u;
  double pixel_v;
  double pixel_radius;
  /// 0..1 evidence score (not a calibrated probability)
  double confidence;
  rosidl_runtime_c__String method;
} auv_nav_msgs__msg__BallObservation;

// Struct for a sequence of auv_nav_msgs__msg__BallObservation.
typedef struct auv_nav_msgs__msg__BallObservation__Sequence
{
  auv_nav_msgs__msg__BallObservation * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} auv_nav_msgs__msg__BallObservation__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__STRUCT_H_
