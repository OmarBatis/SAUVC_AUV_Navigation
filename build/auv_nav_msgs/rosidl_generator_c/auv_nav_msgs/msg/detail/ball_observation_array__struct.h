// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from auv_nav_msgs:msg/BallObservationArray.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__STRUCT_H_
#define AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__STRUCT_H_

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
// Member 'balls'
#include "auv_nav_msgs/msg/detail/ball_observation__struct.h"

/// Struct defined in msg/BallObservationArray in the package auv_nav_msgs.
typedef struct auv_nav_msgs__msg__BallObservationArray
{
  std_msgs__msg__Header header;
  auv_nav_msgs__msg__BallObservation__Sequence balls;
} auv_nav_msgs__msg__BallObservationArray;

// Struct for a sequence of auv_nav_msgs__msg__BallObservationArray.
typedef struct auv_nav_msgs__msg__BallObservationArray__Sequence
{
  auv_nav_msgs__msg__BallObservationArray * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} auv_nav_msgs__msg__BallObservationArray__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION_ARRAY__STRUCT_H_
