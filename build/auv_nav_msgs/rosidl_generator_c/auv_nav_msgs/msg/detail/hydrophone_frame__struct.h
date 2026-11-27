// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from auv_nav_msgs:msg/HydrophoneFrame.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__STRUCT_H_
#define AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__STRUCT_H_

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
// Member 'samples'
#include "rosidl_runtime_c/primitives_sequence.h"

/// Struct defined in msg/HydrophoneFrame in the package auv_nav_msgs.
/**
  * Channel-major, synchronized float PCM. No source ID or ground-truth location.
 */
typedef struct auv_nav_msgs__msg__HydrophoneFrame
{
  std_msgs__msg__Header header;
  float sample_rate;
  uint16_t channels;
  uint32_t samples_per_channel;
  rosidl_runtime_c__float__Sequence samples;
} auv_nav_msgs__msg__HydrophoneFrame;

// Struct for a sequence of auv_nav_msgs__msg__HydrophoneFrame.
typedef struct auv_nav_msgs__msg__HydrophoneFrame__Sequence
{
  auv_nav_msgs__msg__HydrophoneFrame * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} auv_nav_msgs__msg__HydrophoneFrame__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AUV_NAV_MSGS__MSG__DETAIL__HYDROPHONE_FRAME__STRUCT_H_
