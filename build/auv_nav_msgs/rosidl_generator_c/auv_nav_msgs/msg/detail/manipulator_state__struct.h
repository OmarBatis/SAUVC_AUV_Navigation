// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from auv_nav_msgs:msg/ManipulatorState.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__STRUCT_H_
#define AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__STRUCT_H_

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
// Member 'finger_positions'
#include "rosidl_runtime_c/primitives_sequence.h"
// Member 'state'
// Member 'last_event'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/ManipulatorState in the package auv_nav_msgs.
/**
  * Caging-claw feedback. Only measured signals: joint feedback, the palm
  * presence switch and the down camera. No simulator-internal grasp state.
 */
typedef struct auv_nav_msgs__msg__ManipulatorState
{
  std_msgs__msg__Header header;
  /// measured stage position
  double extension;
  /// last commanded stage position
  double extension_command;
  /// measured finger joint positions
  rosidl_runtime_c__double__Sequence finger_positions;
  /// last commanded finger position
  double finger_command;
  bool fingers_closed;
  bool fingers_open;
  /// palm presence switch
  bool ball_present;
  /// down camera sees the ball at the tool point
  bool visual_possession;
  /// tool point currently visible to the down camera
  bool visual_check_available;
  /// commanded motion not progressing
  bool stalled;
  /// IDLE | MOVING | HOLDING_BALL | EMPTY | FAULT
  rosidl_runtime_c__String state;
  rosidl_runtime_c__String last_event;
} auv_nav_msgs__msg__ManipulatorState;

// Struct for a sequence of auv_nav_msgs__msg__ManipulatorState.
typedef struct auv_nav_msgs__msg__ManipulatorState__Sequence
{
  auv_nav_msgs__msg__ManipulatorState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} auv_nav_msgs__msg__ManipulatorState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AUV_NAV_MSGS__MSG__DETAIL__MANIPULATOR_STATE__STRUCT_H_
