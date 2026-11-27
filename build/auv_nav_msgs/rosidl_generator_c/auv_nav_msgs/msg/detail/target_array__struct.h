// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from auv_nav_msgs:msg/TargetArray.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__TARGET_ARRAY__STRUCT_H_
#define AUV_NAV_MSGS__MSG__DETAIL__TARGET_ARRAY__STRUCT_H_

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
// Member 'targets'
#include "auv_nav_msgs/msg/detail/target__struct.h"

/// Struct defined in msg/TargetArray in the package auv_nav_msgs.
typedef struct auv_nav_msgs__msg__TargetArray
{
  std_msgs__msg__Header header;
  auv_nav_msgs__msg__Target__Sequence targets;
} auv_nav_msgs__msg__TargetArray;

// Struct for a sequence of auv_nav_msgs__msg__TargetArray.
typedef struct auv_nav_msgs__msg__TargetArray__Sequence
{
  auv_nav_msgs__msg__TargetArray * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} auv_nav_msgs__msg__TargetArray__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AUV_NAV_MSGS__MSG__DETAIL__TARGET_ARRAY__STRUCT_H_
