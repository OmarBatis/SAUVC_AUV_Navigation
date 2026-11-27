// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from auv_nav_msgs:msg/BallObservation.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "auv_nav_msgs/msg/detail/ball_observation__rosidl_typesupport_introspection_c.h"
#include "auv_nav_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "auv_nav_msgs/msg/detail/ball_observation__functions.h"
#include "auv_nav_msgs/msg/detail/ball_observation__struct.h"


// Include directives for member types
// Member `observed_at`
#include "builtin_interfaces/msg/time.h"
// Member `observed_at`
#include "builtin_interfaces/msg/detail/time__rosidl_typesupport_introspection_c.h"
// Member `camera`
// Member `label`
// Member `context`
// Member `flare_colour`
// Member `method`
#include "rosidl_runtime_c/string_functions.h"
// Member `position`
#include "geometry_msgs/msg/point.h"
// Member `position`
#include "geometry_msgs/msg/detail/point__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  auv_nav_msgs__msg__BallObservation__init(message_memory);
}

void auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_fini_function(void * message_memory)
{
  auv_nav_msgs__msg__BallObservation__fini(message_memory);
}

size_t auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__size_function__BallObservation__position_covariance(
  const void * untyped_member)
{
  (void)untyped_member;
  return 9;
}

const void * auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__get_const_function__BallObservation__position_covariance(
  const void * untyped_member, size_t index)
{
  const double * member =
    (const double *)(untyped_member);
  return &member[index];
}

void * auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__get_function__BallObservation__position_covariance(
  void * untyped_member, size_t index)
{
  double * member =
    (double *)(untyped_member);
  return &member[index];
}

void auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__fetch_function__BallObservation__position_covariance(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__get_const_function__BallObservation__position_covariance(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__assign_function__BallObservation__position_covariance(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__get_function__BallObservation__position_covariance(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

static rosidl_typesupport_introspection_c__MessageMember auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_message_member_array[12] = {
  {
    "observed_at",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, observed_at),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "camera",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, camera),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "label",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, label),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "context",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, context),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "flare_colour",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, flare_colour),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "position",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, position),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "position_covariance",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    9,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, position_covariance),  // bytes offset in struct
    NULL,  // default value
    auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__size_function__BallObservation__position_covariance,  // size() function pointer
    auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__get_const_function__BallObservation__position_covariance,  // get_const(index) function pointer
    auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__get_function__BallObservation__position_covariance,  // get(index) function pointer
    auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__fetch_function__BallObservation__position_covariance,  // fetch(index, &value) function pointer
    auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__assign_function__BallObservation__position_covariance,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "pixel_u",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, pixel_u),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "pixel_v",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, pixel_v),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "pixel_radius",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, pixel_radius),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "confidence",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, confidence),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "method",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__BallObservation, method),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_message_members = {
  "auv_nav_msgs__msg",  // message namespace
  "BallObservation",  // message name
  12,  // number of fields
  sizeof(auv_nav_msgs__msg__BallObservation),
  auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_message_member_array,  // message members
  auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_init_function,  // function to initialize message memory (memory has to be allocated)
  auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_message_type_support_handle = {
  0,
  &auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_auv_nav_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, auv_nav_msgs, msg, BallObservation)() {
  auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, builtin_interfaces, msg, Time)();
  auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_message_member_array[5].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, geometry_msgs, msg, Point)();
  if (!auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_message_type_support_handle.typesupport_identifier) {
    auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &auv_nav_msgs__msg__BallObservation__rosidl_typesupport_introspection_c__BallObservation_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
