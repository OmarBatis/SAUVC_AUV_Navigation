// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from auv_nav_msgs:msg/PingerEstimate.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "auv_nav_msgs/msg/detail/pinger_estimate__rosidl_typesupport_introspection_c.h"
#include "auv_nav_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "auv_nav_msgs/msg/detail/pinger_estimate__functions.h"
#include "auv_nav_msgs/msg/detail/pinger_estimate__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"
// Member `position`
#include "geometry_msgs/msg/point.h"
// Member `position`
#include "geometry_msgs/msg/detail/point__rosidl_typesupport_introspection_c.h"
// Member `reason`
#include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  auv_nav_msgs__msg__PingerEstimate__init(message_memory);
}

void auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_fini_function(void * message_memory)
{
  auv_nav_msgs__msg__PingerEstimate__fini(message_memory);
}

size_t auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__size_function__PingerEstimate__covariance(
  const void * untyped_member)
{
  (void)untyped_member;
  return 9;
}

const void * auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__get_const_function__PingerEstimate__covariance(
  const void * untyped_member, size_t index)
{
  const double * member =
    (const double *)(untyped_member);
  return &member[index];
}

void * auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__get_function__PingerEstimate__covariance(
  void * untyped_member, size_t index)
{
  double * member =
    (double *)(untyped_member);
  return &member[index];
}

void auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__fetch_function__PingerEstimate__covariance(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__get_const_function__PingerEstimate__covariance(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__assign_function__PingerEstimate__covariance(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__get_function__PingerEstimate__covariance(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

static rosidl_typesupport_introspection_c__MessageMember auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_message_member_array[7] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__PingerEstimate, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "valid",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__PingerEstimate, valid),  // bytes offset in struct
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
    offsetof(auv_nav_msgs__msg__PingerEstimate, position),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "covariance",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    9,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__PingerEstimate, covariance),  // bytes offset in struct
    NULL,  // default value
    auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__size_function__PingerEstimate__covariance,  // size() function pointer
    auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__get_const_function__PingerEstimate__covariance,  // get_const(index) function pointer
    auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__get_function__PingerEstimate__covariance,  // get(index) function pointer
    auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__fetch_function__PingerEstimate__covariance,  // fetch(index, &value) function pointer
    auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__assign_function__PingerEstimate__covariance,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "observations",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT32,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__PingerEstimate, observations),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "baseline_m",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__PingerEstimate, baseline_m),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "reason",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__PingerEstimate, reason),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_message_members = {
  "auv_nav_msgs__msg",  // message namespace
  "PingerEstimate",  // message name
  7,  // number of fields
  sizeof(auv_nav_msgs__msg__PingerEstimate),
  auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_message_member_array,  // message members
  auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_init_function,  // function to initialize message memory (memory has to be allocated)
  auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_message_type_support_handle = {
  0,
  &auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_auv_nav_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, auv_nav_msgs, msg, PingerEstimate)() {
  auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_message_member_array[2].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, geometry_msgs, msg, Point)();
  if (!auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_message_type_support_handle.typesupport_identifier) {
    auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &auv_nav_msgs__msg__PingerEstimate__rosidl_typesupport_introspection_c__PingerEstimate_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
