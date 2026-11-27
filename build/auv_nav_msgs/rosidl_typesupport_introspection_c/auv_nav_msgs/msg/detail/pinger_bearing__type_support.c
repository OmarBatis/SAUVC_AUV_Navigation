// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from auv_nav_msgs:msg/PingerBearing.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "auv_nav_msgs/msg/detail/pinger_bearing__rosidl_typesupport_introspection_c.h"
#include "auv_nav_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "auv_nav_msgs/msg/detail/pinger_bearing__functions.h"
#include "auv_nav_msgs/msg/detail/pinger_bearing__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"
// Member `direction`
#include "geometry_msgs/msg/vector3.h"
// Member `direction`
#include "geometry_msgs/msg/detail/vector3__rosidl_typesupport_introspection_c.h"
// Member `reason`
#include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  auv_nav_msgs__msg__PingerBearing__init(message_memory);
}

void auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_fini_function(void * message_memory)
{
  auv_nav_msgs__msg__PingerBearing__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_message_member_array[7] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__PingerBearing, header),  // bytes offset in struct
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
    offsetof(auv_nav_msgs__msg__PingerBearing, valid),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "frequency_hz",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__PingerBearing, frequency_hz),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "snr_db",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__PingerBearing, snr_db),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "direction",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__PingerBearing, direction),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "angular_std_rad",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__PingerBearing, angular_std_rad),  // bytes offset in struct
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
    offsetof(auv_nav_msgs__msg__PingerBearing, reason),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_message_members = {
  "auv_nav_msgs__msg",  // message namespace
  "PingerBearing",  // message name
  7,  // number of fields
  sizeof(auv_nav_msgs__msg__PingerBearing),
  auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_message_member_array,  // message members
  auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_init_function,  // function to initialize message memory (memory has to be allocated)
  auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_message_type_support_handle = {
  0,
  &auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_auv_nav_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, auv_nav_msgs, msg, PingerBearing)() {
  auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_message_member_array[4].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, geometry_msgs, msg, Vector3)();
  if (!auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_message_type_support_handle.typesupport_identifier) {
    auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &auv_nav_msgs__msg__PingerBearing__rosidl_typesupport_introspection_c__PingerBearing_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
