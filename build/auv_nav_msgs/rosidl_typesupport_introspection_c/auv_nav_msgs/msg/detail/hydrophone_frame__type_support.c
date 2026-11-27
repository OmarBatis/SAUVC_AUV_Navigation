// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from auv_nav_msgs:msg/HydrophoneFrame.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "auv_nav_msgs/msg/detail/hydrophone_frame__rosidl_typesupport_introspection_c.h"
#include "auv_nav_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "auv_nav_msgs/msg/detail/hydrophone_frame__functions.h"
#include "auv_nav_msgs/msg/detail/hydrophone_frame__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"
// Member `samples`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  auv_nav_msgs__msg__HydrophoneFrame__init(message_memory);
}

void auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_fini_function(void * message_memory)
{
  auv_nav_msgs__msg__HydrophoneFrame__fini(message_memory);
}

size_t auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__size_function__HydrophoneFrame__samples(
  const void * untyped_member)
{
  const rosidl_runtime_c__float__Sequence * member =
    (const rosidl_runtime_c__float__Sequence *)(untyped_member);
  return member->size;
}

const void * auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__get_const_function__HydrophoneFrame__samples(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__float__Sequence * member =
    (const rosidl_runtime_c__float__Sequence *)(untyped_member);
  return &member->data[index];
}

void * auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__get_function__HydrophoneFrame__samples(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__float__Sequence * member =
    (rosidl_runtime_c__float__Sequence *)(untyped_member);
  return &member->data[index];
}

void auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__fetch_function__HydrophoneFrame__samples(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const float * item =
    ((const float *)
    auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__get_const_function__HydrophoneFrame__samples(untyped_member, index));
  float * value =
    (float *)(untyped_value);
  *value = *item;
}

void auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__assign_function__HydrophoneFrame__samples(
  void * untyped_member, size_t index, const void * untyped_value)
{
  float * item =
    ((float *)
    auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__get_function__HydrophoneFrame__samples(untyped_member, index));
  const float * value =
    (const float *)(untyped_value);
  *item = *value;
}

bool auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__resize_function__HydrophoneFrame__samples(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__float__Sequence * member =
    (rosidl_runtime_c__float__Sequence *)(untyped_member);
  rosidl_runtime_c__float__Sequence__fini(member);
  return rosidl_runtime_c__float__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_message_member_array[5] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__HydrophoneFrame, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "sample_rate",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__HydrophoneFrame, sample_rate),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "channels",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT16,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__HydrophoneFrame, channels),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "samples_per_channel",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT32,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__HydrophoneFrame, samples_per_channel),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "samples",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__HydrophoneFrame, samples),  // bytes offset in struct
    NULL,  // default value
    auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__size_function__HydrophoneFrame__samples,  // size() function pointer
    auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__get_const_function__HydrophoneFrame__samples,  // get_const(index) function pointer
    auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__get_function__HydrophoneFrame__samples,  // get(index) function pointer
    auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__fetch_function__HydrophoneFrame__samples,  // fetch(index, &value) function pointer
    auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__assign_function__HydrophoneFrame__samples,  // assign(index, value) function pointer
    auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__resize_function__HydrophoneFrame__samples  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_message_members = {
  "auv_nav_msgs__msg",  // message namespace
  "HydrophoneFrame",  // message name
  5,  // number of fields
  sizeof(auv_nav_msgs__msg__HydrophoneFrame),
  auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_message_member_array,  // message members
  auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_init_function,  // function to initialize message memory (memory has to be allocated)
  auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_message_type_support_handle = {
  0,
  &auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_auv_nav_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, auv_nav_msgs, msg, HydrophoneFrame)() {
  auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  if (!auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_message_type_support_handle.typesupport_identifier) {
    auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &auv_nav_msgs__msg__HydrophoneFrame__rosidl_typesupport_introspection_c__HydrophoneFrame_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
