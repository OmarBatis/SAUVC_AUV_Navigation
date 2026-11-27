// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from auv_nav_msgs:msg/TargetArray.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "auv_nav_msgs/msg/detail/target_array__rosidl_typesupport_introspection_c.h"
#include "auv_nav_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "auv_nav_msgs/msg/detail/target_array__functions.h"
#include "auv_nav_msgs/msg/detail/target_array__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"
// Member `targets`
#include "auv_nav_msgs/msg/target.h"
// Member `targets`
#include "auv_nav_msgs/msg/detail/target__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  auv_nav_msgs__msg__TargetArray__init(message_memory);
}

void auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_fini_function(void * message_memory)
{
  auv_nav_msgs__msg__TargetArray__fini(message_memory);
}

size_t auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__size_function__TargetArray__targets(
  const void * untyped_member)
{
  const auv_nav_msgs__msg__Target__Sequence * member =
    (const auv_nav_msgs__msg__Target__Sequence *)(untyped_member);
  return member->size;
}

const void * auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__get_const_function__TargetArray__targets(
  const void * untyped_member, size_t index)
{
  const auv_nav_msgs__msg__Target__Sequence * member =
    (const auv_nav_msgs__msg__Target__Sequence *)(untyped_member);
  return &member->data[index];
}

void * auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__get_function__TargetArray__targets(
  void * untyped_member, size_t index)
{
  auv_nav_msgs__msg__Target__Sequence * member =
    (auv_nav_msgs__msg__Target__Sequence *)(untyped_member);
  return &member->data[index];
}

void auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__fetch_function__TargetArray__targets(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auv_nav_msgs__msg__Target * item =
    ((const auv_nav_msgs__msg__Target *)
    auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__get_const_function__TargetArray__targets(untyped_member, index));
  auv_nav_msgs__msg__Target * value =
    (auv_nav_msgs__msg__Target *)(untyped_value);
  *value = *item;
}

void auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__assign_function__TargetArray__targets(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auv_nav_msgs__msg__Target * item =
    ((auv_nav_msgs__msg__Target *)
    auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__get_function__TargetArray__targets(untyped_member, index));
  const auv_nav_msgs__msg__Target * value =
    (const auv_nav_msgs__msg__Target *)(untyped_value);
  *item = *value;
}

bool auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__resize_function__TargetArray__targets(
  void * untyped_member, size_t size)
{
  auv_nav_msgs__msg__Target__Sequence * member =
    (auv_nav_msgs__msg__Target__Sequence *)(untyped_member);
  auv_nav_msgs__msg__Target__Sequence__fini(member);
  return auv_nav_msgs__msg__Target__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_message_member_array[2] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__TargetArray, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "targets",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs__msg__TargetArray, targets),  // bytes offset in struct
    NULL,  // default value
    auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__size_function__TargetArray__targets,  // size() function pointer
    auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__get_const_function__TargetArray__targets,  // get_const(index) function pointer
    auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__get_function__TargetArray__targets,  // get(index) function pointer
    auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__fetch_function__TargetArray__targets,  // fetch(index, &value) function pointer
    auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__assign_function__TargetArray__targets,  // assign(index, value) function pointer
    auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__resize_function__TargetArray__targets  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_message_members = {
  "auv_nav_msgs__msg",  // message namespace
  "TargetArray",  // message name
  2,  // number of fields
  sizeof(auv_nav_msgs__msg__TargetArray),
  auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_message_member_array,  // message members
  auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_init_function,  // function to initialize message memory (memory has to be allocated)
  auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_message_type_support_handle = {
  0,
  &auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_auv_nav_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, auv_nav_msgs, msg, TargetArray)() {
  auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_message_member_array[1].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, auv_nav_msgs, msg, Target)();
  if (!auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_message_type_support_handle.typesupport_identifier) {
    auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &auv_nav_msgs__msg__TargetArray__rosidl_typesupport_introspection_c__TargetArray_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
