// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from auv_nav_msgs:msg/ManipulatorState.idl
// generated code does not contain a copyright notice
#include "auv_nav_msgs/msg/detail/manipulator_state__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "auv_nav_msgs/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "auv_nav_msgs/msg/detail/manipulator_state__struct.h"
#include "auv_nav_msgs/msg/detail/manipulator_state__functions.h"
#include "fastcdr/Cdr.h"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

// includes and forward declarations of message dependencies and their conversion functions

#if defined(__cplusplus)
extern "C"
{
#endif

#include "rosidl_runtime_c/primitives_sequence.h"  // finger_positions
#include "rosidl_runtime_c/primitives_sequence_functions.h"  // finger_positions
#include "rosidl_runtime_c/string.h"  // last_event, state
#include "rosidl_runtime_c/string_functions.h"  // last_event, state
#include "std_msgs/msg/detail/header__functions.h"  // header

// forward declare type support functions
ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_auv_nav_msgs
size_t get_serialized_size_std_msgs__msg__Header(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_auv_nav_msgs
size_t max_serialized_size_std_msgs__msg__Header(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_auv_nav_msgs
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, std_msgs, msg, Header)();


using _ManipulatorState__ros_msg_type = auv_nav_msgs__msg__ManipulatorState;

static bool _ManipulatorState__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const _ManipulatorState__ros_msg_type * ros_message = static_cast<const _ManipulatorState__ros_msg_type *>(untyped_ros_message);
  // Field name: header
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, std_msgs, msg, Header
      )()->data);
    if (!callbacks->cdr_serialize(
        &ros_message->header, cdr))
    {
      return false;
    }
  }

  // Field name: extension
  {
    cdr << ros_message->extension;
  }

  // Field name: extension_command
  {
    cdr << ros_message->extension_command;
  }

  // Field name: finger_positions
  {
    size_t size = ros_message->finger_positions.size;
    auto array_ptr = ros_message->finger_positions.data;
    cdr << static_cast<uint32_t>(size);
    cdr.serializeArray(array_ptr, size);
  }

  // Field name: finger_command
  {
    cdr << ros_message->finger_command;
  }

  // Field name: fingers_closed
  {
    cdr << (ros_message->fingers_closed ? true : false);
  }

  // Field name: fingers_open
  {
    cdr << (ros_message->fingers_open ? true : false);
  }

  // Field name: ball_present
  {
    cdr << (ros_message->ball_present ? true : false);
  }

  // Field name: visual_possession
  {
    cdr << (ros_message->visual_possession ? true : false);
  }

  // Field name: visual_check_available
  {
    cdr << (ros_message->visual_check_available ? true : false);
  }

  // Field name: stalled
  {
    cdr << (ros_message->stalled ? true : false);
  }

  // Field name: state
  {
    const rosidl_runtime_c__String * str = &ros_message->state;
    if (str->capacity == 0 || str->capacity <= str->size) {
      fprintf(stderr, "string capacity not greater than size\n");
      return false;
    }
    if (str->data[str->size] != '\0') {
      fprintf(stderr, "string not null-terminated\n");
      return false;
    }
    cdr << str->data;
  }

  // Field name: last_event
  {
    const rosidl_runtime_c__String * str = &ros_message->last_event;
    if (str->capacity == 0 || str->capacity <= str->size) {
      fprintf(stderr, "string capacity not greater than size\n");
      return false;
    }
    if (str->data[str->size] != '\0') {
      fprintf(stderr, "string not null-terminated\n");
      return false;
    }
    cdr << str->data;
  }

  return true;
}

static bool _ManipulatorState__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  _ManipulatorState__ros_msg_type * ros_message = static_cast<_ManipulatorState__ros_msg_type *>(untyped_ros_message);
  // Field name: header
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, std_msgs, msg, Header
      )()->data);
    if (!callbacks->cdr_deserialize(
        cdr, &ros_message->header))
    {
      return false;
    }
  }

  // Field name: extension
  {
    cdr >> ros_message->extension;
  }

  // Field name: extension_command
  {
    cdr >> ros_message->extension_command;
  }

  // Field name: finger_positions
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);

    // Check there are at least 'size' remaining bytes in the CDR stream before resizing
    auto old_state = cdr.getState();
    bool correct_size = cdr.jump(size);
    cdr.setState(old_state);
    if (!correct_size) {
      fprintf(stderr, "sequence size exceeds remaining buffer\n");
      return false;
    }

    if (ros_message->finger_positions.data) {
      rosidl_runtime_c__double__Sequence__fini(&ros_message->finger_positions);
    }
    if (!rosidl_runtime_c__double__Sequence__init(&ros_message->finger_positions, size)) {
      fprintf(stderr, "failed to create array for field 'finger_positions'");
      return false;
    }
    auto array_ptr = ros_message->finger_positions.data;
    cdr.deserializeArray(array_ptr, size);
  }

  // Field name: finger_command
  {
    cdr >> ros_message->finger_command;
  }

  // Field name: fingers_closed
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->fingers_closed = tmp ? true : false;
  }

  // Field name: fingers_open
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->fingers_open = tmp ? true : false;
  }

  // Field name: ball_present
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->ball_present = tmp ? true : false;
  }

  // Field name: visual_possession
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->visual_possession = tmp ? true : false;
  }

  // Field name: visual_check_available
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->visual_check_available = tmp ? true : false;
  }

  // Field name: stalled
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->stalled = tmp ? true : false;
  }

  // Field name: state
  {
    std::string tmp;
    cdr >> tmp;
    if (!ros_message->state.data) {
      rosidl_runtime_c__String__init(&ros_message->state);
    }
    bool succeeded = rosidl_runtime_c__String__assign(
      &ros_message->state,
      tmp.c_str());
    if (!succeeded) {
      fprintf(stderr, "failed to assign string into field 'state'\n");
      return false;
    }
  }

  // Field name: last_event
  {
    std::string tmp;
    cdr >> tmp;
    if (!ros_message->last_event.data) {
      rosidl_runtime_c__String__init(&ros_message->last_event);
    }
    bool succeeded = rosidl_runtime_c__String__assign(
      &ros_message->last_event,
      tmp.c_str());
    if (!succeeded) {
      fprintf(stderr, "failed to assign string into field 'last_event'\n");
      return false;
    }
  }

  return true;
}  // NOLINT(readability/fn_size)

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_auv_nav_msgs
size_t get_serialized_size_auv_nav_msgs__msg__ManipulatorState(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _ManipulatorState__ros_msg_type * ros_message = static_cast<const _ManipulatorState__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // field.name header

  current_alignment += get_serialized_size_std_msgs__msg__Header(
    &(ros_message->header), current_alignment);
  // field.name extension
  {
    size_t item_size = sizeof(ros_message->extension);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name extension_command
  {
    size_t item_size = sizeof(ros_message->extension_command);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name finger_positions
  {
    size_t array_size = ros_message->finger_positions.size;
    auto array_ptr = ros_message->finger_positions.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name finger_command
  {
    size_t item_size = sizeof(ros_message->finger_command);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name fingers_closed
  {
    size_t item_size = sizeof(ros_message->fingers_closed);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name fingers_open
  {
    size_t item_size = sizeof(ros_message->fingers_open);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name ball_present
  {
    size_t item_size = sizeof(ros_message->ball_present);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name visual_possession
  {
    size_t item_size = sizeof(ros_message->visual_possession);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name visual_check_available
  {
    size_t item_size = sizeof(ros_message->visual_check_available);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name stalled
  {
    size_t item_size = sizeof(ros_message->stalled);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name state
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message->state.size + 1);
  // field.name last_event
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message->last_event.size + 1);

  return current_alignment - initial_alignment;
}

static uint32_t _ManipulatorState__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_auv_nav_msgs__msg__ManipulatorState(
      untyped_ros_message, 0));
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_auv_nav_msgs
size_t max_serialized_size_auv_nav_msgs__msg__ManipulatorState(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;

  // member: header
  {
    size_t array_size = 1;


    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size;
      inner_size =
        max_serialized_size_std_msgs__msg__Header(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }
  // member: extension
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: extension_command
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: finger_positions
  {
    size_t array_size = 0;
    full_bounded = false;
    is_plain = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: finger_command
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: fingers_closed
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: fingers_open
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: ball_present
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: visual_possession
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: visual_check_available
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: stalled
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: state
  {
    size_t array_size = 1;

    full_bounded = false;
    is_plain = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }
  // member: last_event
  {
    size_t array_size = 1;

    full_bounded = false;
    is_plain = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = auv_nav_msgs__msg__ManipulatorState;
    is_plain =
      (
      offsetof(DataType, last_event) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static size_t _ManipulatorState__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_auv_nav_msgs__msg__ManipulatorState(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_ManipulatorState = {
  "auv_nav_msgs::msg",
  "ManipulatorState",
  _ManipulatorState__cdr_serialize,
  _ManipulatorState__cdr_deserialize,
  _ManipulatorState__get_serialized_size,
  _ManipulatorState__max_serialized_size
};

static rosidl_message_type_support_t _ManipulatorState__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_ManipulatorState,
  get_message_typesupport_handle_function,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, auv_nav_msgs, msg, ManipulatorState)() {
  return &_ManipulatorState__type_support;
}

#if defined(__cplusplus)
}
#endif
