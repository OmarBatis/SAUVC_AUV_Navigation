// generated from rosidl_typesupport_fastrtps_cpp/resource/idl__type_support.cpp.em
// with input from auv_nav_msgs:msg/ManipulatorState.idl
// generated code does not contain a copyright notice
#include "auv_nav_msgs/msg/detail/manipulator_state__rosidl_typesupport_fastrtps_cpp.hpp"
#include "auv_nav_msgs/msg/detail/manipulator_state__struct.hpp"

#include <limits>
#include <stdexcept>
#include <string>
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_fastrtps_cpp/identifier.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_fastrtps_cpp/wstring_conversion.hpp"
#include "fastcdr/Cdr.h"


// forward declaration of message dependencies and their conversion functions
namespace std_msgs
{
namespace msg
{
namespace typesupport_fastrtps_cpp
{
bool cdr_serialize(
  const std_msgs::msg::Header &,
  eprosima::fastcdr::Cdr &);
bool cdr_deserialize(
  eprosima::fastcdr::Cdr &,
  std_msgs::msg::Header &);
size_t get_serialized_size(
  const std_msgs::msg::Header &,
  size_t current_alignment);
size_t
max_serialized_size_Header(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);
}  // namespace typesupport_fastrtps_cpp
}  // namespace msg
}  // namespace std_msgs


namespace auv_nav_msgs
{

namespace msg
{

namespace typesupport_fastrtps_cpp
{

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_auv_nav_msgs
cdr_serialize(
  const auv_nav_msgs::msg::ManipulatorState & ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Member: header
  std_msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(
    ros_message.header,
    cdr);
  // Member: extension
  cdr << ros_message.extension;
  // Member: extension_command
  cdr << ros_message.extension_command;
  // Member: finger_positions
  {
    cdr << ros_message.finger_positions;
  }
  // Member: finger_command
  cdr << ros_message.finger_command;
  // Member: fingers_closed
  cdr << (ros_message.fingers_closed ? true : false);
  // Member: fingers_open
  cdr << (ros_message.fingers_open ? true : false);
  // Member: ball_present
  cdr << (ros_message.ball_present ? true : false);
  // Member: visual_possession
  cdr << (ros_message.visual_possession ? true : false);
  // Member: visual_check_available
  cdr << (ros_message.visual_check_available ? true : false);
  // Member: stalled
  cdr << (ros_message.stalled ? true : false);
  // Member: state
  cdr << ros_message.state;
  // Member: last_event
  cdr << ros_message.last_event;
  return true;
}

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_auv_nav_msgs
cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  auv_nav_msgs::msg::ManipulatorState & ros_message)
{
  // Member: header
  std_msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(
    cdr, ros_message.header);

  // Member: extension
  cdr >> ros_message.extension;

  // Member: extension_command
  cdr >> ros_message.extension_command;

  // Member: finger_positions
  {
    cdr >> ros_message.finger_positions;
  }

  // Member: finger_command
  cdr >> ros_message.finger_command;

  // Member: fingers_closed
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.fingers_closed = tmp ? true : false;
  }

  // Member: fingers_open
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.fingers_open = tmp ? true : false;
  }

  // Member: ball_present
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.ball_present = tmp ? true : false;
  }

  // Member: visual_possession
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.visual_possession = tmp ? true : false;
  }

  // Member: visual_check_available
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.visual_check_available = tmp ? true : false;
  }

  // Member: stalled
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message.stalled = tmp ? true : false;
  }

  // Member: state
  cdr >> ros_message.state;

  // Member: last_event
  cdr >> ros_message.last_event;

  return true;
}  // NOLINT(readability/fn_size)

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_auv_nav_msgs
get_serialized_size(
  const auv_nav_msgs::msg::ManipulatorState & ros_message,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Member: header

  current_alignment +=
    std_msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(
    ros_message.header, current_alignment);
  // Member: extension
  {
    size_t item_size = sizeof(ros_message.extension);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: extension_command
  {
    size_t item_size = sizeof(ros_message.extension_command);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: finger_positions
  {
    size_t array_size = ros_message.finger_positions.size();

    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    size_t item_size = sizeof(ros_message.finger_positions[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: finger_command
  {
    size_t item_size = sizeof(ros_message.finger_command);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: fingers_closed
  {
    size_t item_size = sizeof(ros_message.fingers_closed);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: fingers_open
  {
    size_t item_size = sizeof(ros_message.fingers_open);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: ball_present
  {
    size_t item_size = sizeof(ros_message.ball_present);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: visual_possession
  {
    size_t item_size = sizeof(ros_message.visual_possession);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: visual_check_available
  {
    size_t item_size = sizeof(ros_message.visual_check_available);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: stalled
  {
    size_t item_size = sizeof(ros_message.stalled);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // Member: state
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message.state.size() + 1);
  // Member: last_event
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message.last_event.size() + 1);

  return current_alignment - initial_alignment;
}

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_auv_nav_msgs
max_serialized_size_ManipulatorState(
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


  // Member: header
  {
    size_t array_size = 1;


    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size =
        std_msgs::msg::typesupport_fastrtps_cpp::max_serialized_size_Header(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Member: extension
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: extension_command
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: finger_positions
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

  // Member: finger_command
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Member: fingers_closed
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: fingers_open
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: ball_present
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: visual_possession
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: visual_check_available
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: stalled
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Member: state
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

  // Member: last_event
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
    using DataType = auv_nav_msgs::msg::ManipulatorState;
    is_plain =
      (
      offsetof(DataType, last_event) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static bool _ManipulatorState__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  auto typed_message =
    static_cast<const auv_nav_msgs::msg::ManipulatorState *>(
    untyped_ros_message);
  return cdr_serialize(*typed_message, cdr);
}

static bool _ManipulatorState__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  auto typed_message =
    static_cast<auv_nav_msgs::msg::ManipulatorState *>(
    untyped_ros_message);
  return cdr_deserialize(cdr, *typed_message);
}

static uint32_t _ManipulatorState__get_serialized_size(
  const void * untyped_ros_message)
{
  auto typed_message =
    static_cast<const auv_nav_msgs::msg::ManipulatorState *>(
    untyped_ros_message);
  return static_cast<uint32_t>(get_serialized_size(*typed_message, 0));
}

static size_t _ManipulatorState__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_ManipulatorState(full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}

static message_type_support_callbacks_t _ManipulatorState__callbacks = {
  "auv_nav_msgs::msg",
  "ManipulatorState",
  _ManipulatorState__cdr_serialize,
  _ManipulatorState__cdr_deserialize,
  _ManipulatorState__get_serialized_size,
  _ManipulatorState__max_serialized_size
};

static rosidl_message_type_support_t _ManipulatorState__handle = {
  rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
  &_ManipulatorState__callbacks,
  get_message_typesupport_handle_function,
};

}  // namespace typesupport_fastrtps_cpp

}  // namespace msg

}  // namespace auv_nav_msgs

namespace rosidl_typesupport_fastrtps_cpp
{

template<>
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_EXPORT_auv_nav_msgs
const rosidl_message_type_support_t *
get_message_type_support_handle<auv_nav_msgs::msg::ManipulatorState>()
{
  return &auv_nav_msgs::msg::typesupport_fastrtps_cpp::_ManipulatorState__handle;
}

}  // namespace rosidl_typesupport_fastrtps_cpp

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, auv_nav_msgs, msg, ManipulatorState)() {
  return &auv_nav_msgs::msg::typesupport_fastrtps_cpp::_ManipulatorState__handle;
}

#ifdef __cplusplus
}
#endif
