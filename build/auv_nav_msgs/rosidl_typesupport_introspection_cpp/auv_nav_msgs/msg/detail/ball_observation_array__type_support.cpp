// generated from rosidl_typesupport_introspection_cpp/resource/idl__type_support.cpp.em
// with input from auv_nav_msgs:msg/BallObservationArray.idl
// generated code does not contain a copyright notice

#include "array"
#include "cstddef"
#include "string"
#include "vector"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_interface/macros.h"
#include "auv_nav_msgs/msg/detail/ball_observation_array__struct.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace auv_nav_msgs
{

namespace msg
{

namespace rosidl_typesupport_introspection_cpp
{

void BallObservationArray_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) auv_nav_msgs::msg::BallObservationArray(_init);
}

void BallObservationArray_fini_function(void * message_memory)
{
  auto typed_message = static_cast<auv_nav_msgs::msg::BallObservationArray *>(message_memory);
  typed_message->~BallObservationArray();
}

size_t size_function__BallObservationArray__balls(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<auv_nav_msgs::msg::BallObservation> *>(untyped_member);
  return member->size();
}

const void * get_const_function__BallObservationArray__balls(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<auv_nav_msgs::msg::BallObservation> *>(untyped_member);
  return &member[index];
}

void * get_function__BallObservationArray__balls(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<auv_nav_msgs::msg::BallObservation> *>(untyped_member);
  return &member[index];
}

void fetch_function__BallObservationArray__balls(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auto & item = *reinterpret_cast<const auv_nav_msgs::msg::BallObservation *>(
    get_const_function__BallObservationArray__balls(untyped_member, index));
  auto & value = *reinterpret_cast<auv_nav_msgs::msg::BallObservation *>(untyped_value);
  value = item;
}

void assign_function__BallObservationArray__balls(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auto & item = *reinterpret_cast<auv_nav_msgs::msg::BallObservation *>(
    get_function__BallObservationArray__balls(untyped_member, index));
  const auto & value = *reinterpret_cast<const auv_nav_msgs::msg::BallObservation *>(untyped_value);
  item = value;
}

void resize_function__BallObservationArray__balls(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<auv_nav_msgs::msg::BallObservation> *>(untyped_member);
  member->resize(size);
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember BallObservationArray_message_member_array[2] = {
  {
    "header",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<std_msgs::msg::Header>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs::msg::BallObservationArray, header),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "balls",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<auv_nav_msgs::msg::BallObservation>(),  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(auv_nav_msgs::msg::BallObservationArray, balls),  // bytes offset in struct
    nullptr,  // default value
    size_function__BallObservationArray__balls,  // size() function pointer
    get_const_function__BallObservationArray__balls,  // get_const(index) function pointer
    get_function__BallObservationArray__balls,  // get(index) function pointer
    fetch_function__BallObservationArray__balls,  // fetch(index, &value) function pointer
    assign_function__BallObservationArray__balls,  // assign(index, value) function pointer
    resize_function__BallObservationArray__balls  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers BallObservationArray_message_members = {
  "auv_nav_msgs::msg",  // message namespace
  "BallObservationArray",  // message name
  2,  // number of fields
  sizeof(auv_nav_msgs::msg::BallObservationArray),
  BallObservationArray_message_member_array,  // message members
  BallObservationArray_init_function,  // function to initialize message memory (memory has to be allocated)
  BallObservationArray_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t BallObservationArray_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &BallObservationArray_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace msg

}  // namespace auv_nav_msgs


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<auv_nav_msgs::msg::BallObservationArray>()
{
  return &::auv_nav_msgs::msg::rosidl_typesupport_introspection_cpp::BallObservationArray_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, auv_nav_msgs, msg, BallObservationArray)() {
  return &::auv_nav_msgs::msg::rosidl_typesupport_introspection_cpp::BallObservationArray_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif
