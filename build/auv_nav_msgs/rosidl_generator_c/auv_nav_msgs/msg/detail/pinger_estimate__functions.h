// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from auv_nav_msgs:msg/PingerEstimate.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__PINGER_ESTIMATE__FUNCTIONS_H_
#define AUV_NAV_MSGS__MSG__DETAIL__PINGER_ESTIMATE__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "auv_nav_msgs/msg/rosidl_generator_c__visibility_control.h"

#include "auv_nav_msgs/msg/detail/pinger_estimate__struct.h"

/// Initialize msg/PingerEstimate message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * auv_nav_msgs__msg__PingerEstimate
 * )) before or use
 * auv_nav_msgs__msg__PingerEstimate__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
bool
auv_nav_msgs__msg__PingerEstimate__init(auv_nav_msgs__msg__PingerEstimate * msg);

/// Finalize msg/PingerEstimate message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
void
auv_nav_msgs__msg__PingerEstimate__fini(auv_nav_msgs__msg__PingerEstimate * msg);

/// Create msg/PingerEstimate message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * auv_nav_msgs__msg__PingerEstimate__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
auv_nav_msgs__msg__PingerEstimate *
auv_nav_msgs__msg__PingerEstimate__create();

/// Destroy msg/PingerEstimate message.
/**
 * It calls
 * auv_nav_msgs__msg__PingerEstimate__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
void
auv_nav_msgs__msg__PingerEstimate__destroy(auv_nav_msgs__msg__PingerEstimate * msg);

/// Check for msg/PingerEstimate message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
bool
auv_nav_msgs__msg__PingerEstimate__are_equal(const auv_nav_msgs__msg__PingerEstimate * lhs, const auv_nav_msgs__msg__PingerEstimate * rhs);

/// Copy a msg/PingerEstimate message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
bool
auv_nav_msgs__msg__PingerEstimate__copy(
  const auv_nav_msgs__msg__PingerEstimate * input,
  auv_nav_msgs__msg__PingerEstimate * output);

/// Initialize array of msg/PingerEstimate messages.
/**
 * It allocates the memory for the number of elements and calls
 * auv_nav_msgs__msg__PingerEstimate__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
bool
auv_nav_msgs__msg__PingerEstimate__Sequence__init(auv_nav_msgs__msg__PingerEstimate__Sequence * array, size_t size);

/// Finalize array of msg/PingerEstimate messages.
/**
 * It calls
 * auv_nav_msgs__msg__PingerEstimate__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
void
auv_nav_msgs__msg__PingerEstimate__Sequence__fini(auv_nav_msgs__msg__PingerEstimate__Sequence * array);

/// Create array of msg/PingerEstimate messages.
/**
 * It allocates the memory for the array and calls
 * auv_nav_msgs__msg__PingerEstimate__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
auv_nav_msgs__msg__PingerEstimate__Sequence *
auv_nav_msgs__msg__PingerEstimate__Sequence__create(size_t size);

/// Destroy array of msg/PingerEstimate messages.
/**
 * It calls
 * auv_nav_msgs__msg__PingerEstimate__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
void
auv_nav_msgs__msg__PingerEstimate__Sequence__destroy(auv_nav_msgs__msg__PingerEstimate__Sequence * array);

/// Check for msg/PingerEstimate message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
bool
auv_nav_msgs__msg__PingerEstimate__Sequence__are_equal(const auv_nav_msgs__msg__PingerEstimate__Sequence * lhs, const auv_nav_msgs__msg__PingerEstimate__Sequence * rhs);

/// Copy an array of msg/PingerEstimate messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_auv_nav_msgs
bool
auv_nav_msgs__msg__PingerEstimate__Sequence__copy(
  const auv_nav_msgs__msg__PingerEstimate__Sequence * input,
  auv_nav_msgs__msg__PingerEstimate__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // AUV_NAV_MSGS__MSG__DETAIL__PINGER_ESTIMATE__FUNCTIONS_H_
