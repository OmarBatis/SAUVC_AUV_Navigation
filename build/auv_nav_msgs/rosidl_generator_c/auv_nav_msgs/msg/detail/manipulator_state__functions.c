// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from auv_nav_msgs:msg/ManipulatorState.idl
// generated code does not contain a copyright notice
#include "auv_nav_msgs/msg/detail/manipulator_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `finger_positions`
#include "rosidl_runtime_c/primitives_sequence_functions.h"
// Member `state`
// Member `last_event`
#include "rosidl_runtime_c/string_functions.h"

bool
auv_nav_msgs__msg__ManipulatorState__init(auv_nav_msgs__msg__ManipulatorState * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    auv_nav_msgs__msg__ManipulatorState__fini(msg);
    return false;
  }
  // extension
  // extension_command
  // finger_positions
  if (!rosidl_runtime_c__double__Sequence__init(&msg->finger_positions, 0)) {
    auv_nav_msgs__msg__ManipulatorState__fini(msg);
    return false;
  }
  // finger_command
  // fingers_closed
  // fingers_open
  // ball_present
  // visual_possession
  // visual_check_available
  // stalled
  // state
  if (!rosidl_runtime_c__String__init(&msg->state)) {
    auv_nav_msgs__msg__ManipulatorState__fini(msg);
    return false;
  }
  // last_event
  if (!rosidl_runtime_c__String__init(&msg->last_event)) {
    auv_nav_msgs__msg__ManipulatorState__fini(msg);
    return false;
  }
  return true;
}

void
auv_nav_msgs__msg__ManipulatorState__fini(auv_nav_msgs__msg__ManipulatorState * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // extension
  // extension_command
  // finger_positions
  rosidl_runtime_c__double__Sequence__fini(&msg->finger_positions);
  // finger_command
  // fingers_closed
  // fingers_open
  // ball_present
  // visual_possession
  // visual_check_available
  // stalled
  // state
  rosidl_runtime_c__String__fini(&msg->state);
  // last_event
  rosidl_runtime_c__String__fini(&msg->last_event);
}

bool
auv_nav_msgs__msg__ManipulatorState__are_equal(const auv_nav_msgs__msg__ManipulatorState * lhs, const auv_nav_msgs__msg__ManipulatorState * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__are_equal(
      &(lhs->header), &(rhs->header)))
  {
    return false;
  }
  // extension
  if (lhs->extension != rhs->extension) {
    return false;
  }
  // extension_command
  if (lhs->extension_command != rhs->extension_command) {
    return false;
  }
  // finger_positions
  if (!rosidl_runtime_c__double__Sequence__are_equal(
      &(lhs->finger_positions), &(rhs->finger_positions)))
  {
    return false;
  }
  // finger_command
  if (lhs->finger_command != rhs->finger_command) {
    return false;
  }
  // fingers_closed
  if (lhs->fingers_closed != rhs->fingers_closed) {
    return false;
  }
  // fingers_open
  if (lhs->fingers_open != rhs->fingers_open) {
    return false;
  }
  // ball_present
  if (lhs->ball_present != rhs->ball_present) {
    return false;
  }
  // visual_possession
  if (lhs->visual_possession != rhs->visual_possession) {
    return false;
  }
  // visual_check_available
  if (lhs->visual_check_available != rhs->visual_check_available) {
    return false;
  }
  // stalled
  if (lhs->stalled != rhs->stalled) {
    return false;
  }
  // state
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->state), &(rhs->state)))
  {
    return false;
  }
  // last_event
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->last_event), &(rhs->last_event)))
  {
    return false;
  }
  return true;
}

bool
auv_nav_msgs__msg__ManipulatorState__copy(
  const auv_nav_msgs__msg__ManipulatorState * input,
  auv_nav_msgs__msg__ManipulatorState * output)
{
  if (!input || !output) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__copy(
      &(input->header), &(output->header)))
  {
    return false;
  }
  // extension
  output->extension = input->extension;
  // extension_command
  output->extension_command = input->extension_command;
  // finger_positions
  if (!rosidl_runtime_c__double__Sequence__copy(
      &(input->finger_positions), &(output->finger_positions)))
  {
    return false;
  }
  // finger_command
  output->finger_command = input->finger_command;
  // fingers_closed
  output->fingers_closed = input->fingers_closed;
  // fingers_open
  output->fingers_open = input->fingers_open;
  // ball_present
  output->ball_present = input->ball_present;
  // visual_possession
  output->visual_possession = input->visual_possession;
  // visual_check_available
  output->visual_check_available = input->visual_check_available;
  // stalled
  output->stalled = input->stalled;
  // state
  if (!rosidl_runtime_c__String__copy(
      &(input->state), &(output->state)))
  {
    return false;
  }
  // last_event
  if (!rosidl_runtime_c__String__copy(
      &(input->last_event), &(output->last_event)))
  {
    return false;
  }
  return true;
}

auv_nav_msgs__msg__ManipulatorState *
auv_nav_msgs__msg__ManipulatorState__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__ManipulatorState * msg = (auv_nav_msgs__msg__ManipulatorState *)allocator.allocate(sizeof(auv_nav_msgs__msg__ManipulatorState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(auv_nav_msgs__msg__ManipulatorState));
  bool success = auv_nav_msgs__msg__ManipulatorState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
auv_nav_msgs__msg__ManipulatorState__destroy(auv_nav_msgs__msg__ManipulatorState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    auv_nav_msgs__msg__ManipulatorState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
auv_nav_msgs__msg__ManipulatorState__Sequence__init(auv_nav_msgs__msg__ManipulatorState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__ManipulatorState * data = NULL;

  if (size) {
    data = (auv_nav_msgs__msg__ManipulatorState *)allocator.zero_allocate(size, sizeof(auv_nav_msgs__msg__ManipulatorState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = auv_nav_msgs__msg__ManipulatorState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        auv_nav_msgs__msg__ManipulatorState__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
auv_nav_msgs__msg__ManipulatorState__Sequence__fini(auv_nav_msgs__msg__ManipulatorState__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      auv_nav_msgs__msg__ManipulatorState__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

auv_nav_msgs__msg__ManipulatorState__Sequence *
auv_nav_msgs__msg__ManipulatorState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__ManipulatorState__Sequence * array = (auv_nav_msgs__msg__ManipulatorState__Sequence *)allocator.allocate(sizeof(auv_nav_msgs__msg__ManipulatorState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = auv_nav_msgs__msg__ManipulatorState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
auv_nav_msgs__msg__ManipulatorState__Sequence__destroy(auv_nav_msgs__msg__ManipulatorState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    auv_nav_msgs__msg__ManipulatorState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
auv_nav_msgs__msg__ManipulatorState__Sequence__are_equal(const auv_nav_msgs__msg__ManipulatorState__Sequence * lhs, const auv_nav_msgs__msg__ManipulatorState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!auv_nav_msgs__msg__ManipulatorState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
auv_nav_msgs__msg__ManipulatorState__Sequence__copy(
  const auv_nav_msgs__msg__ManipulatorState__Sequence * input,
  auv_nav_msgs__msg__ManipulatorState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(auv_nav_msgs__msg__ManipulatorState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    auv_nav_msgs__msg__ManipulatorState * data =
      (auv_nav_msgs__msg__ManipulatorState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!auv_nav_msgs__msg__ManipulatorState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          auv_nav_msgs__msg__ManipulatorState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!auv_nav_msgs__msg__ManipulatorState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
