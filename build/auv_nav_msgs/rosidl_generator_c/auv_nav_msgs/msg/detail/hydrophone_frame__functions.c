// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from auv_nav_msgs:msg/HydrophoneFrame.idl
// generated code does not contain a copyright notice
#include "auv_nav_msgs/msg/detail/hydrophone_frame__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `samples`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

bool
auv_nav_msgs__msg__HydrophoneFrame__init(auv_nav_msgs__msg__HydrophoneFrame * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    auv_nav_msgs__msg__HydrophoneFrame__fini(msg);
    return false;
  }
  // sample_rate
  // channels
  // samples_per_channel
  // samples
  if (!rosidl_runtime_c__float__Sequence__init(&msg->samples, 0)) {
    auv_nav_msgs__msg__HydrophoneFrame__fini(msg);
    return false;
  }
  return true;
}

void
auv_nav_msgs__msg__HydrophoneFrame__fini(auv_nav_msgs__msg__HydrophoneFrame * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // sample_rate
  // channels
  // samples_per_channel
  // samples
  rosidl_runtime_c__float__Sequence__fini(&msg->samples);
}

bool
auv_nav_msgs__msg__HydrophoneFrame__are_equal(const auv_nav_msgs__msg__HydrophoneFrame * lhs, const auv_nav_msgs__msg__HydrophoneFrame * rhs)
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
  // sample_rate
  if (lhs->sample_rate != rhs->sample_rate) {
    return false;
  }
  // channels
  if (lhs->channels != rhs->channels) {
    return false;
  }
  // samples_per_channel
  if (lhs->samples_per_channel != rhs->samples_per_channel) {
    return false;
  }
  // samples
  if (!rosidl_runtime_c__float__Sequence__are_equal(
      &(lhs->samples), &(rhs->samples)))
  {
    return false;
  }
  return true;
}

bool
auv_nav_msgs__msg__HydrophoneFrame__copy(
  const auv_nav_msgs__msg__HydrophoneFrame * input,
  auv_nav_msgs__msg__HydrophoneFrame * output)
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
  // sample_rate
  output->sample_rate = input->sample_rate;
  // channels
  output->channels = input->channels;
  // samples_per_channel
  output->samples_per_channel = input->samples_per_channel;
  // samples
  if (!rosidl_runtime_c__float__Sequence__copy(
      &(input->samples), &(output->samples)))
  {
    return false;
  }
  return true;
}

auv_nav_msgs__msg__HydrophoneFrame *
auv_nav_msgs__msg__HydrophoneFrame__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__HydrophoneFrame * msg = (auv_nav_msgs__msg__HydrophoneFrame *)allocator.allocate(sizeof(auv_nav_msgs__msg__HydrophoneFrame), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(auv_nav_msgs__msg__HydrophoneFrame));
  bool success = auv_nav_msgs__msg__HydrophoneFrame__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
auv_nav_msgs__msg__HydrophoneFrame__destroy(auv_nav_msgs__msg__HydrophoneFrame * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    auv_nav_msgs__msg__HydrophoneFrame__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
auv_nav_msgs__msg__HydrophoneFrame__Sequence__init(auv_nav_msgs__msg__HydrophoneFrame__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__HydrophoneFrame * data = NULL;

  if (size) {
    data = (auv_nav_msgs__msg__HydrophoneFrame *)allocator.zero_allocate(size, sizeof(auv_nav_msgs__msg__HydrophoneFrame), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = auv_nav_msgs__msg__HydrophoneFrame__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        auv_nav_msgs__msg__HydrophoneFrame__fini(&data[i - 1]);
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
auv_nav_msgs__msg__HydrophoneFrame__Sequence__fini(auv_nav_msgs__msg__HydrophoneFrame__Sequence * array)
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
      auv_nav_msgs__msg__HydrophoneFrame__fini(&array->data[i]);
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

auv_nav_msgs__msg__HydrophoneFrame__Sequence *
auv_nav_msgs__msg__HydrophoneFrame__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__HydrophoneFrame__Sequence * array = (auv_nav_msgs__msg__HydrophoneFrame__Sequence *)allocator.allocate(sizeof(auv_nav_msgs__msg__HydrophoneFrame__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = auv_nav_msgs__msg__HydrophoneFrame__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
auv_nav_msgs__msg__HydrophoneFrame__Sequence__destroy(auv_nav_msgs__msg__HydrophoneFrame__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    auv_nav_msgs__msg__HydrophoneFrame__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
auv_nav_msgs__msg__HydrophoneFrame__Sequence__are_equal(const auv_nav_msgs__msg__HydrophoneFrame__Sequence * lhs, const auv_nav_msgs__msg__HydrophoneFrame__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!auv_nav_msgs__msg__HydrophoneFrame__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
auv_nav_msgs__msg__HydrophoneFrame__Sequence__copy(
  const auv_nav_msgs__msg__HydrophoneFrame__Sequence * input,
  auv_nav_msgs__msg__HydrophoneFrame__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(auv_nav_msgs__msg__HydrophoneFrame);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    auv_nav_msgs__msg__HydrophoneFrame * data =
      (auv_nav_msgs__msg__HydrophoneFrame *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!auv_nav_msgs__msg__HydrophoneFrame__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          auv_nav_msgs__msg__HydrophoneFrame__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!auv_nav_msgs__msg__HydrophoneFrame__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
