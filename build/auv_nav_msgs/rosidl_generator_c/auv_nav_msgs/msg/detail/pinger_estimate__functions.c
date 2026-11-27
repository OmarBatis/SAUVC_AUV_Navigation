// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from auv_nav_msgs:msg/PingerEstimate.idl
// generated code does not contain a copyright notice
#include "auv_nav_msgs/msg/detail/pinger_estimate__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `position`
#include "geometry_msgs/msg/detail/point__functions.h"
// Member `reason`
#include "rosidl_runtime_c/string_functions.h"

bool
auv_nav_msgs__msg__PingerEstimate__init(auv_nav_msgs__msg__PingerEstimate * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    auv_nav_msgs__msg__PingerEstimate__fini(msg);
    return false;
  }
  // valid
  // position
  if (!geometry_msgs__msg__Point__init(&msg->position)) {
    auv_nav_msgs__msg__PingerEstimate__fini(msg);
    return false;
  }
  // covariance
  // observations
  // baseline_m
  // reason
  if (!rosidl_runtime_c__String__init(&msg->reason)) {
    auv_nav_msgs__msg__PingerEstimate__fini(msg);
    return false;
  }
  return true;
}

void
auv_nav_msgs__msg__PingerEstimate__fini(auv_nav_msgs__msg__PingerEstimate * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // valid
  // position
  geometry_msgs__msg__Point__fini(&msg->position);
  // covariance
  // observations
  // baseline_m
  // reason
  rosidl_runtime_c__String__fini(&msg->reason);
}

bool
auv_nav_msgs__msg__PingerEstimate__are_equal(const auv_nav_msgs__msg__PingerEstimate * lhs, const auv_nav_msgs__msg__PingerEstimate * rhs)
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
  // valid
  if (lhs->valid != rhs->valid) {
    return false;
  }
  // position
  if (!geometry_msgs__msg__Point__are_equal(
      &(lhs->position), &(rhs->position)))
  {
    return false;
  }
  // covariance
  for (size_t i = 0; i < 9; ++i) {
    if (lhs->covariance[i] != rhs->covariance[i]) {
      return false;
    }
  }
  // observations
  if (lhs->observations != rhs->observations) {
    return false;
  }
  // baseline_m
  if (lhs->baseline_m != rhs->baseline_m) {
    return false;
  }
  // reason
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->reason), &(rhs->reason)))
  {
    return false;
  }
  return true;
}

bool
auv_nav_msgs__msg__PingerEstimate__copy(
  const auv_nav_msgs__msg__PingerEstimate * input,
  auv_nav_msgs__msg__PingerEstimate * output)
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
  // valid
  output->valid = input->valid;
  // position
  if (!geometry_msgs__msg__Point__copy(
      &(input->position), &(output->position)))
  {
    return false;
  }
  // covariance
  for (size_t i = 0; i < 9; ++i) {
    output->covariance[i] = input->covariance[i];
  }
  // observations
  output->observations = input->observations;
  // baseline_m
  output->baseline_m = input->baseline_m;
  // reason
  if (!rosidl_runtime_c__String__copy(
      &(input->reason), &(output->reason)))
  {
    return false;
  }
  return true;
}

auv_nav_msgs__msg__PingerEstimate *
auv_nav_msgs__msg__PingerEstimate__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__PingerEstimate * msg = (auv_nav_msgs__msg__PingerEstimate *)allocator.allocate(sizeof(auv_nav_msgs__msg__PingerEstimate), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(auv_nav_msgs__msg__PingerEstimate));
  bool success = auv_nav_msgs__msg__PingerEstimate__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
auv_nav_msgs__msg__PingerEstimate__destroy(auv_nav_msgs__msg__PingerEstimate * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    auv_nav_msgs__msg__PingerEstimate__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
auv_nav_msgs__msg__PingerEstimate__Sequence__init(auv_nav_msgs__msg__PingerEstimate__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__PingerEstimate * data = NULL;

  if (size) {
    data = (auv_nav_msgs__msg__PingerEstimate *)allocator.zero_allocate(size, sizeof(auv_nav_msgs__msg__PingerEstimate), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = auv_nav_msgs__msg__PingerEstimate__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        auv_nav_msgs__msg__PingerEstimate__fini(&data[i - 1]);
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
auv_nav_msgs__msg__PingerEstimate__Sequence__fini(auv_nav_msgs__msg__PingerEstimate__Sequence * array)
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
      auv_nav_msgs__msg__PingerEstimate__fini(&array->data[i]);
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

auv_nav_msgs__msg__PingerEstimate__Sequence *
auv_nav_msgs__msg__PingerEstimate__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__PingerEstimate__Sequence * array = (auv_nav_msgs__msg__PingerEstimate__Sequence *)allocator.allocate(sizeof(auv_nav_msgs__msg__PingerEstimate__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = auv_nav_msgs__msg__PingerEstimate__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
auv_nav_msgs__msg__PingerEstimate__Sequence__destroy(auv_nav_msgs__msg__PingerEstimate__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    auv_nav_msgs__msg__PingerEstimate__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
auv_nav_msgs__msg__PingerEstimate__Sequence__are_equal(const auv_nav_msgs__msg__PingerEstimate__Sequence * lhs, const auv_nav_msgs__msg__PingerEstimate__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!auv_nav_msgs__msg__PingerEstimate__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
auv_nav_msgs__msg__PingerEstimate__Sequence__copy(
  const auv_nav_msgs__msg__PingerEstimate__Sequence * input,
  auv_nav_msgs__msg__PingerEstimate__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(auv_nav_msgs__msg__PingerEstimate);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    auv_nav_msgs__msg__PingerEstimate * data =
      (auv_nav_msgs__msg__PingerEstimate *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!auv_nav_msgs__msg__PingerEstimate__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          auv_nav_msgs__msg__PingerEstimate__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!auv_nav_msgs__msg__PingerEstimate__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
