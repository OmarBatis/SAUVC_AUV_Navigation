// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from auv_nav_msgs:msg/PingerBearing.idl
// generated code does not contain a copyright notice
#include "auv_nav_msgs/msg/detail/pinger_bearing__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `direction`
#include "geometry_msgs/msg/detail/vector3__functions.h"
// Member `reason`
#include "rosidl_runtime_c/string_functions.h"

bool
auv_nav_msgs__msg__PingerBearing__init(auv_nav_msgs__msg__PingerBearing * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    auv_nav_msgs__msg__PingerBearing__fini(msg);
    return false;
  }
  // valid
  // frequency_hz
  // snr_db
  // direction
  if (!geometry_msgs__msg__Vector3__init(&msg->direction)) {
    auv_nav_msgs__msg__PingerBearing__fini(msg);
    return false;
  }
  // angular_std_rad
  // reason
  if (!rosidl_runtime_c__String__init(&msg->reason)) {
    auv_nav_msgs__msg__PingerBearing__fini(msg);
    return false;
  }
  return true;
}

void
auv_nav_msgs__msg__PingerBearing__fini(auv_nav_msgs__msg__PingerBearing * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // valid
  // frequency_hz
  // snr_db
  // direction
  geometry_msgs__msg__Vector3__fini(&msg->direction);
  // angular_std_rad
  // reason
  rosidl_runtime_c__String__fini(&msg->reason);
}

bool
auv_nav_msgs__msg__PingerBearing__are_equal(const auv_nav_msgs__msg__PingerBearing * lhs, const auv_nav_msgs__msg__PingerBearing * rhs)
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
  // frequency_hz
  if (lhs->frequency_hz != rhs->frequency_hz) {
    return false;
  }
  // snr_db
  if (lhs->snr_db != rhs->snr_db) {
    return false;
  }
  // direction
  if (!geometry_msgs__msg__Vector3__are_equal(
      &(lhs->direction), &(rhs->direction)))
  {
    return false;
  }
  // angular_std_rad
  if (lhs->angular_std_rad != rhs->angular_std_rad) {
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
auv_nav_msgs__msg__PingerBearing__copy(
  const auv_nav_msgs__msg__PingerBearing * input,
  auv_nav_msgs__msg__PingerBearing * output)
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
  // frequency_hz
  output->frequency_hz = input->frequency_hz;
  // snr_db
  output->snr_db = input->snr_db;
  // direction
  if (!geometry_msgs__msg__Vector3__copy(
      &(input->direction), &(output->direction)))
  {
    return false;
  }
  // angular_std_rad
  output->angular_std_rad = input->angular_std_rad;
  // reason
  if (!rosidl_runtime_c__String__copy(
      &(input->reason), &(output->reason)))
  {
    return false;
  }
  return true;
}

auv_nav_msgs__msg__PingerBearing *
auv_nav_msgs__msg__PingerBearing__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__PingerBearing * msg = (auv_nav_msgs__msg__PingerBearing *)allocator.allocate(sizeof(auv_nav_msgs__msg__PingerBearing), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(auv_nav_msgs__msg__PingerBearing));
  bool success = auv_nav_msgs__msg__PingerBearing__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
auv_nav_msgs__msg__PingerBearing__destroy(auv_nav_msgs__msg__PingerBearing * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    auv_nav_msgs__msg__PingerBearing__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
auv_nav_msgs__msg__PingerBearing__Sequence__init(auv_nav_msgs__msg__PingerBearing__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__PingerBearing * data = NULL;

  if (size) {
    data = (auv_nav_msgs__msg__PingerBearing *)allocator.zero_allocate(size, sizeof(auv_nav_msgs__msg__PingerBearing), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = auv_nav_msgs__msg__PingerBearing__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        auv_nav_msgs__msg__PingerBearing__fini(&data[i - 1]);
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
auv_nav_msgs__msg__PingerBearing__Sequence__fini(auv_nav_msgs__msg__PingerBearing__Sequence * array)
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
      auv_nav_msgs__msg__PingerBearing__fini(&array->data[i]);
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

auv_nav_msgs__msg__PingerBearing__Sequence *
auv_nav_msgs__msg__PingerBearing__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__PingerBearing__Sequence * array = (auv_nav_msgs__msg__PingerBearing__Sequence *)allocator.allocate(sizeof(auv_nav_msgs__msg__PingerBearing__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = auv_nav_msgs__msg__PingerBearing__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
auv_nav_msgs__msg__PingerBearing__Sequence__destroy(auv_nav_msgs__msg__PingerBearing__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    auv_nav_msgs__msg__PingerBearing__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
auv_nav_msgs__msg__PingerBearing__Sequence__are_equal(const auv_nav_msgs__msg__PingerBearing__Sequence * lhs, const auv_nav_msgs__msg__PingerBearing__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!auv_nav_msgs__msg__PingerBearing__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
auv_nav_msgs__msg__PingerBearing__Sequence__copy(
  const auv_nav_msgs__msg__PingerBearing__Sequence * input,
  auv_nav_msgs__msg__PingerBearing__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(auv_nav_msgs__msg__PingerBearing);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    auv_nav_msgs__msg__PingerBearing * data =
      (auv_nav_msgs__msg__PingerBearing *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!auv_nav_msgs__msg__PingerBearing__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          auv_nav_msgs__msg__PingerBearing__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!auv_nav_msgs__msg__PingerBearing__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
