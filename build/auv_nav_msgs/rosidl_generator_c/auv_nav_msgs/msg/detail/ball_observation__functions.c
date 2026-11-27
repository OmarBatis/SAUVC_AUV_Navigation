// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from auv_nav_msgs:msg/BallObservation.idl
// generated code does not contain a copyright notice
#include "auv_nav_msgs/msg/detail/ball_observation__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `observed_at`
#include "builtin_interfaces/msg/detail/time__functions.h"
// Member `camera`
// Member `label`
// Member `context`
// Member `flare_colour`
// Member `method`
#include "rosidl_runtime_c/string_functions.h"
// Member `position`
#include "geometry_msgs/msg/detail/point__functions.h"

bool
auv_nav_msgs__msg__BallObservation__init(auv_nav_msgs__msg__BallObservation * msg)
{
  if (!msg) {
    return false;
  }
  // observed_at
  if (!builtin_interfaces__msg__Time__init(&msg->observed_at)) {
    auv_nav_msgs__msg__BallObservation__fini(msg);
    return false;
  }
  // camera
  if (!rosidl_runtime_c__String__init(&msg->camera)) {
    auv_nav_msgs__msg__BallObservation__fini(msg);
    return false;
  }
  // label
  if (!rosidl_runtime_c__String__init(&msg->label)) {
    auv_nav_msgs__msg__BallObservation__fini(msg);
    return false;
  }
  // context
  if (!rosidl_runtime_c__String__init(&msg->context)) {
    auv_nav_msgs__msg__BallObservation__fini(msg);
    return false;
  }
  // flare_colour
  if (!rosidl_runtime_c__String__init(&msg->flare_colour)) {
    auv_nav_msgs__msg__BallObservation__fini(msg);
    return false;
  }
  // position
  if (!geometry_msgs__msg__Point__init(&msg->position)) {
    auv_nav_msgs__msg__BallObservation__fini(msg);
    return false;
  }
  // position_covariance
  // pixel_u
  // pixel_v
  // pixel_radius
  // confidence
  // method
  if (!rosidl_runtime_c__String__init(&msg->method)) {
    auv_nav_msgs__msg__BallObservation__fini(msg);
    return false;
  }
  return true;
}

void
auv_nav_msgs__msg__BallObservation__fini(auv_nav_msgs__msg__BallObservation * msg)
{
  if (!msg) {
    return;
  }
  // observed_at
  builtin_interfaces__msg__Time__fini(&msg->observed_at);
  // camera
  rosidl_runtime_c__String__fini(&msg->camera);
  // label
  rosidl_runtime_c__String__fini(&msg->label);
  // context
  rosidl_runtime_c__String__fini(&msg->context);
  // flare_colour
  rosidl_runtime_c__String__fini(&msg->flare_colour);
  // position
  geometry_msgs__msg__Point__fini(&msg->position);
  // position_covariance
  // pixel_u
  // pixel_v
  // pixel_radius
  // confidence
  // method
  rosidl_runtime_c__String__fini(&msg->method);
}

bool
auv_nav_msgs__msg__BallObservation__are_equal(const auv_nav_msgs__msg__BallObservation * lhs, const auv_nav_msgs__msg__BallObservation * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // observed_at
  if (!builtin_interfaces__msg__Time__are_equal(
      &(lhs->observed_at), &(rhs->observed_at)))
  {
    return false;
  }
  // camera
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->camera), &(rhs->camera)))
  {
    return false;
  }
  // label
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->label), &(rhs->label)))
  {
    return false;
  }
  // context
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->context), &(rhs->context)))
  {
    return false;
  }
  // flare_colour
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->flare_colour), &(rhs->flare_colour)))
  {
    return false;
  }
  // position
  if (!geometry_msgs__msg__Point__are_equal(
      &(lhs->position), &(rhs->position)))
  {
    return false;
  }
  // position_covariance
  for (size_t i = 0; i < 9; ++i) {
    if (lhs->position_covariance[i] != rhs->position_covariance[i]) {
      return false;
    }
  }
  // pixel_u
  if (lhs->pixel_u != rhs->pixel_u) {
    return false;
  }
  // pixel_v
  if (lhs->pixel_v != rhs->pixel_v) {
    return false;
  }
  // pixel_radius
  if (lhs->pixel_radius != rhs->pixel_radius) {
    return false;
  }
  // confidence
  if (lhs->confidence != rhs->confidence) {
    return false;
  }
  // method
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->method), &(rhs->method)))
  {
    return false;
  }
  return true;
}

bool
auv_nav_msgs__msg__BallObservation__copy(
  const auv_nav_msgs__msg__BallObservation * input,
  auv_nav_msgs__msg__BallObservation * output)
{
  if (!input || !output) {
    return false;
  }
  // observed_at
  if (!builtin_interfaces__msg__Time__copy(
      &(input->observed_at), &(output->observed_at)))
  {
    return false;
  }
  // camera
  if (!rosidl_runtime_c__String__copy(
      &(input->camera), &(output->camera)))
  {
    return false;
  }
  // label
  if (!rosidl_runtime_c__String__copy(
      &(input->label), &(output->label)))
  {
    return false;
  }
  // context
  if (!rosidl_runtime_c__String__copy(
      &(input->context), &(output->context)))
  {
    return false;
  }
  // flare_colour
  if (!rosidl_runtime_c__String__copy(
      &(input->flare_colour), &(output->flare_colour)))
  {
    return false;
  }
  // position
  if (!geometry_msgs__msg__Point__copy(
      &(input->position), &(output->position)))
  {
    return false;
  }
  // position_covariance
  for (size_t i = 0; i < 9; ++i) {
    output->position_covariance[i] = input->position_covariance[i];
  }
  // pixel_u
  output->pixel_u = input->pixel_u;
  // pixel_v
  output->pixel_v = input->pixel_v;
  // pixel_radius
  output->pixel_radius = input->pixel_radius;
  // confidence
  output->confidence = input->confidence;
  // method
  if (!rosidl_runtime_c__String__copy(
      &(input->method), &(output->method)))
  {
    return false;
  }
  return true;
}

auv_nav_msgs__msg__BallObservation *
auv_nav_msgs__msg__BallObservation__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__BallObservation * msg = (auv_nav_msgs__msg__BallObservation *)allocator.allocate(sizeof(auv_nav_msgs__msg__BallObservation), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(auv_nav_msgs__msg__BallObservation));
  bool success = auv_nav_msgs__msg__BallObservation__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
auv_nav_msgs__msg__BallObservation__destroy(auv_nav_msgs__msg__BallObservation * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    auv_nav_msgs__msg__BallObservation__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
auv_nav_msgs__msg__BallObservation__Sequence__init(auv_nav_msgs__msg__BallObservation__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__BallObservation * data = NULL;

  if (size) {
    data = (auv_nav_msgs__msg__BallObservation *)allocator.zero_allocate(size, sizeof(auv_nav_msgs__msg__BallObservation), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = auv_nav_msgs__msg__BallObservation__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        auv_nav_msgs__msg__BallObservation__fini(&data[i - 1]);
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
auv_nav_msgs__msg__BallObservation__Sequence__fini(auv_nav_msgs__msg__BallObservation__Sequence * array)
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
      auv_nav_msgs__msg__BallObservation__fini(&array->data[i]);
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

auv_nav_msgs__msg__BallObservation__Sequence *
auv_nav_msgs__msg__BallObservation__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__BallObservation__Sequence * array = (auv_nav_msgs__msg__BallObservation__Sequence *)allocator.allocate(sizeof(auv_nav_msgs__msg__BallObservation__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = auv_nav_msgs__msg__BallObservation__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
auv_nav_msgs__msg__BallObservation__Sequence__destroy(auv_nav_msgs__msg__BallObservation__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    auv_nav_msgs__msg__BallObservation__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
auv_nav_msgs__msg__BallObservation__Sequence__are_equal(const auv_nav_msgs__msg__BallObservation__Sequence * lhs, const auv_nav_msgs__msg__BallObservation__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!auv_nav_msgs__msg__BallObservation__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
auv_nav_msgs__msg__BallObservation__Sequence__copy(
  const auv_nav_msgs__msg__BallObservation__Sequence * input,
  auv_nav_msgs__msg__BallObservation__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(auv_nav_msgs__msg__BallObservation);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    auv_nav_msgs__msg__BallObservation * data =
      (auv_nav_msgs__msg__BallObservation *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!auv_nav_msgs__msg__BallObservation__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          auv_nav_msgs__msg__BallObservation__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!auv_nav_msgs__msg__BallObservation__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
