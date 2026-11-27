// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from auv_nav_msgs:msg/Target.idl
// generated code does not contain a copyright notice
#include "auv_nav_msgs/msg/detail/target__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `observed_at`
#include "builtin_interfaces/msg/detail/time__functions.h"
// Member `label`
// Member `camera`
// Member `method`
#include "rosidl_runtime_c/string_functions.h"
// Member `position`
#include "geometry_msgs/msg/detail/point__functions.h"
// Member `normal`
#include "geometry_msgs/msg/detail/vector3__functions.h"

bool
auv_nav_msgs__msg__Target__init(auv_nav_msgs__msg__Target * msg)
{
  if (!msg) {
    return false;
  }
  // observed_at
  if (!builtin_interfaces__msg__Time__init(&msg->observed_at)) {
    auv_nav_msgs__msg__Target__fini(msg);
    return false;
  }
  // track_id
  // hits
  // class_id
  // label
  if (!rosidl_runtime_c__String__init(&msg->label)) {
    auv_nav_msgs__msg__Target__fini(msg);
    return false;
  }
  // confidence
  // range_from_camera
  // position
  if (!geometry_msgs__msg__Point__init(&msg->position)) {
    auv_nav_msgs__msg__Target__fini(msg);
    return false;
  }
  // position_covariance
  // normal
  if (!geometry_msgs__msg__Vector3__init(&msg->normal)) {
    auv_nav_msgs__msg__Target__fini(msg);
    return false;
  }
  // normal_valid
  // radius
  // height
  // camera
  if (!rosidl_runtime_c__String__init(&msg->camera)) {
    auv_nav_msgs__msg__Target__fini(msg);
    return false;
  }
  // method
  if (!rosidl_runtime_c__String__init(&msg->method)) {
    auv_nav_msgs__msg__Target__fini(msg);
    return false;
  }
  return true;
}

void
auv_nav_msgs__msg__Target__fini(auv_nav_msgs__msg__Target * msg)
{
  if (!msg) {
    return;
  }
  // observed_at
  builtin_interfaces__msg__Time__fini(&msg->observed_at);
  // track_id
  // hits
  // class_id
  // label
  rosidl_runtime_c__String__fini(&msg->label);
  // confidence
  // range_from_camera
  // position
  geometry_msgs__msg__Point__fini(&msg->position);
  // position_covariance
  // normal
  geometry_msgs__msg__Vector3__fini(&msg->normal);
  // normal_valid
  // radius
  // height
  // camera
  rosidl_runtime_c__String__fini(&msg->camera);
  // method
  rosidl_runtime_c__String__fini(&msg->method);
}

bool
auv_nav_msgs__msg__Target__are_equal(const auv_nav_msgs__msg__Target * lhs, const auv_nav_msgs__msg__Target * rhs)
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
  // track_id
  if (lhs->track_id != rhs->track_id) {
    return false;
  }
  // hits
  if (lhs->hits != rhs->hits) {
    return false;
  }
  // class_id
  if (lhs->class_id != rhs->class_id) {
    return false;
  }
  // label
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->label), &(rhs->label)))
  {
    return false;
  }
  // confidence
  if (lhs->confidence != rhs->confidence) {
    return false;
  }
  // range_from_camera
  if (lhs->range_from_camera != rhs->range_from_camera) {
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
  // normal
  if (!geometry_msgs__msg__Vector3__are_equal(
      &(lhs->normal), &(rhs->normal)))
  {
    return false;
  }
  // normal_valid
  if (lhs->normal_valid != rhs->normal_valid) {
    return false;
  }
  // radius
  if (lhs->radius != rhs->radius) {
    return false;
  }
  // height
  if (lhs->height != rhs->height) {
    return false;
  }
  // camera
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->camera), &(rhs->camera)))
  {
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
auv_nav_msgs__msg__Target__copy(
  const auv_nav_msgs__msg__Target * input,
  auv_nav_msgs__msg__Target * output)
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
  // track_id
  output->track_id = input->track_id;
  // hits
  output->hits = input->hits;
  // class_id
  output->class_id = input->class_id;
  // label
  if (!rosidl_runtime_c__String__copy(
      &(input->label), &(output->label)))
  {
    return false;
  }
  // confidence
  output->confidence = input->confidence;
  // range_from_camera
  output->range_from_camera = input->range_from_camera;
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
  // normal
  if (!geometry_msgs__msg__Vector3__copy(
      &(input->normal), &(output->normal)))
  {
    return false;
  }
  // normal_valid
  output->normal_valid = input->normal_valid;
  // radius
  output->radius = input->radius;
  // height
  output->height = input->height;
  // camera
  if (!rosidl_runtime_c__String__copy(
      &(input->camera), &(output->camera)))
  {
    return false;
  }
  // method
  if (!rosidl_runtime_c__String__copy(
      &(input->method), &(output->method)))
  {
    return false;
  }
  return true;
}

auv_nav_msgs__msg__Target *
auv_nav_msgs__msg__Target__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__Target * msg = (auv_nav_msgs__msg__Target *)allocator.allocate(sizeof(auv_nav_msgs__msg__Target), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(auv_nav_msgs__msg__Target));
  bool success = auv_nav_msgs__msg__Target__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
auv_nav_msgs__msg__Target__destroy(auv_nav_msgs__msg__Target * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    auv_nav_msgs__msg__Target__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
auv_nav_msgs__msg__Target__Sequence__init(auv_nav_msgs__msg__Target__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__Target * data = NULL;

  if (size) {
    data = (auv_nav_msgs__msg__Target *)allocator.zero_allocate(size, sizeof(auv_nav_msgs__msg__Target), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = auv_nav_msgs__msg__Target__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        auv_nav_msgs__msg__Target__fini(&data[i - 1]);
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
auv_nav_msgs__msg__Target__Sequence__fini(auv_nav_msgs__msg__Target__Sequence * array)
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
      auv_nav_msgs__msg__Target__fini(&array->data[i]);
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

auv_nav_msgs__msg__Target__Sequence *
auv_nav_msgs__msg__Target__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auv_nav_msgs__msg__Target__Sequence * array = (auv_nav_msgs__msg__Target__Sequence *)allocator.allocate(sizeof(auv_nav_msgs__msg__Target__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = auv_nav_msgs__msg__Target__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
auv_nav_msgs__msg__Target__Sequence__destroy(auv_nav_msgs__msg__Target__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    auv_nav_msgs__msg__Target__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
auv_nav_msgs__msg__Target__Sequence__are_equal(const auv_nav_msgs__msg__Target__Sequence * lhs, const auv_nav_msgs__msg__Target__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!auv_nav_msgs__msg__Target__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
auv_nav_msgs__msg__Target__Sequence__copy(
  const auv_nav_msgs__msg__Target__Sequence * input,
  auv_nav_msgs__msg__Target__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(auv_nav_msgs__msg__Target);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    auv_nav_msgs__msg__Target * data =
      (auv_nav_msgs__msg__Target *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!auv_nav_msgs__msg__Target__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          auv_nav_msgs__msg__Target__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!auv_nav_msgs__msg__Target__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
