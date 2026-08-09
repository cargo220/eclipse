// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from eclipse_pkg_msgs:srv/GpsGoal.idl
// generated code does not contain a copyright notice
#include "eclipse_pkg_msgs/srv/detail/gps_goal__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"

bool
eclipse_pkg_msgs__srv__GpsGoal_Request__init(eclipse_pkg_msgs__srv__GpsGoal_Request * msg)
{
  if (!msg) {
    return false;
  }
  // latitude
  // longitude
  return true;
}

void
eclipse_pkg_msgs__srv__GpsGoal_Request__fini(eclipse_pkg_msgs__srv__GpsGoal_Request * msg)
{
  if (!msg) {
    return;
  }
  // latitude
  // longitude
}

bool
eclipse_pkg_msgs__srv__GpsGoal_Request__are_equal(const eclipse_pkg_msgs__srv__GpsGoal_Request * lhs, const eclipse_pkg_msgs__srv__GpsGoal_Request * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // latitude
  if (lhs->latitude != rhs->latitude) {
    return false;
  }
  // longitude
  if (lhs->longitude != rhs->longitude) {
    return false;
  }
  return true;
}

bool
eclipse_pkg_msgs__srv__GpsGoal_Request__copy(
  const eclipse_pkg_msgs__srv__GpsGoal_Request * input,
  eclipse_pkg_msgs__srv__GpsGoal_Request * output)
{
  if (!input || !output) {
    return false;
  }
  // latitude
  output->latitude = input->latitude;
  // longitude
  output->longitude = input->longitude;
  return true;
}

eclipse_pkg_msgs__srv__GpsGoal_Request *
eclipse_pkg_msgs__srv__GpsGoal_Request__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  eclipse_pkg_msgs__srv__GpsGoal_Request * msg = (eclipse_pkg_msgs__srv__GpsGoal_Request *)allocator.allocate(sizeof(eclipse_pkg_msgs__srv__GpsGoal_Request), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(eclipse_pkg_msgs__srv__GpsGoal_Request));
  bool success = eclipse_pkg_msgs__srv__GpsGoal_Request__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
eclipse_pkg_msgs__srv__GpsGoal_Request__destroy(eclipse_pkg_msgs__srv__GpsGoal_Request * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    eclipse_pkg_msgs__srv__GpsGoal_Request__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__init(eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  eclipse_pkg_msgs__srv__GpsGoal_Request * data = NULL;

  if (size) {
    data = (eclipse_pkg_msgs__srv__GpsGoal_Request *)allocator.zero_allocate(size, sizeof(eclipse_pkg_msgs__srv__GpsGoal_Request), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = eclipse_pkg_msgs__srv__GpsGoal_Request__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        eclipse_pkg_msgs__srv__GpsGoal_Request__fini(&data[i - 1]);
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
eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__fini(eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence * array)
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
      eclipse_pkg_msgs__srv__GpsGoal_Request__fini(&array->data[i]);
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

eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence *
eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence * array = (eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence *)allocator.allocate(sizeof(eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__destroy(eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__are_equal(const eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence * lhs, const eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!eclipse_pkg_msgs__srv__GpsGoal_Request__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__copy(
  const eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence * input,
  eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(eclipse_pkg_msgs__srv__GpsGoal_Request);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    eclipse_pkg_msgs__srv__GpsGoal_Request * data =
      (eclipse_pkg_msgs__srv__GpsGoal_Request *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!eclipse_pkg_msgs__srv__GpsGoal_Request__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          eclipse_pkg_msgs__srv__GpsGoal_Request__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!eclipse_pkg_msgs__srv__GpsGoal_Request__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `message`
#include "rosidl_runtime_c/string_functions.h"

bool
eclipse_pkg_msgs__srv__GpsGoal_Response__init(eclipse_pkg_msgs__srv__GpsGoal_Response * msg)
{
  if (!msg) {
    return false;
  }
  // accepted
  // message
  if (!rosidl_runtime_c__String__init(&msg->message)) {
    eclipse_pkg_msgs__srv__GpsGoal_Response__fini(msg);
    return false;
  }
  return true;
}

void
eclipse_pkg_msgs__srv__GpsGoal_Response__fini(eclipse_pkg_msgs__srv__GpsGoal_Response * msg)
{
  if (!msg) {
    return;
  }
  // accepted
  // message
  rosidl_runtime_c__String__fini(&msg->message);
}

bool
eclipse_pkg_msgs__srv__GpsGoal_Response__are_equal(const eclipse_pkg_msgs__srv__GpsGoal_Response * lhs, const eclipse_pkg_msgs__srv__GpsGoal_Response * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // accepted
  if (lhs->accepted != rhs->accepted) {
    return false;
  }
  // message
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->message), &(rhs->message)))
  {
    return false;
  }
  return true;
}

bool
eclipse_pkg_msgs__srv__GpsGoal_Response__copy(
  const eclipse_pkg_msgs__srv__GpsGoal_Response * input,
  eclipse_pkg_msgs__srv__GpsGoal_Response * output)
{
  if (!input || !output) {
    return false;
  }
  // accepted
  output->accepted = input->accepted;
  // message
  if (!rosidl_runtime_c__String__copy(
      &(input->message), &(output->message)))
  {
    return false;
  }
  return true;
}

eclipse_pkg_msgs__srv__GpsGoal_Response *
eclipse_pkg_msgs__srv__GpsGoal_Response__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  eclipse_pkg_msgs__srv__GpsGoal_Response * msg = (eclipse_pkg_msgs__srv__GpsGoal_Response *)allocator.allocate(sizeof(eclipse_pkg_msgs__srv__GpsGoal_Response), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(eclipse_pkg_msgs__srv__GpsGoal_Response));
  bool success = eclipse_pkg_msgs__srv__GpsGoal_Response__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
eclipse_pkg_msgs__srv__GpsGoal_Response__destroy(eclipse_pkg_msgs__srv__GpsGoal_Response * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    eclipse_pkg_msgs__srv__GpsGoal_Response__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__init(eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  eclipse_pkg_msgs__srv__GpsGoal_Response * data = NULL;

  if (size) {
    data = (eclipse_pkg_msgs__srv__GpsGoal_Response *)allocator.zero_allocate(size, sizeof(eclipse_pkg_msgs__srv__GpsGoal_Response), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = eclipse_pkg_msgs__srv__GpsGoal_Response__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        eclipse_pkg_msgs__srv__GpsGoal_Response__fini(&data[i - 1]);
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
eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__fini(eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence * array)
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
      eclipse_pkg_msgs__srv__GpsGoal_Response__fini(&array->data[i]);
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

eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence *
eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence * array = (eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence *)allocator.allocate(sizeof(eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__destroy(eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__are_equal(const eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence * lhs, const eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!eclipse_pkg_msgs__srv__GpsGoal_Response__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__copy(
  const eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence * input,
  eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(eclipse_pkg_msgs__srv__GpsGoal_Response);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    eclipse_pkg_msgs__srv__GpsGoal_Response * data =
      (eclipse_pkg_msgs__srv__GpsGoal_Response *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!eclipse_pkg_msgs__srv__GpsGoal_Response__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          eclipse_pkg_msgs__srv__GpsGoal_Response__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!eclipse_pkg_msgs__srv__GpsGoal_Response__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
