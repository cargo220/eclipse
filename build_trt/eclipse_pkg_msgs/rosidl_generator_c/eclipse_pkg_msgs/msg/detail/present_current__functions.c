// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from eclipse_pkg_msgs:msg/PresentCurrent.idl
// generated code does not contain a copyright notice
#include "eclipse_pkg_msgs/msg/detail/present_current__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


bool
eclipse_pkg_msgs__msg__PresentCurrent__init(eclipse_pkg_msgs__msg__PresentCurrent * msg)
{
  if (!msg) {
    return false;
  }
  // data1
  // data2
  return true;
}

void
eclipse_pkg_msgs__msg__PresentCurrent__fini(eclipse_pkg_msgs__msg__PresentCurrent * msg)
{
  if (!msg) {
    return;
  }
  // data1
  // data2
}

bool
eclipse_pkg_msgs__msg__PresentCurrent__are_equal(const eclipse_pkg_msgs__msg__PresentCurrent * lhs, const eclipse_pkg_msgs__msg__PresentCurrent * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // data1
  if (lhs->data1 != rhs->data1) {
    return false;
  }
  // data2
  if (lhs->data2 != rhs->data2) {
    return false;
  }
  return true;
}

bool
eclipse_pkg_msgs__msg__PresentCurrent__copy(
  const eclipse_pkg_msgs__msg__PresentCurrent * input,
  eclipse_pkg_msgs__msg__PresentCurrent * output)
{
  if (!input || !output) {
    return false;
  }
  // data1
  output->data1 = input->data1;
  // data2
  output->data2 = input->data2;
  return true;
}

eclipse_pkg_msgs__msg__PresentCurrent *
eclipse_pkg_msgs__msg__PresentCurrent__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  eclipse_pkg_msgs__msg__PresentCurrent * msg = (eclipse_pkg_msgs__msg__PresentCurrent *)allocator.allocate(sizeof(eclipse_pkg_msgs__msg__PresentCurrent), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(eclipse_pkg_msgs__msg__PresentCurrent));
  bool success = eclipse_pkg_msgs__msg__PresentCurrent__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
eclipse_pkg_msgs__msg__PresentCurrent__destroy(eclipse_pkg_msgs__msg__PresentCurrent * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    eclipse_pkg_msgs__msg__PresentCurrent__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__init(eclipse_pkg_msgs__msg__PresentCurrent__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  eclipse_pkg_msgs__msg__PresentCurrent * data = NULL;

  if (size) {
    data = (eclipse_pkg_msgs__msg__PresentCurrent *)allocator.zero_allocate(size, sizeof(eclipse_pkg_msgs__msg__PresentCurrent), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = eclipse_pkg_msgs__msg__PresentCurrent__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        eclipse_pkg_msgs__msg__PresentCurrent__fini(&data[i - 1]);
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
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__fini(eclipse_pkg_msgs__msg__PresentCurrent__Sequence * array)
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
      eclipse_pkg_msgs__msg__PresentCurrent__fini(&array->data[i]);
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

eclipse_pkg_msgs__msg__PresentCurrent__Sequence *
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  eclipse_pkg_msgs__msg__PresentCurrent__Sequence * array = (eclipse_pkg_msgs__msg__PresentCurrent__Sequence *)allocator.allocate(sizeof(eclipse_pkg_msgs__msg__PresentCurrent__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = eclipse_pkg_msgs__msg__PresentCurrent__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__destroy(eclipse_pkg_msgs__msg__PresentCurrent__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    eclipse_pkg_msgs__msg__PresentCurrent__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__are_equal(const eclipse_pkg_msgs__msg__PresentCurrent__Sequence * lhs, const eclipse_pkg_msgs__msg__PresentCurrent__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!eclipse_pkg_msgs__msg__PresentCurrent__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__copy(
  const eclipse_pkg_msgs__msg__PresentCurrent__Sequence * input,
  eclipse_pkg_msgs__msg__PresentCurrent__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(eclipse_pkg_msgs__msg__PresentCurrent);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    eclipse_pkg_msgs__msg__PresentCurrent * data =
      (eclipse_pkg_msgs__msg__PresentCurrent *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!eclipse_pkg_msgs__msg__PresentCurrent__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          eclipse_pkg_msgs__msg__PresentCurrent__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!eclipse_pkg_msgs__msg__PresentCurrent__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
