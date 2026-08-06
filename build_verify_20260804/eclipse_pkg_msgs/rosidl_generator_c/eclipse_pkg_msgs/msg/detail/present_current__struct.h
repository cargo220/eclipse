// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from eclipse_pkg_msgs:msg/PresentCurrent.idl
// generated code does not contain a copyright notice

#ifndef ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__STRUCT_H_
#define ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/PresentCurrent in the package eclipse_pkg_msgs.
typedef struct eclipse_pkg_msgs__msg__PresentCurrent
{
  float data1;
  float data2;
} eclipse_pkg_msgs__msg__PresentCurrent;

// Struct for a sequence of eclipse_pkg_msgs__msg__PresentCurrent.
typedef struct eclipse_pkg_msgs__msg__PresentCurrent__Sequence
{
  eclipse_pkg_msgs__msg__PresentCurrent * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} eclipse_pkg_msgs__msg__PresentCurrent__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__STRUCT_H_
