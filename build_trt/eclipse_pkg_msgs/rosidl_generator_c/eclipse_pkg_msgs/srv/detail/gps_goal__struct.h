// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from eclipse_pkg_msgs:srv/GpsGoal.idl
// generated code does not contain a copyright notice

#ifndef ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__STRUCT_H_
#define ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in srv/GpsGoal in the package eclipse_pkg_msgs.
typedef struct eclipse_pkg_msgs__srv__GpsGoal_Request
{
  double latitude;
  double longitude;
} eclipse_pkg_msgs__srv__GpsGoal_Request;

// Struct for a sequence of eclipse_pkg_msgs__srv__GpsGoal_Request.
typedef struct eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence
{
  eclipse_pkg_msgs__srv__GpsGoal_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'message'
#include "rosidl_runtime_c/string.h"

/// Struct defined in srv/GpsGoal in the package eclipse_pkg_msgs.
typedef struct eclipse_pkg_msgs__srv__GpsGoal_Response
{
  bool accepted;
  rosidl_runtime_c__String message;
} eclipse_pkg_msgs__srv__GpsGoal_Response;

// Struct for a sequence of eclipse_pkg_msgs__srv__GpsGoal_Response.
typedef struct eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence
{
  eclipse_pkg_msgs__srv__GpsGoal_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__STRUCT_H_
