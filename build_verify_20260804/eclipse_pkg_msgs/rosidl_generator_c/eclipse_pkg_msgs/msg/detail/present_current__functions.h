// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from eclipse_pkg_msgs:msg/PresentCurrent.idl
// generated code does not contain a copyright notice

#ifndef ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__FUNCTIONS_H_
#define ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "eclipse_pkg_msgs/msg/rosidl_generator_c__visibility_control.h"

#include "eclipse_pkg_msgs/msg/detail/present_current__struct.h"

/// Initialize msg/PresentCurrent message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * eclipse_pkg_msgs__msg__PresentCurrent
 * )) before or use
 * eclipse_pkg_msgs__msg__PresentCurrent__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
bool
eclipse_pkg_msgs__msg__PresentCurrent__init(eclipse_pkg_msgs__msg__PresentCurrent * msg);

/// Finalize msg/PresentCurrent message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
void
eclipse_pkg_msgs__msg__PresentCurrent__fini(eclipse_pkg_msgs__msg__PresentCurrent * msg);

/// Create msg/PresentCurrent message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * eclipse_pkg_msgs__msg__PresentCurrent__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
eclipse_pkg_msgs__msg__PresentCurrent *
eclipse_pkg_msgs__msg__PresentCurrent__create();

/// Destroy msg/PresentCurrent message.
/**
 * It calls
 * eclipse_pkg_msgs__msg__PresentCurrent__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
void
eclipse_pkg_msgs__msg__PresentCurrent__destroy(eclipse_pkg_msgs__msg__PresentCurrent * msg);

/// Check for msg/PresentCurrent message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
bool
eclipse_pkg_msgs__msg__PresentCurrent__are_equal(const eclipse_pkg_msgs__msg__PresentCurrent * lhs, const eclipse_pkg_msgs__msg__PresentCurrent * rhs);

/// Copy a msg/PresentCurrent message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
bool
eclipse_pkg_msgs__msg__PresentCurrent__copy(
  const eclipse_pkg_msgs__msg__PresentCurrent * input,
  eclipse_pkg_msgs__msg__PresentCurrent * output);

/// Initialize array of msg/PresentCurrent messages.
/**
 * It allocates the memory for the number of elements and calls
 * eclipse_pkg_msgs__msg__PresentCurrent__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
bool
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__init(eclipse_pkg_msgs__msg__PresentCurrent__Sequence * array, size_t size);

/// Finalize array of msg/PresentCurrent messages.
/**
 * It calls
 * eclipse_pkg_msgs__msg__PresentCurrent__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
void
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__fini(eclipse_pkg_msgs__msg__PresentCurrent__Sequence * array);

/// Create array of msg/PresentCurrent messages.
/**
 * It allocates the memory for the array and calls
 * eclipse_pkg_msgs__msg__PresentCurrent__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
eclipse_pkg_msgs__msg__PresentCurrent__Sequence *
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__create(size_t size);

/// Destroy array of msg/PresentCurrent messages.
/**
 * It calls
 * eclipse_pkg_msgs__msg__PresentCurrent__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
void
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__destroy(eclipse_pkg_msgs__msg__PresentCurrent__Sequence * array);

/// Check for msg/PresentCurrent message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
bool
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__are_equal(const eclipse_pkg_msgs__msg__PresentCurrent__Sequence * lhs, const eclipse_pkg_msgs__msg__PresentCurrent__Sequence * rhs);

/// Copy an array of msg/PresentCurrent messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_eclipse_pkg_msgs
bool
eclipse_pkg_msgs__msg__PresentCurrent__Sequence__copy(
  const eclipse_pkg_msgs__msg__PresentCurrent__Sequence * input,
  eclipse_pkg_msgs__msg__PresentCurrent__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__FUNCTIONS_H_
