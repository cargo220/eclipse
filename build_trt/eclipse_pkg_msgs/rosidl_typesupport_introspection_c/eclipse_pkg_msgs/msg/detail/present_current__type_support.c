// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from eclipse_pkg_msgs:msg/PresentCurrent.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "eclipse_pkg_msgs/msg/detail/present_current__rosidl_typesupport_introspection_c.h"
#include "eclipse_pkg_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "eclipse_pkg_msgs/msg/detail/present_current__functions.h"
#include "eclipse_pkg_msgs/msg/detail/present_current__struct.h"


#ifdef __cplusplus
extern "C"
{
#endif

void eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  eclipse_pkg_msgs__msg__PresentCurrent__init(message_memory);
}

void eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_fini_function(void * message_memory)
{
  eclipse_pkg_msgs__msg__PresentCurrent__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_message_member_array[2] = {
  {
    "data1",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(eclipse_pkg_msgs__msg__PresentCurrent, data1),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "data2",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(eclipse_pkg_msgs__msg__PresentCurrent, data2),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_message_members = {
  "eclipse_pkg_msgs__msg",  // message namespace
  "PresentCurrent",  // message name
  2,  // number of fields
  sizeof(eclipse_pkg_msgs__msg__PresentCurrent),
  eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_message_member_array,  // message members
  eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_init_function,  // function to initialize message memory (memory has to be allocated)
  eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_message_type_support_handle = {
  0,
  &eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_eclipse_pkg_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, eclipse_pkg_msgs, msg, PresentCurrent)() {
  if (!eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_message_type_support_handle.typesupport_identifier) {
    eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &eclipse_pkg_msgs__msg__PresentCurrent__rosidl_typesupport_introspection_c__PresentCurrent_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
