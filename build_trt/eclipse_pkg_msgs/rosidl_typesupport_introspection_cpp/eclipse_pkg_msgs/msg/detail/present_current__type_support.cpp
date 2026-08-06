// generated from rosidl_typesupport_introspection_cpp/resource/idl__type_support.cpp.em
// with input from eclipse_pkg_msgs:msg/PresentCurrent.idl
// generated code does not contain a copyright notice

#include "array"
#include "cstddef"
#include "string"
#include "vector"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_interface/macros.h"
#include "eclipse_pkg_msgs/msg/detail/present_current__struct.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace eclipse_pkg_msgs
{

namespace msg
{

namespace rosidl_typesupport_introspection_cpp
{

void PresentCurrent_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) eclipse_pkg_msgs::msg::PresentCurrent(_init);
}

void PresentCurrent_fini_function(void * message_memory)
{
  auto typed_message = static_cast<eclipse_pkg_msgs::msg::PresentCurrent *>(message_memory);
  typed_message->~PresentCurrent();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember PresentCurrent_message_member_array[2] = {
  {
    "data1",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(eclipse_pkg_msgs::msg::PresentCurrent, data1),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "data2",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(eclipse_pkg_msgs::msg::PresentCurrent, data2),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers PresentCurrent_message_members = {
  "eclipse_pkg_msgs::msg",  // message namespace
  "PresentCurrent",  // message name
  2,  // number of fields
  sizeof(eclipse_pkg_msgs::msg::PresentCurrent),
  PresentCurrent_message_member_array,  // message members
  PresentCurrent_init_function,  // function to initialize message memory (memory has to be allocated)
  PresentCurrent_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t PresentCurrent_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &PresentCurrent_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace msg

}  // namespace eclipse_pkg_msgs


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<eclipse_pkg_msgs::msg::PresentCurrent>()
{
  return &::eclipse_pkg_msgs::msg::rosidl_typesupport_introspection_cpp::PresentCurrent_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, eclipse_pkg_msgs, msg, PresentCurrent)() {
  return &::eclipse_pkg_msgs::msg::rosidl_typesupport_introspection_cpp::PresentCurrent_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif
