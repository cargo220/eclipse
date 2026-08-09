// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from eclipse_pkg_msgs:srv/GpsGoal.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "eclipse_pkg_msgs/srv/detail/gps_goal__rosidl_typesupport_introspection_c.h"
#include "eclipse_pkg_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "eclipse_pkg_msgs/srv/detail/gps_goal__functions.h"
#include "eclipse_pkg_msgs/srv/detail/gps_goal__struct.h"


#ifdef __cplusplus
extern "C"
{
#endif

void eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  eclipse_pkg_msgs__srv__GpsGoal_Request__init(message_memory);
}

void eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_fini_function(void * message_memory)
{
  eclipse_pkg_msgs__srv__GpsGoal_Request__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_message_member_array[2] = {
  {
    "latitude",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(eclipse_pkg_msgs__srv__GpsGoal_Request, latitude),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "longitude",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(eclipse_pkg_msgs__srv__GpsGoal_Request, longitude),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_message_members = {
  "eclipse_pkg_msgs__srv",  // message namespace
  "GpsGoal_Request",  // message name
  2,  // number of fields
  sizeof(eclipse_pkg_msgs__srv__GpsGoal_Request),
  eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_message_member_array,  // message members
  eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_init_function,  // function to initialize message memory (memory has to be allocated)
  eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_message_type_support_handle = {
  0,
  &eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_eclipse_pkg_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, eclipse_pkg_msgs, srv, GpsGoal_Request)() {
  if (!eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_message_type_support_handle.typesupport_identifier) {
    eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &eclipse_pkg_msgs__srv__GpsGoal_Request__rosidl_typesupport_introspection_c__GpsGoal_Request_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include <stddef.h>
// already included above
// #include "eclipse_pkg_msgs/srv/detail/gps_goal__rosidl_typesupport_introspection_c.h"
// already included above
// #include "eclipse_pkg_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "eclipse_pkg_msgs/srv/detail/gps_goal__functions.h"
// already included above
// #include "eclipse_pkg_msgs/srv/detail/gps_goal__struct.h"


// Include directives for member types
// Member `message`
#include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  eclipse_pkg_msgs__srv__GpsGoal_Response__init(message_memory);
}

void eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_fini_function(void * message_memory)
{
  eclipse_pkg_msgs__srv__GpsGoal_Response__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_message_member_array[2] = {
  {
    "accepted",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(eclipse_pkg_msgs__srv__GpsGoal_Response, accepted),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "message",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(eclipse_pkg_msgs__srv__GpsGoal_Response, message),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_message_members = {
  "eclipse_pkg_msgs__srv",  // message namespace
  "GpsGoal_Response",  // message name
  2,  // number of fields
  sizeof(eclipse_pkg_msgs__srv__GpsGoal_Response),
  eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_message_member_array,  // message members
  eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_init_function,  // function to initialize message memory (memory has to be allocated)
  eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_message_type_support_handle = {
  0,
  &eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_eclipse_pkg_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, eclipse_pkg_msgs, srv, GpsGoal_Response)() {
  if (!eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_message_type_support_handle.typesupport_identifier) {
    eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &eclipse_pkg_msgs__srv__GpsGoal_Response__rosidl_typesupport_introspection_c__GpsGoal_Response_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "eclipse_pkg_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "eclipse_pkg_msgs/srv/detail/gps_goal__rosidl_typesupport_introspection_c.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/service_introspection.h"

// this is intentionally not const to allow initialization later to prevent an initialization race
static rosidl_typesupport_introspection_c__ServiceMembers eclipse_pkg_msgs__srv__detail__gps_goal__rosidl_typesupport_introspection_c__GpsGoal_service_members = {
  "eclipse_pkg_msgs__srv",  // service namespace
  "GpsGoal",  // service name
  // these two fields are initialized below on the first access
  NULL,  // request message
  // eclipse_pkg_msgs__srv__detail__gps_goal__rosidl_typesupport_introspection_c__GpsGoal_Request_message_type_support_handle,
  NULL  // response message
  // eclipse_pkg_msgs__srv__detail__gps_goal__rosidl_typesupport_introspection_c__GpsGoal_Response_message_type_support_handle
};

static rosidl_service_type_support_t eclipse_pkg_msgs__srv__detail__gps_goal__rosidl_typesupport_introspection_c__GpsGoal_service_type_support_handle = {
  0,
  &eclipse_pkg_msgs__srv__detail__gps_goal__rosidl_typesupport_introspection_c__GpsGoal_service_members,
  get_service_typesupport_handle_function,
};

// Forward declaration of request/response type support functions
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, eclipse_pkg_msgs, srv, GpsGoal_Request)();

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, eclipse_pkg_msgs, srv, GpsGoal_Response)();

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_eclipse_pkg_msgs
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_c, eclipse_pkg_msgs, srv, GpsGoal)() {
  if (!eclipse_pkg_msgs__srv__detail__gps_goal__rosidl_typesupport_introspection_c__GpsGoal_service_type_support_handle.typesupport_identifier) {
    eclipse_pkg_msgs__srv__detail__gps_goal__rosidl_typesupport_introspection_c__GpsGoal_service_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  rosidl_typesupport_introspection_c__ServiceMembers * service_members =
    (rosidl_typesupport_introspection_c__ServiceMembers *)eclipse_pkg_msgs__srv__detail__gps_goal__rosidl_typesupport_introspection_c__GpsGoal_service_type_support_handle.data;

  if (!service_members->request_members_) {
    service_members->request_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, eclipse_pkg_msgs, srv, GpsGoal_Request)()->data;
  }
  if (!service_members->response_members_) {
    service_members->response_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, eclipse_pkg_msgs, srv, GpsGoal_Response)()->data;
  }

  return &eclipse_pkg_msgs__srv__detail__gps_goal__rosidl_typesupport_introspection_c__GpsGoal_service_type_support_handle;
}
