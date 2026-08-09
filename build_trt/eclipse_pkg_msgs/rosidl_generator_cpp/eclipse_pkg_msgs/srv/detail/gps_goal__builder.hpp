// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from eclipse_pkg_msgs:srv/GpsGoal.idl
// generated code does not contain a copyright notice

#ifndef ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__BUILDER_HPP_
#define ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "eclipse_pkg_msgs/srv/detail/gps_goal__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace eclipse_pkg_msgs
{

namespace srv
{

namespace builder
{

class Init_GpsGoal_Request_longitude
{
public:
  explicit Init_GpsGoal_Request_longitude(::eclipse_pkg_msgs::srv::GpsGoal_Request & msg)
  : msg_(msg)
  {}
  ::eclipse_pkg_msgs::srv::GpsGoal_Request longitude(::eclipse_pkg_msgs::srv::GpsGoal_Request::_longitude_type arg)
  {
    msg_.longitude = std::move(arg);
    return std::move(msg_);
  }

private:
  ::eclipse_pkg_msgs::srv::GpsGoal_Request msg_;
};

class Init_GpsGoal_Request_latitude
{
public:
  Init_GpsGoal_Request_latitude()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_GpsGoal_Request_longitude latitude(::eclipse_pkg_msgs::srv::GpsGoal_Request::_latitude_type arg)
  {
    msg_.latitude = std::move(arg);
    return Init_GpsGoal_Request_longitude(msg_);
  }

private:
  ::eclipse_pkg_msgs::srv::GpsGoal_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::eclipse_pkg_msgs::srv::GpsGoal_Request>()
{
  return eclipse_pkg_msgs::srv::builder::Init_GpsGoal_Request_latitude();
}

}  // namespace eclipse_pkg_msgs


namespace eclipse_pkg_msgs
{

namespace srv
{

namespace builder
{

class Init_GpsGoal_Response_message
{
public:
  explicit Init_GpsGoal_Response_message(::eclipse_pkg_msgs::srv::GpsGoal_Response & msg)
  : msg_(msg)
  {}
  ::eclipse_pkg_msgs::srv::GpsGoal_Response message(::eclipse_pkg_msgs::srv::GpsGoal_Response::_message_type arg)
  {
    msg_.message = std::move(arg);
    return std::move(msg_);
  }

private:
  ::eclipse_pkg_msgs::srv::GpsGoal_Response msg_;
};

class Init_GpsGoal_Response_accepted
{
public:
  Init_GpsGoal_Response_accepted()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_GpsGoal_Response_message accepted(::eclipse_pkg_msgs::srv::GpsGoal_Response::_accepted_type arg)
  {
    msg_.accepted = std::move(arg);
    return Init_GpsGoal_Response_message(msg_);
  }

private:
  ::eclipse_pkg_msgs::srv::GpsGoal_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::eclipse_pkg_msgs::srv::GpsGoal_Response>()
{
  return eclipse_pkg_msgs::srv::builder::Init_GpsGoal_Response_accepted();
}

}  // namespace eclipse_pkg_msgs

#endif  // ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__BUILDER_HPP_
