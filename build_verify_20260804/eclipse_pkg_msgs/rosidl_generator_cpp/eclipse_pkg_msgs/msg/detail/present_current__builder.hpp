// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from eclipse_pkg_msgs:msg/PresentCurrent.idl
// generated code does not contain a copyright notice

#ifndef ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__BUILDER_HPP_
#define ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "eclipse_pkg_msgs/msg/detail/present_current__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace eclipse_pkg_msgs
{

namespace msg
{

namespace builder
{

class Init_PresentCurrent_data2
{
public:
  explicit Init_PresentCurrent_data2(::eclipse_pkg_msgs::msg::PresentCurrent & msg)
  : msg_(msg)
  {}
  ::eclipse_pkg_msgs::msg::PresentCurrent data2(::eclipse_pkg_msgs::msg::PresentCurrent::_data2_type arg)
  {
    msg_.data2 = std::move(arg);
    return std::move(msg_);
  }

private:
  ::eclipse_pkg_msgs::msg::PresentCurrent msg_;
};

class Init_PresentCurrent_data1
{
public:
  Init_PresentCurrent_data1()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_PresentCurrent_data2 data1(::eclipse_pkg_msgs::msg::PresentCurrent::_data1_type arg)
  {
    msg_.data1 = std::move(arg);
    return Init_PresentCurrent_data2(msg_);
  }

private:
  ::eclipse_pkg_msgs::msg::PresentCurrent msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::eclipse_pkg_msgs::msg::PresentCurrent>()
{
  return eclipse_pkg_msgs::msg::builder::Init_PresentCurrent_data1();
}

}  // namespace eclipse_pkg_msgs

#endif  // ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__BUILDER_HPP_
