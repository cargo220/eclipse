// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from eclipse_pkg_msgs:msg/PresentCurrent.idl
// generated code does not contain a copyright notice

#ifndef ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__TRAITS_HPP_
#define ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "eclipse_pkg_msgs/msg/detail/present_current__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace eclipse_pkg_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const PresentCurrent & msg,
  std::ostream & out)
{
  out << "{";
  // member: data1
  {
    out << "data1: ";
    rosidl_generator_traits::value_to_yaml(msg.data1, out);
    out << ", ";
  }

  // member: data2
  {
    out << "data2: ";
    rosidl_generator_traits::value_to_yaml(msg.data2, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const PresentCurrent & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: data1
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "data1: ";
    rosidl_generator_traits::value_to_yaml(msg.data1, out);
    out << "\n";
  }

  // member: data2
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "data2: ";
    rosidl_generator_traits::value_to_yaml(msg.data2, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const PresentCurrent & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace eclipse_pkg_msgs

namespace rosidl_generator_traits
{

[[deprecated("use eclipse_pkg_msgs::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const eclipse_pkg_msgs::msg::PresentCurrent & msg,
  std::ostream & out, size_t indentation = 0)
{
  eclipse_pkg_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use eclipse_pkg_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const eclipse_pkg_msgs::msg::PresentCurrent & msg)
{
  return eclipse_pkg_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<eclipse_pkg_msgs::msg::PresentCurrent>()
{
  return "eclipse_pkg_msgs::msg::PresentCurrent";
}

template<>
inline const char * name<eclipse_pkg_msgs::msg::PresentCurrent>()
{
  return "eclipse_pkg_msgs/msg/PresentCurrent";
}

template<>
struct has_fixed_size<eclipse_pkg_msgs::msg::PresentCurrent>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<eclipse_pkg_msgs::msg::PresentCurrent>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<eclipse_pkg_msgs::msg::PresentCurrent>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__TRAITS_HPP_
