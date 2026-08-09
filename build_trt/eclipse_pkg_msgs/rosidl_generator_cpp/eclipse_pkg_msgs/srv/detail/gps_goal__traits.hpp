// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from eclipse_pkg_msgs:srv/GpsGoal.idl
// generated code does not contain a copyright notice

#ifndef ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__TRAITS_HPP_
#define ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "eclipse_pkg_msgs/srv/detail/gps_goal__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace eclipse_pkg_msgs
{

namespace srv
{

inline void to_flow_style_yaml(
  const GpsGoal_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: latitude
  {
    out << "latitude: ";
    rosidl_generator_traits::value_to_yaml(msg.latitude, out);
    out << ", ";
  }

  // member: longitude
  {
    out << "longitude: ";
    rosidl_generator_traits::value_to_yaml(msg.longitude, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const GpsGoal_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: latitude
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "latitude: ";
    rosidl_generator_traits::value_to_yaml(msg.latitude, out);
    out << "\n";
  }

  // member: longitude
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "longitude: ";
    rosidl_generator_traits::value_to_yaml(msg.longitude, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const GpsGoal_Request & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace eclipse_pkg_msgs

namespace rosidl_generator_traits
{

[[deprecated("use eclipse_pkg_msgs::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const eclipse_pkg_msgs::srv::GpsGoal_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  eclipse_pkg_msgs::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use eclipse_pkg_msgs::srv::to_yaml() instead")]]
inline std::string to_yaml(const eclipse_pkg_msgs::srv::GpsGoal_Request & msg)
{
  return eclipse_pkg_msgs::srv::to_yaml(msg);
}

template<>
inline const char * data_type<eclipse_pkg_msgs::srv::GpsGoal_Request>()
{
  return "eclipse_pkg_msgs::srv::GpsGoal_Request";
}

template<>
inline const char * name<eclipse_pkg_msgs::srv::GpsGoal_Request>()
{
  return "eclipse_pkg_msgs/srv/GpsGoal_Request";
}

template<>
struct has_fixed_size<eclipse_pkg_msgs::srv::GpsGoal_Request>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<eclipse_pkg_msgs::srv::GpsGoal_Request>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<eclipse_pkg_msgs::srv::GpsGoal_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace eclipse_pkg_msgs
{

namespace srv
{

inline void to_flow_style_yaml(
  const GpsGoal_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: accepted
  {
    out << "accepted: ";
    rosidl_generator_traits::value_to_yaml(msg.accepted, out);
    out << ", ";
  }

  // member: message
  {
    out << "message: ";
    rosidl_generator_traits::value_to_yaml(msg.message, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const GpsGoal_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: accepted
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "accepted: ";
    rosidl_generator_traits::value_to_yaml(msg.accepted, out);
    out << "\n";
  }

  // member: message
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "message: ";
    rosidl_generator_traits::value_to_yaml(msg.message, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const GpsGoal_Response & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace eclipse_pkg_msgs

namespace rosidl_generator_traits
{

[[deprecated("use eclipse_pkg_msgs::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const eclipse_pkg_msgs::srv::GpsGoal_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  eclipse_pkg_msgs::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use eclipse_pkg_msgs::srv::to_yaml() instead")]]
inline std::string to_yaml(const eclipse_pkg_msgs::srv::GpsGoal_Response & msg)
{
  return eclipse_pkg_msgs::srv::to_yaml(msg);
}

template<>
inline const char * data_type<eclipse_pkg_msgs::srv::GpsGoal_Response>()
{
  return "eclipse_pkg_msgs::srv::GpsGoal_Response";
}

template<>
inline const char * name<eclipse_pkg_msgs::srv::GpsGoal_Response>()
{
  return "eclipse_pkg_msgs/srv/GpsGoal_Response";
}

template<>
struct has_fixed_size<eclipse_pkg_msgs::srv::GpsGoal_Response>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<eclipse_pkg_msgs::srv::GpsGoal_Response>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<eclipse_pkg_msgs::srv::GpsGoal_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<eclipse_pkg_msgs::srv::GpsGoal>()
{
  return "eclipse_pkg_msgs::srv::GpsGoal";
}

template<>
inline const char * name<eclipse_pkg_msgs::srv::GpsGoal>()
{
  return "eclipse_pkg_msgs/srv/GpsGoal";
}

template<>
struct has_fixed_size<eclipse_pkg_msgs::srv::GpsGoal>
  : std::integral_constant<
    bool,
    has_fixed_size<eclipse_pkg_msgs::srv::GpsGoal_Request>::value &&
    has_fixed_size<eclipse_pkg_msgs::srv::GpsGoal_Response>::value
  >
{
};

template<>
struct has_bounded_size<eclipse_pkg_msgs::srv::GpsGoal>
  : std::integral_constant<
    bool,
    has_bounded_size<eclipse_pkg_msgs::srv::GpsGoal_Request>::value &&
    has_bounded_size<eclipse_pkg_msgs::srv::GpsGoal_Response>::value
  >
{
};

template<>
struct is_service<eclipse_pkg_msgs::srv::GpsGoal>
  : std::true_type
{
};

template<>
struct is_service_request<eclipse_pkg_msgs::srv::GpsGoal_Request>
  : std::true_type
{
};

template<>
struct is_service_response<eclipse_pkg_msgs::srv::GpsGoal_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

#endif  // ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__TRAITS_HPP_
