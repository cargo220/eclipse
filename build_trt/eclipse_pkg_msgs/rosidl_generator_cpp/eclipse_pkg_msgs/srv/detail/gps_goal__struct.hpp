// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from eclipse_pkg_msgs:srv/GpsGoal.idl
// generated code does not contain a copyright notice

#ifndef ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__STRUCT_HPP_
#define ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__eclipse_pkg_msgs__srv__GpsGoal_Request __attribute__((deprecated))
#else
# define DEPRECATED__eclipse_pkg_msgs__srv__GpsGoal_Request __declspec(deprecated)
#endif

namespace eclipse_pkg_msgs
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct GpsGoal_Request_
{
  using Type = GpsGoal_Request_<ContainerAllocator>;

  explicit GpsGoal_Request_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->latitude = 0.0;
      this->longitude = 0.0;
    }
  }

  explicit GpsGoal_Request_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->latitude = 0.0;
      this->longitude = 0.0;
    }
  }

  // field types and members
  using _latitude_type =
    double;
  _latitude_type latitude;
  using _longitude_type =
    double;
  _longitude_type longitude;

  // setters for named parameter idiom
  Type & set__latitude(
    const double & _arg)
  {
    this->latitude = _arg;
    return *this;
  }
  Type & set__longitude(
    const double & _arg)
  {
    this->longitude = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator> *;
  using ConstRawPtr =
    const eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__eclipse_pkg_msgs__srv__GpsGoal_Request
    std::shared_ptr<eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__eclipse_pkg_msgs__srv__GpsGoal_Request
    std::shared_ptr<eclipse_pkg_msgs::srv::GpsGoal_Request_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const GpsGoal_Request_ & other) const
  {
    if (this->latitude != other.latitude) {
      return false;
    }
    if (this->longitude != other.longitude) {
      return false;
    }
    return true;
  }
  bool operator!=(const GpsGoal_Request_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct GpsGoal_Request_

// alias to use template instance with default allocator
using GpsGoal_Request =
  eclipse_pkg_msgs::srv::GpsGoal_Request_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace eclipse_pkg_msgs


#ifndef _WIN32
# define DEPRECATED__eclipse_pkg_msgs__srv__GpsGoal_Response __attribute__((deprecated))
#else
# define DEPRECATED__eclipse_pkg_msgs__srv__GpsGoal_Response __declspec(deprecated)
#endif

namespace eclipse_pkg_msgs
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct GpsGoal_Response_
{
  using Type = GpsGoal_Response_<ContainerAllocator>;

  explicit GpsGoal_Response_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->accepted = false;
      this->message = "";
    }
  }

  explicit GpsGoal_Response_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : message(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->accepted = false;
      this->message = "";
    }
  }

  // field types and members
  using _accepted_type =
    bool;
  _accepted_type accepted;
  using _message_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _message_type message;

  // setters for named parameter idiom
  Type & set__accepted(
    const bool & _arg)
  {
    this->accepted = _arg;
    return *this;
  }
  Type & set__message(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->message = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator> *;
  using ConstRawPtr =
    const eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__eclipse_pkg_msgs__srv__GpsGoal_Response
    std::shared_ptr<eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__eclipse_pkg_msgs__srv__GpsGoal_Response
    std::shared_ptr<eclipse_pkg_msgs::srv::GpsGoal_Response_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const GpsGoal_Response_ & other) const
  {
    if (this->accepted != other.accepted) {
      return false;
    }
    if (this->message != other.message) {
      return false;
    }
    return true;
  }
  bool operator!=(const GpsGoal_Response_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct GpsGoal_Response_

// alias to use template instance with default allocator
using GpsGoal_Response =
  eclipse_pkg_msgs::srv::GpsGoal_Response_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace eclipse_pkg_msgs

namespace eclipse_pkg_msgs
{

namespace srv
{

struct GpsGoal
{
  using Request = eclipse_pkg_msgs::srv::GpsGoal_Request;
  using Response = eclipse_pkg_msgs::srv::GpsGoal_Response;
};

}  // namespace srv

}  // namespace eclipse_pkg_msgs

#endif  // ECLIPSE_PKG_MSGS__SRV__DETAIL__GPS_GOAL__STRUCT_HPP_
