// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from eclipse_pkg_msgs:msg/PresentCurrent.idl
// generated code does not contain a copyright notice

#ifndef ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__STRUCT_HPP_
#define ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__eclipse_pkg_msgs__msg__PresentCurrent __attribute__((deprecated))
#else
# define DEPRECATED__eclipse_pkg_msgs__msg__PresentCurrent __declspec(deprecated)
#endif

namespace eclipse_pkg_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct PresentCurrent_
{
  using Type = PresentCurrent_<ContainerAllocator>;

  explicit PresentCurrent_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->data1 = 0.0f;
      this->data2 = 0.0f;
    }
  }

  explicit PresentCurrent_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->data1 = 0.0f;
      this->data2 = 0.0f;
    }
  }

  // field types and members
  using _data1_type =
    float;
  _data1_type data1;
  using _data2_type =
    float;
  _data2_type data2;

  // setters for named parameter idiom
  Type & set__data1(
    const float & _arg)
  {
    this->data1 = _arg;
    return *this;
  }
  Type & set__data2(
    const float & _arg)
  {
    this->data2 = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator> *;
  using ConstRawPtr =
    const eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__eclipse_pkg_msgs__msg__PresentCurrent
    std::shared_ptr<eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__eclipse_pkg_msgs__msg__PresentCurrent
    std::shared_ptr<eclipse_pkg_msgs::msg::PresentCurrent_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const PresentCurrent_ & other) const
  {
    if (this->data1 != other.data1) {
      return false;
    }
    if (this->data2 != other.data2) {
      return false;
    }
    return true;
  }
  bool operator!=(const PresentCurrent_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct PresentCurrent_

// alias to use template instance with default allocator
using PresentCurrent =
  eclipse_pkg_msgs::msg::PresentCurrent_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace eclipse_pkg_msgs

#endif  // ECLIPSE_PKG_MSGS__MSG__DETAIL__PRESENT_CURRENT__STRUCT_HPP_
