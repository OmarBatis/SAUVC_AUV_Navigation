// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from auv_nav_msgs:msg/BallObservation.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__STRUCT_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'observed_at'
#include "builtin_interfaces/msg/detail/time__struct.hpp"
// Member 'position'
#include "geometry_msgs/msg/detail/point__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__auv_nav_msgs__msg__BallObservation __attribute__((deprecated))
#else
# define DEPRECATED__auv_nav_msgs__msg__BallObservation __declspec(deprecated)
#endif

namespace auv_nav_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct BallObservation_
{
  using Type = BallObservation_<ContainerAllocator>;

  explicit BallObservation_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : observed_at(_init),
    position(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->camera = "";
      this->label = "";
      this->context = "";
      this->flare_colour = "";
      std::fill<typename std::array<double, 9>::iterator, double>(this->position_covariance.begin(), this->position_covariance.end(), 0.0);
      this->pixel_u = 0.0;
      this->pixel_v = 0.0;
      this->pixel_radius = 0.0;
      this->confidence = 0.0;
      this->method = "";
    }
  }

  explicit BallObservation_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : observed_at(_alloc, _init),
    camera(_alloc),
    label(_alloc),
    context(_alloc),
    flare_colour(_alloc),
    position(_alloc, _init),
    position_covariance(_alloc),
    method(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->camera = "";
      this->label = "";
      this->context = "";
      this->flare_colour = "";
      std::fill<typename std::array<double, 9>::iterator, double>(this->position_covariance.begin(), this->position_covariance.end(), 0.0);
      this->pixel_u = 0.0;
      this->pixel_v = 0.0;
      this->pixel_radius = 0.0;
      this->confidence = 0.0;
      this->method = "";
    }
  }

  // field types and members
  using _observed_at_type =
    builtin_interfaces::msg::Time_<ContainerAllocator>;
  _observed_at_type observed_at;
  using _camera_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _camera_type camera;
  using _label_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _label_type label;
  using _context_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _context_type context;
  using _flare_colour_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _flare_colour_type flare_colour;
  using _position_type =
    geometry_msgs::msg::Point_<ContainerAllocator>;
  _position_type position;
  using _position_covariance_type =
    std::array<double, 9>;
  _position_covariance_type position_covariance;
  using _pixel_u_type =
    double;
  _pixel_u_type pixel_u;
  using _pixel_v_type =
    double;
  _pixel_v_type pixel_v;
  using _pixel_radius_type =
    double;
  _pixel_radius_type pixel_radius;
  using _confidence_type =
    double;
  _confidence_type confidence;
  using _method_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _method_type method;

  // setters for named parameter idiom
  Type & set__observed_at(
    const builtin_interfaces::msg::Time_<ContainerAllocator> & _arg)
  {
    this->observed_at = _arg;
    return *this;
  }
  Type & set__camera(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->camera = _arg;
    return *this;
  }
  Type & set__label(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->label = _arg;
    return *this;
  }
  Type & set__context(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->context = _arg;
    return *this;
  }
  Type & set__flare_colour(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->flare_colour = _arg;
    return *this;
  }
  Type & set__position(
    const geometry_msgs::msg::Point_<ContainerAllocator> & _arg)
  {
    this->position = _arg;
    return *this;
  }
  Type & set__position_covariance(
    const std::array<double, 9> & _arg)
  {
    this->position_covariance = _arg;
    return *this;
  }
  Type & set__pixel_u(
    const double & _arg)
  {
    this->pixel_u = _arg;
    return *this;
  }
  Type & set__pixel_v(
    const double & _arg)
  {
    this->pixel_v = _arg;
    return *this;
  }
  Type & set__pixel_radius(
    const double & _arg)
  {
    this->pixel_radius = _arg;
    return *this;
  }
  Type & set__confidence(
    const double & _arg)
  {
    this->confidence = _arg;
    return *this;
  }
  Type & set__method(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->method = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    auv_nav_msgs::msg::BallObservation_<ContainerAllocator> *;
  using ConstRawPtr =
    const auv_nav_msgs::msg::BallObservation_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::BallObservation_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::BallObservation_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::BallObservation_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::BallObservation_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::BallObservation_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::BallObservation_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::BallObservation_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::BallObservation_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__auv_nav_msgs__msg__BallObservation
    std::shared_ptr<auv_nav_msgs::msg::BallObservation_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__auv_nav_msgs__msg__BallObservation
    std::shared_ptr<auv_nav_msgs::msg::BallObservation_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const BallObservation_ & other) const
  {
    if (this->observed_at != other.observed_at) {
      return false;
    }
    if (this->camera != other.camera) {
      return false;
    }
    if (this->label != other.label) {
      return false;
    }
    if (this->context != other.context) {
      return false;
    }
    if (this->flare_colour != other.flare_colour) {
      return false;
    }
    if (this->position != other.position) {
      return false;
    }
    if (this->position_covariance != other.position_covariance) {
      return false;
    }
    if (this->pixel_u != other.pixel_u) {
      return false;
    }
    if (this->pixel_v != other.pixel_v) {
      return false;
    }
    if (this->pixel_radius != other.pixel_radius) {
      return false;
    }
    if (this->confidence != other.confidence) {
      return false;
    }
    if (this->method != other.method) {
      return false;
    }
    return true;
  }
  bool operator!=(const BallObservation_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct BallObservation_

// alias to use template instance with default allocator
using BallObservation =
  auv_nav_msgs::msg::BallObservation_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__BALL_OBSERVATION__STRUCT_HPP_
