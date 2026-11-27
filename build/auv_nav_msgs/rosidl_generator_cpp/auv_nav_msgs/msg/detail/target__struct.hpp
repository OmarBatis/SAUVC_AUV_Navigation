// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from auv_nav_msgs:msg/Target.idl
// generated code does not contain a copyright notice

#ifndef AUV_NAV_MSGS__MSG__DETAIL__TARGET__STRUCT_HPP_
#define AUV_NAV_MSGS__MSG__DETAIL__TARGET__STRUCT_HPP_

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
// Member 'normal'
#include "geometry_msgs/msg/detail/vector3__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__auv_nav_msgs__msg__Target __attribute__((deprecated))
#else
# define DEPRECATED__auv_nav_msgs__msg__Target __declspec(deprecated)
#endif

namespace auv_nav_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct Target_
{
  using Type = Target_<ContainerAllocator>;

  explicit Target_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : observed_at(_init),
    position(_init),
    normal(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->track_id = 0ul;
      this->hits = 0;
      this->class_id = 0;
      this->label = "";
      this->confidence = 0.0f;
      this->range_from_camera = 0.0f;
      std::fill<typename std::array<double, 9>::iterator, double>(this->position_covariance.begin(), this->position_covariance.end(), 0.0);
      this->normal_valid = false;
      this->radius = 0.0f;
      this->height = 0.0f;
      this->camera = "";
      this->method = "";
    }
  }

  explicit Target_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : observed_at(_alloc, _init),
    label(_alloc),
    position(_alloc, _init),
    position_covariance(_alloc),
    normal(_alloc, _init),
    camera(_alloc),
    method(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->track_id = 0ul;
      this->hits = 0;
      this->class_id = 0;
      this->label = "";
      this->confidence = 0.0f;
      this->range_from_camera = 0.0f;
      std::fill<typename std::array<double, 9>::iterator, double>(this->position_covariance.begin(), this->position_covariance.end(), 0.0);
      this->normal_valid = false;
      this->radius = 0.0f;
      this->height = 0.0f;
      this->camera = "";
      this->method = "";
    }
  }

  // field types and members
  using _observed_at_type =
    builtin_interfaces::msg::Time_<ContainerAllocator>;
  _observed_at_type observed_at;
  using _track_id_type =
    uint32_t;
  _track_id_type track_id;
  using _hits_type =
    uint16_t;
  _hits_type hits;
  using _class_id_type =
    uint8_t;
  _class_id_type class_id;
  using _label_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _label_type label;
  using _confidence_type =
    float;
  _confidence_type confidence;
  using _range_from_camera_type =
    float;
  _range_from_camera_type range_from_camera;
  using _position_type =
    geometry_msgs::msg::Point_<ContainerAllocator>;
  _position_type position;
  using _position_covariance_type =
    std::array<double, 9>;
  _position_covariance_type position_covariance;
  using _normal_type =
    geometry_msgs::msg::Vector3_<ContainerAllocator>;
  _normal_type normal;
  using _normal_valid_type =
    bool;
  _normal_valid_type normal_valid;
  using _radius_type =
    float;
  _radius_type radius;
  using _height_type =
    float;
  _height_type height;
  using _camera_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _camera_type camera;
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
  Type & set__track_id(
    const uint32_t & _arg)
  {
    this->track_id = _arg;
    return *this;
  }
  Type & set__hits(
    const uint16_t & _arg)
  {
    this->hits = _arg;
    return *this;
  }
  Type & set__class_id(
    const uint8_t & _arg)
  {
    this->class_id = _arg;
    return *this;
  }
  Type & set__label(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->label = _arg;
    return *this;
  }
  Type & set__confidence(
    const float & _arg)
  {
    this->confidence = _arg;
    return *this;
  }
  Type & set__range_from_camera(
    const float & _arg)
  {
    this->range_from_camera = _arg;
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
  Type & set__normal(
    const geometry_msgs::msg::Vector3_<ContainerAllocator> & _arg)
  {
    this->normal = _arg;
    return *this;
  }
  Type & set__normal_valid(
    const bool & _arg)
  {
    this->normal_valid = _arg;
    return *this;
  }
  Type & set__radius(
    const float & _arg)
  {
    this->radius = _arg;
    return *this;
  }
  Type & set__height(
    const float & _arg)
  {
    this->height = _arg;
    return *this;
  }
  Type & set__camera(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->camera = _arg;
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
    auv_nav_msgs::msg::Target_<ContainerAllocator> *;
  using ConstRawPtr =
    const auv_nav_msgs::msg::Target_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::Target_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<auv_nav_msgs::msg::Target_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::Target_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::Target_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      auv_nav_msgs::msg::Target_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<auv_nav_msgs::msg::Target_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::Target_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<auv_nav_msgs::msg::Target_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__auv_nav_msgs__msg__Target
    std::shared_ptr<auv_nav_msgs::msg::Target_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__auv_nav_msgs__msg__Target
    std::shared_ptr<auv_nav_msgs::msg::Target_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Target_ & other) const
  {
    if (this->observed_at != other.observed_at) {
      return false;
    }
    if (this->track_id != other.track_id) {
      return false;
    }
    if (this->hits != other.hits) {
      return false;
    }
    if (this->class_id != other.class_id) {
      return false;
    }
    if (this->label != other.label) {
      return false;
    }
    if (this->confidence != other.confidence) {
      return false;
    }
    if (this->range_from_camera != other.range_from_camera) {
      return false;
    }
    if (this->position != other.position) {
      return false;
    }
    if (this->position_covariance != other.position_covariance) {
      return false;
    }
    if (this->normal != other.normal) {
      return false;
    }
    if (this->normal_valid != other.normal_valid) {
      return false;
    }
    if (this->radius != other.radius) {
      return false;
    }
    if (this->height != other.height) {
      return false;
    }
    if (this->camera != other.camera) {
      return false;
    }
    if (this->method != other.method) {
      return false;
    }
    return true;
  }
  bool operator!=(const Target_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Target_

// alias to use template instance with default allocator
using Target =
  auv_nav_msgs::msg::Target_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace auv_nav_msgs

#endif  // AUV_NAV_MSGS__MSG__DETAIL__TARGET__STRUCT_HPP_
