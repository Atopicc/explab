#pragma once
#include <std_srvs/srv/empty.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <explab_planners/msg/bspline.hpp>
#include <explab_planners/msg/position_command.hpp>
#include <explab_planners/msg/poly_traj.hpp>
#include <explab_planners/msg/takeoff_land.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <boost/bind.hpp>
#include <any>
#include <cassert>
#include <thread>

// A process owns one Jazzy node. Type erasure allows upstream marker and
// diagnostics publishers to stay in homogeneous containers.
namespace jazzy {
inline rclcpp::Node::SharedPtr node;
inline void init(int argc, char** argv, std::string name) {
  rclcpp::init(argc, argv);
  node = std::make_shared<rclcpp::Node>(
      name, rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
}
inline auto now() { return node->now(); }
inline void spin() { rclcpp::spin(node); }
inline void spinOnce() { rclcpp::spin_some(node); }
using rclcpp::ok;
using rclcpp::Rate;
using rclcpp::shutdown;
using Time = rclcpp::Time;
using Duration = rclcpp::Duration;
struct TimerEvent {};
struct Timer {
  rclcpp::TimerBase::SharedPtr ptr;
  void stop() { ptr->cancel(); }
  void start() { ptr->reset(); }
};
struct TransportHints {
  TransportHints& tcpNoDelay() { return *this; }
};
using Subscriber = rclcpp::SubscriptionBase::SharedPtr;
struct Publisher {
  rclcpp::PublisherBase::SharedPtr ptr;
  size_t getNumSubscribers() const { return ptr ? ptr->get_subscription_count() : 0; }
  template <class T>
  void publish(const T& msg) const {
    if (ptr) std::dynamic_pointer_cast<rclcpp::Publisher<T>>(ptr)->publish(msg);
  }
  template <class T>
  void publish(const std::shared_ptr<T>& msg) const {
    publish(*msg);
  }
};
inline std::string key(std::string k) {
  if (k.size() && k[0] == '/') k.erase(0, 1);
  std::replace(k.begin(), k.end(), '/', '.');
  return k;
}
using ServiceServer = rclcpp::ServiceBase::SharedPtr;
template <class T>
struct Payload {
  using type = T;
};
template <class T>
struct Payload<std::shared_ptr<T>> {
  using type = std::remove_const_t<T>;
};
struct NodeHandle {
  template <class C, class Req, class Res>
  ServiceServer advertiseService(const std::string& name, bool (C::*f)(Req&, Res&), C* obj) {
    return node->create_service<typename std_srvs::srv::Empty>(
        name, [obj, f](std::shared_ptr<Req> q, std::shared_ptr<Res> r) { (obj->*f)(*q, *r); });
  }
  NodeHandle(std::string ns = "") {}
  template <class T>
  bool getParam(const std::string& k, T& out) const {
    auto name = key(k);
    if (!node->has_parameter(name)) return false;
    auto p = node->get_parameter(name);
    if constexpr (std::is_arithmetic_v<T>) {
      if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
        out = T(p.as_int());
      else if (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL)
        out = T(p.as_bool());
      else
        out = T(p.as_double());
    } else
      out = p.get_value<T>();
    return true;
  }
  template <class T>
  void param(const std::string& k, T& out, const T& fallback) const {
    if (!getParam(k, out)) out = fallback;
  }
  template <class T>
  T param(const std::string& k, const T& fallback) const {
    T val;
    param(k, val, fallback);
    return val;
  }
  template <class M>
  Publisher advertise(const std::string& name, int depth, bool latch = false) {
    auto qos = rclcpp::QoS(std::max(depth, 1));
    if (latch) qos.transient_local();
    return {node->create_publisher<M>(name, qos)};
  }
  template <class M = void, class A, class C, class... H>
  Subscriber subscribe(const std::string& name, int depth, void (C::*f)(A), C* obj, H...) {
    using Msg = typename Payload<std::decay_t<A>>::type;
    return node->create_subscription<Msg>(name, std::max(depth, 1),
                                          [obj, f](std::shared_ptr<Msg> m) {
                                            if constexpr (std::is_same_v<Msg, std::decay_t<A>>)
                                              (obj->*f)(*m);
                                            else
                                              (obj->*f)(m);
                                          });
  }
  template <class M = void, class A, class... H>
  Subscriber subscribe(const std::string& name, int depth, void (*f)(A), H...) {
    using Msg = typename Payload<std::decay_t<A>>::type;
    return node->create_subscription<Msg>(name, std::max(depth, 1), [f](std::shared_ptr<Msg> m) {
      if constexpr (std::is_same_v<Msg, std::decay_t<A>>)
        f(*m);
      else
        f(m);
    });
  }
  template <class C>
  Timer createTimer(Duration d, void (C::*f)(const TimerEvent&), C* obj) {
    return {node->create_wall_timer(std::chrono::nanoseconds(d.nanoseconds()),
                                    [obj, f]() { (obj->*f)({}); })};
  }
  Timer createTimer(Duration d, void (*f)(const TimerEvent&)) {
    return {node->create_wall_timer(std::chrono::nanoseconds(d.nanoseconds()), [f]() { f({}); })};
  }
};
}  // namespace jazzy
#define ROS_ASSERT(x) assert(x)
#define ROS_INFO(...) RCLCPP_INFO(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_INFO_STREAM(...) RCLCPP_INFO_STREAM(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_INFO_ONCE(...) RCLCPP_INFO_ONCE(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_INFO_STREAM_ONCE(...) RCLCPP_INFO_STREAM_ONCE(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_INFO_THROTTLE(s, ...)                                                                 \
  RCLCPP_INFO_THROTTLE(jazzy::node->get_logger(), *jazzy::node->get_clock(), int64_t(1000 * (s)), \
                       __VA_ARGS__)
#define ROS_INFO_STREAM_THROTTLE(s, ...)                                            \
  RCLCPP_INFO_STREAM_THROTTLE(jazzy::node->get_logger(), *jazzy::node->get_clock(), \
                              int64_t(1000 * (s)), __VA_ARGS__)
#define ROS_INFO_COND(c, ...)     \
  do {                            \
    if (c) ROS_INFO(__VA_ARGS__); \
  } while (0)
#define ROS_INFO_STREAM_COND(c, ...)     \
  do {                                   \
    if (c) ROS_INFO_STREAM(__VA_ARGS__); \
  } while (0)
#define ROS_WARN(...) RCLCPP_WARN(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_WARN_STREAM(...) RCLCPP_WARN_STREAM(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_WARN_ONCE(...) RCLCPP_WARN_ONCE(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_WARN_STREAM_ONCE(...) RCLCPP_WARN_STREAM_ONCE(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_WARN_THROTTLE(s, ...)                                                                 \
  RCLCPP_WARN_THROTTLE(jazzy::node->get_logger(), *jazzy::node->get_clock(), int64_t(1000 * (s)), \
                       __VA_ARGS__)
#define ROS_WARN_STREAM_THROTTLE(s, ...)                                            \
  RCLCPP_WARN_STREAM_THROTTLE(jazzy::node->get_logger(), *jazzy::node->get_clock(), \
                              int64_t(1000 * (s)), __VA_ARGS__)
#define ROS_WARN_COND(c, ...)     \
  do {                            \
    if (c) ROS_WARN(__VA_ARGS__); \
  } while (0)
#define ROS_WARN_STREAM_COND(c, ...)     \
  do {                                   \
    if (c) ROS_WARN_STREAM(__VA_ARGS__); \
  } while (0)
#define ROS_ERROR(...) RCLCPP_ERROR(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_ERROR_STREAM(...) RCLCPP_ERROR_STREAM(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_ERROR_ONCE(...) RCLCPP_ERROR_ONCE(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_ERROR_STREAM_ONCE(...) RCLCPP_ERROR_STREAM_ONCE(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_ERROR_THROTTLE(s, ...)                                                                 \
  RCLCPP_ERROR_THROTTLE(jazzy::node->get_logger(), *jazzy::node->get_clock(), int64_t(1000 * (s)), \
                        __VA_ARGS__)
#define ROS_ERROR_STREAM_THROTTLE(s, ...)                                            \
  RCLCPP_ERROR_STREAM_THROTTLE(jazzy::node->get_logger(), *jazzy::node->get_clock(), \
                               int64_t(1000 * (s)), __VA_ARGS__)
#define ROS_ERROR_COND(c, ...)     \
  do {                             \
    if (c) ROS_ERROR(__VA_ARGS__); \
  } while (0)
#define ROS_ERROR_STREAM_COND(c, ...)     \
  do {                                    \
    if (c) ROS_ERROR_STREAM(__VA_ARGS__); \
  } while (0)
#define ROS_DEBUG(...) RCLCPP_DEBUG(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_DEBUG_STREAM(...) RCLCPP_DEBUG_STREAM(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_DEBUG_ONCE(...) RCLCPP_DEBUG_ONCE(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_DEBUG_STREAM_ONCE(...) RCLCPP_DEBUG_STREAM_ONCE(jazzy::node->get_logger(), __VA_ARGS__)
#define ROS_DEBUG_THROTTLE(s, ...)                                                                 \
  RCLCPP_DEBUG_THROTTLE(jazzy::node->get_logger(), *jazzy::node->get_clock(), int64_t(1000 * (s)), \
                        __VA_ARGS__)
#define ROS_DEBUG_STREAM_THROTTLE(s, ...)                                            \
  RCLCPP_DEBUG_STREAM_THROTTLE(jazzy::node->get_logger(), *jazzy::node->get_clock(), \
                               int64_t(1000 * (s)), __VA_ARGS__)
#define ROS_DEBUG_COND(c, ...)     \
  do {                             \
    if (c) ROS_DEBUG(__VA_ARGS__); \
  } while (0)
#define ROS_DEBUG_STREAM_COND(c, ...)     \
  do {                                    \
    if (c) ROS_DEBUG_STREAM(__VA_ARGS__); \
  } while (0)

inline std::ostream& operator<<(std::ostream& s, const rclcpp::Time& t) { return s << t.seconds(); }
inline std::ostream& operator<<(std::ostream& s, const rclcpp::Duration& t) {
  return s << t.seconds();
}
inline std::ostream& operator<<(std::ostream& s, const builtin_interfaces::msg::Time& t) {
  return s << rclcpp::Time(t).seconds();
}
