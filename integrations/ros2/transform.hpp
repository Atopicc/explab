#pragma once
#include "adapter.hpp"
#include <kindr/minimal/quat-transformation.h>

namespace tf2 {
template <class T>
void transformMsgToKindr(const geometry_msgs::msg::Transform& msg,
                         kindr::minimal::QuatTransformationTemplate<T>* dst) {
  const auto& q = msg.rotation;
  const auto& p = msg.translation;
  *dst = kindr::minimal::QuatTransformationTemplate<T>(Eigen::Quaternion<T>(q.w, q.x, q.y, q.z),
                                                       Eigen::Matrix<T, 3, 1>(p.x, p.y, p.z));
}
}  // namespace tf2
