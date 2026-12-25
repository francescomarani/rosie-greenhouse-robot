#ifndef GREENHOUSE_EXPLORATION__GEOMETRY_UTILS_HPP_
#define GREENHOUSE_EXPLORATION__GEOMETRY_UTILS_HPP_

#include "geometry_msgs/msg/quaternion.hpp"

namespace greenhouse_exploration
{

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q);
geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw);
double angleDistance(double a, double b);
double distance2d(double ax, double ay, double bx, double by);

}  // namespace greenhouse_exploration

#endif  // GREENHOUSE_EXPLORATION__GEOMETRY_UTILS_HPP_
