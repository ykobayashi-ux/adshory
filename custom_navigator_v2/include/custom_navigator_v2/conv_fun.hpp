#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/LinearMath/Quaternion.hpp"

#include <cmath>

#ifndef wheelbase
#   define wheelbase 0.65
#endif

// Aliases for lisibility
using Twist = geometry_msgs::msg::Twist;
//using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Pose = geometry_msgs::msg::Pose;
using Pose2d = geometry_msgs::msg::Pose2D;

// ------------------------- Struct declaration -----------------------------------------

typedef struct 
{
	float speed;
	float steering_angle;
} DriveSpeed;

// ------------------------- Conversion Fuctions --------------------------------------
double convert_trans_rot_vel_to_steering_angle(double vel, double omega, double wb);

double convert_steering_angle_to_trans_rot_vel(double vel, double delta, double wb);

void twist_to_ackermann(Twist::SharedPtr data_in, DriveSpeed & out, double wb);

void ackermann_to_twist(DriveSpeed & data_in, Twist::SharedPtr out, double wb);

void PoseToPose2d(const Pose & p, Pose2d & p_2d);

void Pose2dToPose(const Pose2d & p_2d, Pose & p);
