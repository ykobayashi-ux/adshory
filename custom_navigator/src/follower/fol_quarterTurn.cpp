#include "follower.hpp"

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose2_d.hpp"
#include "std_msgs/msg/u_int64.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <string>	
#include <ctime>
#include <cmath>
#include <iostream>

// ---------------- Variables -----------------
struct {
	Pose2d target_point;
	double radius;
	double x_center;
	double y_center;
} QT_data;

// ---------------- Functions -----------------
void Follower::start_QuarterTurn(Pose2d target_point)
{
	QT_data.target_point = target_point;
	
	// Temp vars
	Pose2d p = this->getActualPosition();
	double x_A = p.x;
	double y_A = p.y;
	double x_B = target_point.x;
	double y_B = target_point.y;
	double d_AB = distance(p,target_point);
	double theta_AB = std::atan2(y_B-y_A,x_B-x_A);
	
	// Computed
	QT_data.radius = d_AB/(2*std::sin( p.theta - theta_AB ));
	QT_data.x_center = x_A + QT_data.radius*std::sin(p.theta);
	QT_data.y_center = y_A - QT_data.radius*std::cos(p.theta);
}

POS_ERROR Follower::getPosError_QuarterTurn()
{
	Pose2d pos = this->getActualPosition();
	
	// Error computing
	Pose2d p_C; p_C.x = QT_data.x_center; p_C.y = QT_data.y_center;
	double d_RC = distance(p_C,pos);
	
	POS_ERROR out;
	out.err_longi = 0; // here, we have no hard constraint on speed, so only the lateral error matters
	out.err_lateral = d_RC - QT_data.radius;
	out.err_dir = pos.theta - QT_data.target_point.theta;
	
	return out;
}

double Follower::getSpeedError_QuarterTurn()
{
	return Scenario::manoeuvre_speed - this->getActualFrontSpeed();
}

bool Follower::isFinished_QuarterTurn()
{
	/* This function is valid only for front negative quarter turn, relative low speed
	 * 		and approximate good starting angle corresponding to the target
	 * 		ex : target = pi => starting ~= pi/2
	 */
	 
	// Note : As we don't know in which intervals the angles are given, we bring it back to [-pi,pi]
	double theta_c = this->getActualPosition().theta;
	double angle_dist = std::fmod(QT_data.target_point.theta - theta_c,2.0*cst::pi);
	
	return angle_dist >= 0 and angle_dist <= cst::pi/4;
}
