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
	uint64_t start_date;
	Pose2d starting_point;
	double starting_speed;
	
	uint64_t end_date;
	Pose2d target_point;
	double target_speed;
	
	double accel;
	double ratio_x; // Stored to avoid multiple similar computing
	double ratio_y; // Stored to avoid multiple similar computing
} SC_data;

// ---------------- Functions -----------------
// --------------- TODO : Add progressive accel for different duration
void Follower::start_SpeedChange(Pose2d target_point, double target_speed, uint64_t duration) 
{
	SC_data.starting_point = this->getActualPosition();
	SC_data.starting_speed = this->getActualFrontSpeed();
	SC_data.start_date = get_date_ms();
	SC_data.target_point = target_point;
	SC_data.target_speed = target_speed;
	SC_data.end_date = SC_data.start_date + duration;
	
	// Temp vars
	double x_0 = SC_data.starting_point.x;
	double x_f = SC_data.target_point.x;
	double theta = target_point.theta;
	double expected_duration = (x_f-x_0)/( target_speed*std::cos(theta) );
	
	// Computed
	SC_data.accel = (target_speed - SC_data.starting_speed)/expected_duration;
	SC_data.ratio_x = std::cos(theta);
	SC_data.ratio_y = std::sin(theta);
}

POS_ERROR Follower::getPosError_SpeedChange()
{
	Pose2d pos = this->getActualPosition();
	double x_R = pos.x;
	double y_R = pos.y;
	
	// Target position computing
	double delta_t = get_date_ms() - SC_data.start_date;
	double v = SC_data.accel*delta_t + SC_data.starting_speed;
	double q = v*delta_t;
	double x_A = SC_data.starting_point.x + q*SC_data.ratio_x;
	double y_A = SC_data.starting_point.y + q*SC_data.ratio_y;
	
	// Error computing
	Pose2d p_A; p_A.x = x_A; p_A.y = y_A;
	double d_RA = distance(p_A,pos);
	double theta_RA = std::atan2(y_A-y_R,x_A-x_R);
	
	POS_ERROR out;
	out.err_longi = d_RA*std::sin(theta_RA);
	out.err_lateral = d_RA*std::cos(theta_RA);
	out.err_dir = pos.theta - SC_data.target_point.theta;
	
	return out;
}

double Follower::getSpeedError_SpeedChange() // ------------------------ TODO
{
	double delta_t = get_date_ms() - SC_data.start_date;
	double v = SC_data.accel*delta_t + SC_data.starting_speed;
	return v + this->getFrontSpeedReference() - this->getActualFrontSpeed();
	/* Feed forward : 	v is the feedforward speed
	 * 					FrontSpeedReference is the speed to add for position following
	 * 					ActualFrontSpeed is feedback speed
	 */
}

bool Follower::isFinished_SpeedChange() // ----------------------------- TODO
{
	uint64_t d = get_date_ms();
	return SC_data.end_date <= d;
}
