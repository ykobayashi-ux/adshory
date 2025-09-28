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
	Pose2d target;
	uint64_t start_date;
	
	double ratio_x; // Stored to avoid multiple similar computing
	double ratio_y; // Stored to avoid multiple similar computing
} FL_data;

// ---------------- Functions -----------------
void Follower::start_Follow()
{
	FL_data.start_date = get_date_ms();
	FL_data.target = Scenario::pt_endMatch;
	
	FL_data.ratio_x = std::cos(FL_data.target.theta);
	FL_data.ratio_y = std::sin(FL_data.target.theta);
}

POS_ERROR Follower::getPosError_Follow()
{
	Pose2d pos = this->getActualPosition();
	double x_R = pos.x;
	double y_R = pos.y;
	
	// Target position computing
	double delta_t = get_date_ms() - FL_data.start_date;
	double x_A = Scenario::pt_rdv.x + Scenario::matching_speed*delta_t*FL_data.ratio_x;
	double y_A = Scenario::pt_rdv.y + Scenario::matching_speed*delta_t*FL_data.ratio_y;
	
	// Error computing
	Pose2d p_A; p_A.x = x_A; p_A.y = y_A;
	double d_RA = distance(p_A,pos);
	double theta_RA = std::atan2(y_A-y_R,x_A-x_R);
	
	POS_ERROR out;
	out.err_longi = d_RA*std::sin(theta_RA);
	out.err_lateral = d_RA*std::cos(theta_RA);
	out.err_dir = pos.theta - FL_data.target.theta;
	
	return out;
}

double Follower::getSpeedError_Follow()
{
	return Scenario::matching_speed + this->getFrontSpeedReference() - this->getActualFrontSpeed();
	/* Feed forward : 	matching_speed is the feedforward speed
	 * 					FrontSpeedReference is the speed to add for position following
	 * 					ActualFrontSpeed is feedback speed
	 */
}

bool Follower::isFinished_Follow()
{
	Pose2d p = this->getActualPosition();
	return p.x >= FL_data.target.x;
}
