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
	std::string axis;
} BW_data;

// ---------------- Functions -----------------
void Follower::start_Backward(Pose2d target_point, char axis)
{
	Pose2d p = this->getActualPosition();
	if(axis == 'x')
	{
		BW_data.target = target_point;
		if(p.x > target_point.x) {BW_data.axis = "-x";}
		else {BW_data.axis = "+x";}
	} else if(axis == 'y') {
		BW_data.target = target_point;
		if(p.y > target_point.y) {BW_data.axis = "-y";}
		else {BW_data.axis = "+y";}
	} else {
		RCLCPP_INFO(this->get_logger(), "Error : Invalid axis for Backward : %c", axis);
		this->goInError();
	}
}

POS_ERROR Follower::getPosError_Backward()
{
	Pose2d pos = this->getActualPosition();
	double x_R = pos.x;
	double y_R = pos.y;
	
	double x_A = BW_data.target.x;
	double y_A = BW_data.target.y;
	
	// Error computing
	double d_RA = distance(pos,BW_data.target);
	double theta_RA = std::atan2(y_A-y_R,x_A-x_R);
	
	POS_ERROR out;
	out.err_longi = 0; // here, we have no hard constraint on speed, so only the lateral error matters
	out.err_lateral = d_RA*std::cos(theta_RA);
	out.err_dir = pos.theta - BW_data.target.theta;
	
	return out;
}

double Follower::getSpeedError_Backward()
{
	return -Scenario::manoeuvre_speed - this->getActualFrontSpeed();
}

bool Follower::isFinished_Backward() // ----------------------------- TODO
{
	Pose2d p = this->getActualPosition();
	if(BW_data.axis == "-x") {return p.x <= BW_data.target.x;}
	else if(BW_data.axis == "+x") {return p.x >= BW_data.target.x;}
	else if(BW_data.axis == "-y") {return p.y <= BW_data.target.y;}
	else if(BW_data.axis == "+y") {return p.y >= BW_data.target.y;}
	else {return false;}
}
