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

// ---------------- Type ----------------------
enum struct AJUST_STATE {
	Off, Braque, ContreBraque, Avance
};

// ---------------- Variables -----------------
struct {
	Pose2d target_point;
	char axis;
	double gap;
	AJUST_STATE state = AJUST_STATE::Off;
} AJ_data;

// ---------------- Functions -----------------
void Follower::start_Adjustment(Pose2d target_point, char axis) // ----- TODO
{
	/* 	
	 * The axis correspond to the coordonate that needs to be ajusted,
	 * Which means that the robot will tend to move more on the other axis
	*/
	if(axis == 'x' || axis == 'y') {
		AJ_data.axis = axis;
		AJ_data.target_point = target_point;
		
		if(axis == 'x') {
			AJ_data.gap = std::abs(
				this->getActualPosition().x - target_point.x);
		} else {
			AJ_data.gap = std::abs(
				this->getActualPosition().y - target_point.y);
		}
		
		AJ_data.state = AJUST_STATE::Braque;
		
	} else {
		RCLCPP_INFO(this->get_logger(), "Error : Invalid axis for Adjustment : %c", axis);
		this->goInError();
	}
}

POS_ERROR Follower::getPosError_Adjustment() // ----------------------- TODO
{
	return POS_ERROR();
}

double Follower::getSpeedError_Adjustment() // ------------------------ TODO
{
	return -Scenario::manoeuvre_speed - this->getActualFrontSpeed();
}

bool Follower::isFinished_Adjustment() // ----------------------------- TODO
{
	Pose2d p = this->getActualPosition();
	p.x = p.x - AJ_data.target_point.x;
	p.y = p.y - AJ_data.target_point.y;
	return  std::abs(p.x*p.x + p.y*p.y) <= Scenario::start_preci;
}

