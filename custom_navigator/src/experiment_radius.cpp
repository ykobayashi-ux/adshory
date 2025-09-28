#include "CustomNavigator.hpp"

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "std_msgs/msg/string.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <string>	
#include <ctime>
#include <cmath>
#include <iostream>

double pi = std::acos(-1);

class ExpRadius : public CustomNavigator
{
	public:
		ExpRadius(std::string name = "experiment_radius");
	protected:
		double user_steering_angle;
		double theta_start; // For U-turn detection
		
		bool hasUTurned();
		
		// Overrides from Custom Navigator
		void calc_cmd_speed() override;
		void calc_ref_speed() override;
		void change_state(std::string ord) override;
};

ExpRadius::ExpRadius(std::string name) : CustomNavigator(name)
{
	std::cout << "Enter the desired steering angle : \n";
	std::cin >> this->user_steering_angle;
}

void ExpRadius::calc_cmd_speed()
{
	/* For this application, simply duplicate the reference to have the command
	*/
	//RCLCPP_INFO(this->get_logger(), "call speed callback : %0.2f",this->getActualFrontSpeed());
	this->setFrontSpeedCommand(this->getFrontSpeedReference());
	this->setSteeringAngleCommand(this->getSteeringAngleReference());
}
	
void ExpRadius::calc_ref_speed()
{
	/* Make the robot move with the entered steering angle until having made a U-turn
	*/
	//Pose2d buff = this->getActualPosition();
	//RCLCPP_INFO(this->get_logger(), "call pos callback : %0.2f",buff.x);
	
	if(this->getState() == STATE::Running and !this->hasUTurned()) {
		// Not stopped nor made U-Turn
		if(std::abs(this->getSteeringAngleReference() - this->user_steering_angle) > 0.001) {
			RCLCPP_INFO(this->get_logger(), "New Front Speed reference : %0.2f",0.1);
			this->setFrontSpeedReference(0.1);
			RCLCPP_INFO(this->get_logger(), "New Steering angle reference : %0.2f",this->user_steering_angle);
			this->setSteeringAngleReference(this->user_steering_angle/180.0*pi);
		}
	} else if(this->getFrontSpeedReference() != 0) {
		RCLCPP_INFO(this->get_logger(), "New Front Speed reference : %0.2f",0.0);
		this->setFrontSpeedReference(0.0);
		RCLCPP_INFO(this->get_logger(), "New Steering angle reference : %0.2f",0.0);
		this->setFrontSpeedReference(0.0);
		if(this->getState() != STATE::Stopped) {this->endProgram();}
	}
}

void ExpRadius::change_state(std::string ord)
{
	if(ord == "run")
	{
		this->startProgram();
		this->theta_start = std::fmod(this->getActualPosition().theta,2.0*pi);
		// Note : As we don't know in which intervals the angles are given, we bring it back to [0,2pi]
		RCLCPP_INFO(this->get_logger(), "Programm started\n");
	} else if(ord == "stop" or ord == "pause") {
		this->endProgram();
		RCLCPP_INFO(this->get_logger(), "Programm stopped\n");
	}
}

bool ExpRadius::hasUTurned()
{
	double theta_c = std::fmod(this->getActualPosition().theta,2.0*pi);
	// Note : As we don't know in which intervals the angles are given, we bring it back to [0,2pi]
	double speed = this->getFrontSpeedReference();
	double sa = this->getSteeringAngleReference();
	
	if(speed == 0.0 or sa == 0.0) {return false;}
	
	if( (speed > 0 and sa > 0) or (speed < 0 and sa < 0) )
	{
		// Positive rotation ----------------------------------- TODO : Check steering sign
		if(theta_c >= this->theta_start) {return (theta_c - this->theta_start) > pi;}
		// 2pi not passed : simple difference
		else {return (theta_c + 2.0*pi - this->theta_start) > pi;} 
		// 2pi passed : add 2pi to cancel modulo effect on difference
	} else {
		// Negative rotation ----------------------------------- TODO : Check steering sign
		if(theta_c <= this->theta_start) {return (this->theta_start - theta_c) > pi;}
		// 0 not passed : simple difference
		else {return (this->theta_start + 2.0*pi - theta_c) > pi;} 
		// 0 passed : add 2pi to cancel modulo effect on difference
	}
}

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
	auto navigator = std::make_shared<ExpRadius>();
	rclcpp::spin(navigator);
	rclcpp::shutdown();
	return 0;
};
