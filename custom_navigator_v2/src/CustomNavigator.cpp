#include "CustomNavigator.hpp"

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "std_msgs/msg/string.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <chrono>
#include <functional>
#include <memory>
#include <string>	
#include <ctime>
#include <cmath>

using std::placeholders::_1;

// Aliases for lisibility
using Twist = geometry_msgs::msg::Twist;
//using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Pose = geometry_msgs::msg::Pose;
using Pose2d = geometry_msgs::msg::Pose2D;

using namespace std::chrono_literals;

CustomNavigator::CustomNavigator(
	std::string name
	) : Node(name)
{	
	// ------------ Starting Values
	this->setFrontSpeedCommand(0.0);
	this->setSteeringAngleCommand(0.0);
	this->setFrontSpeedReference(0.0);
	this->setSteeringAngleReference(0.0);
	
	// ------------ ROS
	// Subscribed : speed (/rover_velocity)
	sub_speed_ = this->create_subscription<Twist>
		("rover_velocity", 10,
		std::bind(&CustomNavigator::speed_callback, this, _1));
	
	// Subscribed : order (/nav_order)
	sub_order_ = this->create_subscription
		<std_msgs::msg::String>
		("nav_order", 10,
		std::bind(&CustomNavigator::order_callback, this, _1));
	
	// Published : cmd_speed (/cmd_vel_collision_monitor)
	pub_cmd_speed_ = this->create_publisher<Twist>
		("cmd_vel_collision_monitor", 10);
};

// ------------------------- State Control ----------
void CustomNavigator::startProgram() 
{
	if(this->nav_state == STATE::Stopped) {
		this->timer_ = this->create_wall_timer(
			100ms, std::bind(&CustomNavigator::loop_fct, this));
		this->setState(STATE::Running);
		time(&this->start_date);
	}
}

void CustomNavigator::endProgram() 
{
	if(this->nav_state == STATE::Running) 
	{
		// Reset
		this->setFrontSpeedCommand(0.0);
		this->setSteeringAngleCommand(0.0);
		this->setFrontSpeedReference(0.0);
		this->setSteeringAngleReference(0.0);
		this->send_cmd_speed();
		
		this->timer_->cancel();
		this->setState(STATE::Stopped);
	}
}

// ------------------------- Loop functions ----------------
void CustomNavigator::loop_fct()
{
	this->loc.loopLocalize();
	this->calc_ref_speed();
	this->calc_cmd_speed();
	this->send_cmd_speed();
}

void CustomNavigator::send_cmd_speed()
{
	/* Convert the command into Twist
	 * Publish it on ROS (topic : /cmd_vel_collision_monitor)
	*/
	
	DriveSpeed buff;

	buff.speed = this->getFrontSpeedCommand();
	buff.steering_angle = this->getSteeringAngleCommand();
	
	time(&this->timestamp);
	RCLCPP_INFO(this->get_logger(), "Data sent (cmd_speed) : %s",ctime(&this->timestamp));
	RCLCPP_INFO(this->get_logger(), "Current front command: %.2f", buff.speed);
	RCLCPP_INFO(this->get_logger(), "Current steer command: %.2f\n", buff.steering_angle);
	
	//RCLCPP_INFO(this->get_logger(), "Not Finished ! \n");
	
	Twist::SharedPtr t( new Twist() );
	ackermann_to_twist(buff,t,wheelbase);
	
	//RCLCPP_INFO(this->get_logger(), "Neither Finished ! \n");
	//RCLCPP_INFO(this->get_logger(), "Equivalent Twist front command: %.2f", t->linear.x);
	//RCLCPP_INFO(this->get_logger(), "Equivalent Twist steer command: %.2f\n", t->angular.z);
		
	pub_cmd_speed_->publish(*t);
	
	//RCLCPP_INFO(this->get_logger(), "Finished ! \n");
};

// ------------------------- Callback functions ----------------
void CustomNavigator::speed_callback(const Twist::SharedPtr msg)
{
	/* Store in speed the returned datas
	*/
	twist_to_ackermann(msg,this->speed,wheelbase);
	
	time(&this->timestamp);
	//RCLCPP_INFO(this->get_logger(), "Data received (speed) : %s",
	//	ctime(&this->timestamp));
	//RCLCPP_INFO(this->get_logger(), "Current front speed: %.2f",
	//	this->getActualFrontSpeed());
	//RCLCPP_INFO(this->get_logger(), "Current steer speed: %.2f\n",
	//	this->getActualSteeringAngle());
};

void CustomNavigator::order_callback(const std_msgs::msg::String::SharedPtr msg)
{
	/* Verify if the order is correct
	 * Run the external function corresponding
	 */
	
	std::string order = "";
	for(int i1 = 0; i1 < NB_ORDERS; i1++)
	{
		if(msg->data == ORDERS[i1]) {order = ORDERS[i1];}
	}
	if(order != "")
	{
		this->change_state(order);
		
	} else {
		RCLCPP_INFO(this->get_logger(), "ERROR : Invalid command name\n");
	}
};

Pose2d CustomNavigator::convertPos(Pose2d p)
{
	// Default function : No coordonate system modification
	return p;
}
