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
	std::string name,
	double wl
	) : Node(name),wheelbase_(wl)
{	
	// ------------ Starting Values
	this->setFrontSpeedCommand(0.0);
	this->setSteeringAngleCommand(0.0);
	this->setFrontSpeedReference(0.0);
	this->setSteeringAngleReference(0.0);
	this->setPreCmd();
	
	// ------------ ROS
	// Subscribed : speed (/rover_velocity)
	sub_speed_ = this->create_subscription<Twist>
		("rover_velocity", 10,
		std::bind(&CustomNavigator::speed_callback, this, _1));
		
	// Subscribed : position (/pose)
	sub_pos_ = this->create_subscription
		<geometry_msgs::msg::PoseWithCovarianceStamped>
		("pose", 10,
		std::bind(&CustomNavigator::pos_callback, this, _1));
	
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

// ------------------------- Callback functions ----------------
void CustomNavigator::loop_fct()
{
	this->calc_ref_speed();
	this->calc_cmd_speed();
	this->send_cmd_speed();
}

void CustomNavigator::send_cmd_speed()
{
	/* Convert the command into Twist
	 * Publish it on ROS (topic : /cmd_vel_collision_monitor)
	*/
	//if(this->isCommandChanged())
	//{
		this->setPreCmd();
		DriveSpeed buff;
	
		buff.speed = this->getFrontSpeedCommand();
		buff.steering_angle = this->getSteeringAngleCommand();
	
		time(&this->timestamp);
		RCLCPP_INFO(this->get_logger(), "Data sent (cmd_speed) : %s",ctime(&this->timestamp));
		RCLCPP_INFO(this->get_logger(), "Current front command: %.2f", buff.speed);
		RCLCPP_INFO(this->get_logger(), "Current steer command: %.2f\n", buff.steering_angle);
	
		//RCLCPP_INFO(this->get_logger(), "Not Finished ! \n");
	
		Twist::SharedPtr t( new Twist() );
		ackermann_to_twist(buff,t,this->wheelbase_);
	
		//RCLCPP_INFO(this->get_logger(), "Neither Finished ! \n");
		//RCLCPP_INFO(this->get_logger(), "Equivalent Twist front command: %.2f", t->linear.x);
		//RCLCPP_INFO(this->get_logger(), "Equivalent Twist steer command: %.2f\n", t->angular.z);
			
		pub_cmd_speed_->publish(*t);
	
		//RCLCPP_INFO(this->get_logger(), "Finished ! \n");
	//}
};

void CustomNavigator::speed_callback(const Twist::SharedPtr msg)
{
	/* Store in speed the returned datas
	*/
	twist_to_ackermann(msg,this->speed,this->wheelbase_);
	
	time(&this->timestamp);
	RCLCPP_INFO(this->get_logger(), "Data received (speed) : %s",
		ctime(&this->timestamp));
	RCLCPP_INFO(this->get_logger(), "Current front speed: %.2f",
		this->getActualFrontSpeed());
	RCLCPP_INFO(this->get_logger(), "Current steer speed: %.2f\n",
		this->getActualSteeringAngle());
};

void CustomNavigator::pos_callback(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
{
	/* Store in pose the returned datas converted
	*/
	const Pose p = msg.pose.pose;
	Pose2d buff;
	PoseToPose2d(p,buff);
	this->setActualPosition(buff);
	
	time(&this->timestamp);
	RCLCPP_INFO(this->get_logger(), "Data received (pose) : %s",ctime(&this->timestamp));
	//RCLCPP_INFO(this->get_logger(), "Tie lapsed when sended : %.2f s, %.2f ns",msg->header.stamp.sec,msg->header.stamp.nsec);
	RCLCPP_INFO(this->get_logger(), "Time lapsed when sended : %d s",msg.header.stamp.sec);
	RCLCPP_INFO(this->get_logger(), "Current position: (%.2f, %.2f)", buff.x, buff.y);
	RCLCPP_INFO(this->get_logger(), "Current orientation: %.2f", buff.theta);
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

// ------------------------- Conversion Fuctions --------------------------------------
double convert_steering_angle_to_trans_rot_vel(double vel, double delta, double wheelbase) 
{
	if (delta == 0) {
		return 0;
	};
			
	auto rad = wheelbase / std::tan(delta);
	return vel / rad;
};

double convert_trans_rot_vel_to_steering_angle(double vel, double omega, double wheelbase)
{
	/* Inspired by Andrew Ealovega,
	 * "twist_to_ackermann"
	 * https://github.com/iscumd/twist_to_ackermann
	*/
			
	if (omega == 0 || vel == 0) {
		return 0;
	}

	// Remove negative so steering doesn't reverse when reversing.
	vel = std::abs(vel);

	auto rad = vel / omega;
	return std::atan(wheelbase / rad);
};

void PoseToPose2d(const Pose & p, Pose2d & p_2d)
{
	/* Inspired by Marco Antonio Arruda,
	 * "conversion_node.cpp"
	 * https://gist.github.com/marcoarruda/f931232fe3490b7fa20dbb38da1195ac
	*/
	p_2d.x = p.position.x;
	p_2d.y = p.position.y;
			
	tf2::Quaternion q(
		p.orientation.x,
		p.orientation.y,
		p.orientation.z,
		p.orientation.w
	);
	tf2::Matrix3x3 m(q);
			
	double roll, pitch, yaw;
	m.getRPY(roll, pitch, yaw);
	p_2d.theta = yaw;
};

void Pose2dToPose(const Pose2d & p_2d, Pose & p)
{
	p.position.x = p_2d.x;
	p.position.y = p_2d.y;
	p.position.z = 0;
	
	tf2::Quaternion q {};
	q.setRPY(0,0,p_2d.theta);
	q.normalize();
	
	/*
	p.orientation.x = q.x;
	p.orientation.y = q.y;
	p.orientation.z = q.z;
	p.orientation.w = q.w;
	*/
	p.orientation = tf2::toMsg(q);
}

void twist_to_ackermann(Twist::SharedPtr data_in, DriveSpeed & out, double wheelbase)
{
	/* Inspired by Andrew Ealovega,
	* "twist_to_ackermann"
	* https://github.com/iscumd/twist_to_ackermann
	*/
	out.speed = data_in->linear.x;
	out.steering_angle = convert_trans_rot_vel_to_steering_angle(
		data_in->linear.x, data_in->angular.z, wheelbase);
};
		
void ackermann_to_twist(DriveSpeed & data_in, Twist::SharedPtr out, double wheelbase)
{
	out->linear.x = data_in.speed;
	out->linear.y = 0;
	out->linear.z = 0;
	out->angular.x = 0;
	out->angular.y = 0;
	out->angular.z = convert_steering_angle_to_trans_rot_vel(
	data_in.speed, data_in.steering_angle, wheelbase);
};
