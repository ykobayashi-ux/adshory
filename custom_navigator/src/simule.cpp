//#include "CustomNavigator.hpp"
#include "simule.hpp"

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

using std::placeholders::_1;

// Aliases for lisibility
using Twist = geometry_msgs::msg::Twist;
using Pose = geometry_msgs::msg::Pose;
using Pose2d = geometry_msgs::msg::Pose2D;
using PoseWithCovarianceStamped = geometry_msgs::msg::PoseWithCovarianceStamped;

using namespace std::chrono_literals;

Simulator::Simulator(
	std::string name,
	double wl
	) : Node(name),wheelbase_(wl)
{	
	// ------------ Starting Values
	this->seq = 0;
	this->setFrontSpeedCommand(0.0);
	this->setSteeringAngleCommand(0.0);
	this->setActualFrontSpeed(0.0);
	this->setActualSteeringAngle(0.0);
	
	Pose2d p; p.x = 0.0; p.y = 0.0; p.theta = 0.0;
	this->setActualPosition(p);
	
	// ------------ ROS
	// Subscribed : cmd_speed (/cmd_vel_collision_monitor)
	sub_cmd_speed_ = this->create_subscription<Twist>
		("cmd_vel_collision_monitor", 10,
		std::bind(&Simulator::cmd_speed_callback, this, _1));
	
	// Published : speed (/rover_velocity)
	pub_speed_ = this->create_publisher<Twist>
		("rover_velocity", 10);
		
	// Published : position (/pose)
	pub_pos_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>
		("pose", 10);
	
	// Run loop function
	this->timer_ = this->create_wall_timer(
			100ms, std::bind(&Simulator::loop_fct, this));
};

// ------------------------- Callback functions ----------------
void Simulator::loop_fct()
{
	this->simulateModel();
	this->send_speed();
	this->send_pos();
}

void Simulator::simulateModel()
{
	double u_front = this->getFrontSpeedCommand();
	double v_pre = this->getActualFrontSpeed();
	
	// Speed dynamic
	double v = SpeedModel.A*v_pre + SpeedModel.B*u_front;
	double delta = this->getSteeringAngleCommand(); // No dynamic for now
	
	// Position dynamic
	Pose2d p = this->getActualPosition();
	p.x = p.x + Te*std::cos(p.theta)*std::cos(delta)*v;
	p.y = p.y + Te*std::sin(p.theta)*std::cos(delta)*v;
	p.theta = p.theta + Te*std::sin(delta)/this->wheelbase_*v;
	
	// Store data
	this->setActualFrontSpeed(v);
	this->setActualSteeringAngle(delta);
	this->setActualPosition(p);
	
	//RCLCPP_INFO(this->get_logger(), "New speed : %.2f",this->getActualFrontSpeed());
}

void Simulator::send_speed()
{
	/* Convert the speed into Twist
	 * Publish it on ROS (topic : /rover_velocity)
	*/
	DriveSpeed buff;
	
	buff.speed = this->getActualFrontSpeed();
	buff.steering_angle = this->getActualSteeringAngle();
	
	Twist::SharedPtr t( new Twist() );
	ackermann_to_twist(buff,t,this->wheelbase_);
			
	pub_speed_->publish(*t);
};

void Simulator::send_pos()
{
	/* Convert the position into PoseWithCovarianceStamped 
	 * (Covariance is null, as it's not used by navigator)
	 * Publish it on ROS (topic : /pose)
	*/
	Pose2d buff;
	
	buff = this->getActualPosition();
	
	PoseWithCovarianceStamped::SharedPtr msg( new PoseWithCovarianceStamped() );
	
	Pose2dToPose(buff,msg->pose.pose);
	for(int i1 = 0; i1 < 36; i1++)
	{
		msg->pose.covariance[i1] = 0;
	}
	//msg->header.seq = this->seq;
	this->seq++;
	msg->header.stamp.sec = get_date_ms() / 1000;
	//msg->header.stamp.nsec = (get_date_ms() % 1000) * 1000;
	// The precision is on milliseconds, but the format is in nanoseconds
	msg->header.frame_id = "base";
			
	pub_pos_->publish(*msg);
};

void Simulator::cmd_speed_callback(const Twist::SharedPtr msg)
{
	/* Store in cmd_speed the returned datas
	*/
	twist_to_ackermann(msg,this->cmd_speed,this->wheelbase_);
};

uint64_t get_date_ms()
{
	using namespace std::chrono;
	return duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();
}

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
	auto navigator = std::make_shared<Simulator>();
	rclcpp::spin(navigator);
	rclcpp::shutdown();
	return 0;
};
