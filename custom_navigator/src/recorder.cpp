//#include "CustomNavigator.hpp"
#include "recorder.hpp"

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"

#include <string>
#include <ctime>
#include <fstream>
#include <iostream>
#include <chrono>
#include <filesystem>

using std::placeholders::_1;

using Twist = geometry_msgs::msg::Twist;
using Pose = geometry_msgs::msg::Pose;
using Pose2d = geometry_msgs::msg::Pose2D;
using Path = std::filesystem::path;

Recorder::Recorder(std::string name, double wl) : Node(name), wheelbase_(wl)
{
	// ------------ CSV
	time(&timestamp);
	this->datetime  = *localtime(&timestamp);
	char date[12];
	strftime(date,12,"%Y-%m-%d",&this->datetime);
	std::string debut = "record_";
	std::string date_s = date;
	std::string csv = ".csv";
	std::string under = "_";
	Path current = std::filesystem::current_path();
	this->file_path = current / (debut + date_s + csv);
	// Check existing file
	int nb = 1;
	int duplicated = access(this->file_path.c_str(), F_OK);
	RCLCPP_INFO(this->get_logger(), "Ici");
	while(duplicated != -1)
	{
		this->file_path = current / (debut + date_s + under + std::to_string(nb) + csv);
		duplicated = access(this->file_path.c_str(), F_OK);
		RCLCPP_INFO(this->get_logger(), "%d", duplicated);
		nb++;
	}
	RCLCPP_INFO(this->get_logger(), "La");
	
	// ------------ Time record
	auto now = std::chrono::system_clock::now();
	auto t = now.time_since_epoch();
	this->start_t = std::chrono::duration_cast<std::chrono::milliseconds>(t).count();
	
	// ------------ Init vars
	this->setActualFrontSpeed(0.0);
	this->setActualSteeringAngle(0.0);
	this->setFrontSpeedCommand(0.0);
	this->setSteeringAngleCommand(0.0);
	Pose2d p {};
	p.x = 0.0;
	p.y = 0.0;
	p.theta = 0.0;	
	this->setActualPosition(p);
	
	// ------------ ROS
	// Subscribed : speed (/rover_velocity)
	sub_speed_ = this->create_subscription<Twist>
		("rover_velocity", 10,
		std::bind(&Recorder::speed_callback, this, _1));
		
	// Subscribed : position (/pose)
	sub_pos_ = this->create_subscription
		<geometry_msgs::msg::PoseWithCovarianceStamped>
		("pose", 10,
		std::bind(&Recorder::pos_callback, this, _1));
	
	// Subscribed : cmd_speed (/cmd_vel_collision_monitor)
	sub_cmd_speed_ = this->create_subscription<Twist>
		("cmd_vel_collision_monitor", 10,
		std::bind(&Recorder::cmd_speed_callback, this, _1));
}

void Recorder::addLine()
{
	std::fstream fout;
	fout.open(this->file_path, std::ios::out | std::ios::app);
	
	auto now = std::chrono::system_clock::now();
	auto t = now.time_since_epoch();
	double d = std::chrono::duration_cast<std::chrono::milliseconds>(t).count();
	d -= this->start_t;
	Pose2d p = this->getActualPosition();
	
	fout << d << ","
		<< this->getActualFrontSpeed() << ","
		<< this->getActualSteeringAngle() << ","
		<< this->getFrontSpeedCommand() << ","
		<< this->getSteeringAngleCommand() << ","
		<< p.x << ","
		<< p.y << ","
		<< p.theta << ","
		<< "\n";
	fout.close();
}

void Recorder::speed_callback(const Twist::SharedPtr msg)
{
	/* Store in speed the returned datas
	 * Call the virtual function corresponding to the speed treatment
	*/
	twist_to_ackermann(msg,this->speed,this->wheelbase_);
	
	time(&this->timestamp);
	RCLCPP_INFO(this->get_logger(), "Data received (speed) : %s",
		ctime(&this->timestamp));
	RCLCPP_INFO(this->get_logger(), "Current front speed: %.2f",
		this->getActualFrontSpeed());
	RCLCPP_INFO(this->get_logger(), "Current steer speed: %.2f\n",
		this->getActualSteeringAngle());
	this->addLine();
};

void Recorder::pos_callback(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
{
	/* Store in pose the returned datas converted
	 * Call the virtual function corresponding to the position treatment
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
	
	this->addLine();
};

void Recorder::cmd_speed_callback(const Twist::SharedPtr msg)
{
	/* Store in speed the returned datas
	 * Call the virtual function corresponding to the speed treatment
	*/
	twist_to_ackermann(msg,this->cmd_speed,this->wheelbase_);
	
	time(&this->timestamp);
	RCLCPP_INFO(this->get_logger(), "Data received (cmd_speed) : %s",
		ctime(&this->timestamp));
	RCLCPP_INFO(this->get_logger(), "Current front speed cmd : %.2f",
		this->getActualFrontSpeed());
	RCLCPP_INFO(this->get_logger(), "Current steer speed cmd : %.2f\n",
		this->getActualSteeringAngle());
	this->addLine();
};

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
	auto record = std::make_shared<Recorder>();
	rclcpp::spin(record);
	rclcpp::shutdown();
	return 0;
};

