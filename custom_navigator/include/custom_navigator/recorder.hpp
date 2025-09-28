#include "CustomNavigator.hpp"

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

class Recorder : public rclcpp::Node
{
	public:
		Recorder(std::string name="recorder",
			double wl = 0.65);
		// ------------------------- Getters ----------------
		float getActualFrontSpeed() {return this->speed.speed;}
		float getActualSteeringAngle() {return this->speed.steering_angle;}
		
		Pose2d getActualPosition() { return this->pos;}
		
		float getFrontSpeedCommand() {return this->cmd_speed.speed;}
		float getSteeringAngleCommand() {return this->cmd_speed.steering_angle;}
		
		// ------------------------- Setters ----------------
		void setActualFrontSpeed(float new_speed) {this->speed.speed = new_speed;}
		void setActualSteeringAngle(float new_sa) {this->speed.steering_angle = new_sa;}
		
		void setActualPosition(Pose2d new_pos) 
		{
			this->pos.x = new_pos.x;
			this->pos.y = new_pos.y;
			this->pos.theta = new_pos.theta;
		};
		
		void setFrontSpeedCommand(float new_speed) {this->cmd_speed.speed = new_speed;};
		void setSteeringAngleCommand(float new_sa) {this->cmd_speed.steering_angle = new_sa;};
		
	protected:
		// ----------- Storing Vars -------------------------
		DriveSpeed cmd_speed;
		Pose2d pos;
		DriveSpeed speed;
		double wheelbase_;
				
		double start_t;
		
		// ----------- CSV Vars -------------------------
		Path file_path;
		time_t timestamp = time(nullptr);
		struct tm datetime;
	
		// ----------- CSV Functions ------------------------
		void addLine();
		
		// ----------- Callback Functions -------------------
		void speed_callback(const Twist::SharedPtr msg);
		void pos_callback(const geometry_msgs::msg::PoseWithCovarianceStamped & msg);
		void cmd_speed_callback(const Twist::SharedPtr msg);
		
		// ----------- Subscribers --------------------------
		rclcpp::Subscription<Twist>::SharedPtr sub_speed_;
		rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pos_;
		rclcpp::Subscription<Twist>::SharedPtr sub_cmd_speed_;
};
