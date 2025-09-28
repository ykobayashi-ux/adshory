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

using std::placeholders::_1;

// Aliases for lisibility
using Twist = geometry_msgs::msg::Twist;
using Pose = geometry_msgs::msg::Pose;
using Pose2d = geometry_msgs::msg::Pose2D;
using PoseWithCovarianceStamped = geometry_msgs::msg::PoseWithCovarianceStamped;

// ------------------------- Constants declaration --------------------------------------
double Te = 0.1; 		// Sampling time

const struct			// Speed dynamic model
{
	double A = 0.9;
	double B = 0.1;
} SpeedModel;

// ------------------------- Struct declaration -----------------------------------------


// ------------------------- Fuctions --------------------------------------
uint64_t get_date_ms();

// ------------------------- Simulator class -----------------------------------

using namespace std::chrono_literals;

class Simulator : public rclcpp::Node
{
	public:
		// ------------------------- Constructors -----------
		Simulator(std::string name = "simulator",
			double wl = 0.65);
		
		// ------------------------- Getters ----------------
		float getActualFrontSpeed() {return this->speed.speed;}
		float getActualSteeringAngle() {return this->speed.steering_angle;}
		
		Pose2d getActualPosition() {return this->pos;}
		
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
		// Write
		DriveSpeed speed;
		Pose2d pos;
		
		// Read
		DriveSpeed cmd_speed;
		
		double wheelbase_;
		uint32_t seq;
		
		// Timer
		rclcpp::TimerBase::SharedPtr timer_;
		
		// Pub / Sub
		rclcpp::Subscription<Twist>::SharedPtr sub_cmd_speed_;
		rclcpp::Publisher<Twist>::SharedPtr pub_speed_;
		rclcpp::Publisher<PoseWithCovarianceStamped>::SharedPtr pub_pos_;
	
		// ------------------------- Callback functions --------------------------
		void loop_fct();
		void simulateModel();
		
		void cmd_speed_callback(const Twist::SharedPtr msg);
		
		void send_speed();
		
		void send_pos();
};
