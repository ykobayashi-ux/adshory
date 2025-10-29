#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "std_msgs/msg/string.hpp"

#include "Localizer.hpp"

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

// ------------------------- Constants declaration --------------------------------------
const int NB_ORDERS = 3;
const std::string ORDERS[NB_ORDERS] {"stop","pause","run"};

enum struct STATE {Stopped = -1, Paused = 0, Running = 1};

// ------------------------- Custom Navigator class -----------------------------------

using namespace std::chrono_literals;

class CustomNavigator : public rclcpp::Node
{
	public:
		// ------------------------- Constructors -----------
		CustomNavigator(std::string name = "custom_navigator");
		
		// ------------------------- State Control ----------
		void startProgram();
		void endProgram();
		
		// ------------------------- Getters ----------------
		float getActualFrontSpeed() {return this->speed.speed;}
		float getActualSteeringAngle() {return this->speed.steering_angle;}
		
		float getFrontSpeedCommand() {return this->cmd_speed.speed;}
		float getSteeringAngleCommand() {return this->cmd_speed.steering_angle;}
		
		float getFrontSpeedCommandPre() {return this->cmd_speed_pre.speed;}
		float getSteeringAngleCommandPre() {return this->cmd_speed_pre.steering_angle;}
		
		float getFrontSpeedReference() {return this->ref_speed.speed;}
		float getSteeringAngleReference() {return this->ref_speed.steering_angle;}
		
		STATE getState() {return this->nav_state;}
		
		int getRunDuration() {
			if(this->getState() != STATE::Running) {return 0;}
			time(&timestamp);
			return difftime(timestamp,start_date);
		}
		
		Pose2d getPosition() { return this->convertPos(this->loc.getPosition()); };
		
		// ------------------------- Setters ----------------
		void setActualFrontSpeed(float new_speed) {this->speed.speed = new_speed;}
		void setActualSteeringAngle(float new_sa) {this->speed.steering_angle = new_sa;}
		
		void setFrontSpeedCommand(float new_speed) {this->cmd_speed.speed = new_speed;};
		void setSteeringAngleCommand(float new_sa) {this->cmd_speed.steering_angle = new_sa;};
		
		void setFrontSpeedReference(float new_speed) {this->ref_speed.speed = new_speed;};
		void setSteeringAngleReference(float new_sa) {this->ref_speed.steering_angle = new_sa;};
		
		void setState(STATE s) {this->nav_state = s;}
		
		/*
		// ------------------------- Adaptable callback functions ----------------
		// ----- Setters
		void setSpeedFct(void (*f_speed)(CustomNavigator* const)) {this->calc_cmd_speed = f_speed;};
		void setPosFct(void (*f_ref)(CustomNavigator* const)) {this->calc_ref_speed = f_ref;};
		void setOrderFct(void (*f_order)(CustomNavigator* const, std::string)) {this->change_state = f_order;};
		
		// ----- Defined verification
		bool isDefined_SpeedFct() {return this->calc_cmd_speed != nullptr;}
		bool isDefined_PosFct() {return this->calc_ref_speed != nullptr;}
		bool isDefined_OrderFct() {return this->change_state != nullptr;}
		*/

	protected:
		// Read
		Localizer loc;
		DriveSpeed speed;
		//Pose2d pos;
		
		// Write
		DriveSpeed cmd_speed;
		DriveSpeed cmd_speed_pre; //Memory to avoid sending the same valu multiple time
		
		// Intern
		DriveSpeed ref_speed;
		
		STATE nav_state = STATE::Stopped;
		
		// Timer
		rclcpp::TimerBase::SharedPtr timer_;
		
		// Pub / Sub
		rclcpp::Publisher<Twist>::SharedPtr pub_cmd_speed_;
		rclcpp::Subscription<Twist>::SharedPtr sub_speed_;
		rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_order_;
		
		time_t timestamp = time(nullptr);
		time_t start_date = time(nullptr);
		
		// ------------------------- Adaptable callback functions ----------------
		// For implementation, you have to modify the content of those functions only
		virtual void calc_cmd_speed()=0;
		virtual void calc_ref_speed()=0;
		virtual void change_state(std::string ord)=0;
	
		// ------------------------- Callback functions --------------------------
		virtual void loop_fct();
		void send_cmd_speed();
		
		void speed_callback(const Twist::SharedPtr msg);
		
		void order_callback(const std_msgs::msg::String::SharedPtr msg);
		
		// ------------------------- Adaptable functions ----------------
		// It is possible to modify this function if changing of coordonate system is required
		virtual Pose2d convertPos(Pose2d p);
};
