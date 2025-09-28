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
//using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Pose = geometry_msgs::msg::Pose;
using Pose2d = geometry_msgs::msg::Pose2D;

// ------------------------- Constants declaration --------------------------------------
const int NB_ORDERS = 3;
const std::string ORDERS[NB_ORDERS] {"stop","pause","run"};

// ------------------------- Struct declaration -----------------------------------------

struct DriveSpeed
{
	float speed;
	float steering_angle;
};

enum struct STATE {Stopped = -1, Paused = 0, Running = 1};

// ------------------------- Conversion Fuctions --------------------------------------
double convert_trans_rot_vel_to_steering_angle(double vel, double omega, double wheelbase);

double convert_steering_angle_to_trans_rot_vel(double vel, double delta, double wheelbase);

void twist_to_ackermann(Twist::SharedPtr data_in, DriveSpeed & out, double wheelbase);

void ackermann_to_twist(DriveSpeed & data_in, Twist::SharedPtr out, double wheelbase);

void PoseToPose2d(const Pose & p, Pose2d & p_2d);

void Pose2dToPose(const Pose2d & p_2d, Pose & p);

// ------------------------- Custom Navigator class -----------------------------------

using namespace std::chrono_literals;

class CustomNavigator : public rclcpp::Node
{
	public:
		// ------------------------- Constructors -----------
		CustomNavigator(std::string name = "custom_navigator",
			double wl = 0.65);
		
		// ------------------------- State Control ----------
		void startProgram();
		void endProgram();
		
		// ------------------------- Getters ----------------
		float getActualFrontSpeed() {return this->speed.speed;}
		float getActualSteeringAngle() {return this->speed.steering_angle;}
		
		Pose2d getActualPosition() {return this->pos;}
		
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
		
		bool isCommandChanged() {
			return (this->cmd_speed_pre.speed != this->cmd_speed.speed )
				or (this->cmd_speed_pre.steering_angle != this->cmd_speed.steering_angle);
		}
		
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
		
		void setPreCmd() {
			this->cmd_speed_pre.speed = this->cmd_speed.speed;
			this->cmd_speed_pre.steering_angle = this->cmd_speed.steering_angle;
		};
		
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
		DriveSpeed speed;
		Pose2d pos;
		
		// Write
		DriveSpeed cmd_speed;
		DriveSpeed cmd_speed_pre; //Memory to avoid sending the same valu multiple time
		
		// Intern
		DriveSpeed ref_speed;
		
		double wheelbase_;
		
		STATE nav_state = STATE::Stopped;
		
		// Timer
		rclcpp::TimerBase::SharedPtr timer_;
		
		// Pub / Sub
		rclcpp::Publisher<Twist>::SharedPtr pub_cmd_speed_;
		rclcpp::Subscription<Twist>::SharedPtr sub_speed_;
		rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pos_;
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
		
		void pos_callback(const geometry_msgs::msg::PoseWithCovarianceStamped & msg);
		
		void order_callback(const std_msgs::msg::String::SharedPtr msg);
};
