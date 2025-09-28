#include "CustomNavigator.hpp"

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

using Pose2d = geometry_msgs::msg::Pose2D;

// --------------- Types --------------------
enum struct F_STATE {Error = -1, RunUp, Ready, Waiting, 
	Acceleration, Following, Decceleration, GoBack,
	QuarterTurn0,Ajust0,
	Front1,QuarterTurn1,Ajust1,
	Front2,QuarterTurn2,Ajust2,
	Front3,QuarterTurn3,Ajust3
};

// State to String
std::string state_str(F_STATE state);

std::string state_str(F_STATE state);

struct POS_ERROR {
	double err_longi;
	double err_lateral;
	double err_dir;
};

// --------------- Constants ----------------
// function that set the values of the constants (in scenario.cpp)
void setPointsValues();

namespace cst
{
	// Math
	inline double pi = std::acos(-1);

	// Robot
	inline double rob_empat = 0.65;
}

// Define as external to avoid multiple definitions error because this header is called on multiple files
namespace Scenario
{
	extern uint64_t max_accel_duration; 	// Optimal acceleration duration (ms)
	
	extern double start_preci;				// Precision required at the starting point (m)

	extern double long_traj;
	extern double larg_traj;
	extern double dist_accel;				// Distance for the Acceleration / Deceleration (m)

	extern double manoeuvre_steer_angle;					// Steering angle reference for quarter-turn (can be different in reality due to lack of precision) (degree)
	extern double r_manoeuvre; 			// Manoeuvre steering radius (m)
	extern double matching_speed;			// Speed during the following phase (m/s)
	extern double manoeuvre_speed;							// Speed during the manoeuvre phase (m/s)
	
	extern Pose2d pt_start;				// Starting point (origin)
	extern Pose2d pt_runUp;				// Target point to have run up distance
	extern Pose2d pt_rdv;					// Rendez-vous point
	extern Pose2d pt_endMatch;				// End of the following part
	extern Pose2d pt_endDecel;				// End of the deceleration
	
	// Ending point for each Quarter Turns
	extern Pose2d pt_QT_0;
	extern Pose2d pt_QT_1;
	extern Pose2d pt_QT_2;
	extern Pose2d pt_QT_3;
	
	// Ending point for each Straigth Lines
	extern Pose2d pt_SL_1;
	extern Pose2d pt_SL_2;
	extern Pose2d pt_SL_3;
}

// --------------- Functions ----------------
uint64_t get_date_ms();

// --------------- Main class ---------------
class Follower : public CustomNavigator
{
	public:
		Follower(std::string name = "follower");
		
	protected:
		uint64_t rdv_date;
		uint64_t accel_start_date;
		
		// State monitoring vars
		bool new_RDV;
		
		// ROS2 subscriber
		rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr sub_rdv_;
		// Get the date of the rendez-vous with the virtual vehicule
		
		/* Methods */
		// State monitoring ------------------------------------------ Defined in : follower.cpp
		F_STATE follower_state;
		
		void goInError() {this->follower_state = F_STATE::Error;}
		
		// Switch between different conditions depending on the state
		void startPart();
		bool isFinished();
	
		void gestTraj(); // In the loop, manage the state machine
		
		void rdv_callback(const std_msgs::msg::UInt64::SharedPtr msg);
	
		// Overrides from Custom Navigator --------------------------- Defined in : follower.cpp
		// Get the error and implement the corrector
		void calc_cmd_speed() override;
		void calc_ref_speed() override;
		
		void change_state(std::string ord) override;
		
		void loop_fct() override;
		
		// Process functions ------------------------------------------ Defined in : follower.cpp
		// Return the error corresponding to the actual state
		POS_ERROR getPosError();
		double getSpeedError();
		
		// Following functions ------------------------------------- Defined in : fol_following.cpp
		/* Implement the error computing 
		 * (and consequently the trajectory planning)
		 * for an acceleration or deceleration phase
		 */
		void start_Follow();
		POS_ERROR getPosError_Follow();
		double getSpeedError_Follow();
		bool isFinished_Follow();
		
		// Speed Change functions ------------------------------------- Defined in : fol_speedChange.cpp
		/* Implement the error computing 
		 * (and consequently the trajectory planning)
		 * for an acceleration or deceleration phase
		 */
		void start_SpeedChange(Pose2d target_point, double target_speed, uint64_t duration);
		POS_ERROR getPosError_SpeedChange();
		double getSpeedError_SpeedChange();
		bool isFinished_SpeedChange();
		
		// Backward functions ----------------------------------------- Defined in : fol_backward.cpp
		/* Implement the error computing 
		 * (and consequently the trajectory planning)
		 * for an acceleration or deceleration phase
		 */
		void start_Backward(Pose2d target_point, char axis);
		// The axis correspond to the coordonate of the target point
		// that is targeted
		POS_ERROR getPosError_Backward();
		double getSpeedError_Backward();
		bool isFinished_Backward();
			
		// Quarter-Turn functions ------------------------------------- Defined in : fol_quarterTurn.cpp
		/* Implement the error computing 
		 * (and consequently the trajectory planning)
		 * for a quarter-turn during a manoeuvre
		 */
		void start_QuarterTurn(Pose2d target_point);
		POS_ERROR getPosError_QuarterTurn();
		double getSpeedError_QuarterTurn();
		bool isFinished_QuarterTurn();
		
		// Straight Line functions ------------------------------------- Defined in : fol_front.cpp
		/* Implement the error computing 
		 * (and consequently the trajectory planning)
		 * for a straight line during a manoeuvre
		 */
		void start_Front(Pose2d target_point, char axis);
		// The axis correspond to the coordonate that is nearly parallel to the straight line
		// The line is considered finished after the robot reached or passed
		// the coordonate of the target point for this axis
		POS_ERROR getPosError_Front();
		double getSpeedError_Front();
		bool isFinished_Front();
		
		// Adjustment functions --------------------------------------- Defined in : fol_ajust.cpp
		/* Implement the error computing 
		 * (and consequently the trajectory planning)
		 * for an adjustment during a manoeuvre
		 */
		void start_Adjustment(Pose2d target_point, char axis);
		// The axis correspond to the coordonate that needs to be ajusted,
		// Which means that the robot will tend to move more on the other axis
		POS_ERROR getPosError_Adjustment();
		double getSpeedError_Adjustment();
		bool isFinished_Adjustment();
		
};

uint64_t get_date_ms();

double distance(Pose2d p1, Pose2d p2);
