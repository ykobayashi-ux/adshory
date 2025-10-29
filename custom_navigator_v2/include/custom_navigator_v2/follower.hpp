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
#include <fstream>
#include <filesystem>

using Pose2d = geometry_msgs::msg::Pose2D;
using Path = std::filesystem::path;

// --------------- Types -------------------

struct TRAJECTORY {
	double x;
	double y;
	double theta;
	double v;
	double w;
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
	extern double ajust_steer_angle;						// Steering angle reference for ajustment (degree)
	extern double r_manoeuvre; 			// Manoeuvre steering radius (m)
	extern double matching_speed;			// Speed during the following phase (m/s)
	extern double manoeuvre_speed;							// Speed during the manoeuvre phase (m/s)
	
	extern Pose2d pt_start;				// Starting point (origin)
	extern Pose2d pt_runUp;				// Target point to have run up distance
	extern Pose2d pt_rdv;					// Rendez-vous point
	extern Pose2d pt_endMatch;				// End of the following part
	extern Pose2d pt_endDecel;				// End of the deceleration
	
	// Not used for follower_line
	// Needed for going back to starting point (not working yet)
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
template <typename F_STATE> class Follower : public CustomNavigator
{
	public:
		Follower(std::string name = "follower");
		
		// Public for writing csv access
		uint64_t rdv_date;
		Path file_path;
		TRAJECTORY traj;
		
	protected:
		// State monitoring vars
		bool new_RDV;
		
		// Trajectory
		uint64_t accel_duration;
		uint64_t traj_end_duration;
		uint64_t following_duration;
		
		double accel_value;
		
		Pose2d pt_endAccel;
		Pose2d pt_endFollow;
		Pose2d pt_end;
		// The starting point is always [0,0,0].
		// If it's not by default, use convertPos() to change the coordonate system
		
		// Control
		/* Backstepping controller
		 * See (44)-(45) in https://doi.org/10.1016/S0005-1098(97)00055-1
		 */
		double Cx = 1;
		double Ctheta = 2;
		
		/* Fault hiding
		 *		No dynamic defect estimation exist for the moment
		 * 		To implement one, replace those constants by variables modified in the loop_fct
		 */
		const double speedStaticError = 0.9;
		const double steeringBias = 0; // No bias considered currently
		
		// ROS2 subscriber
		rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr sub_rdv_;
		// Get the date of the rendez-vous with the virtual vehicule
		
		/* Methods */
		// State monitoring ------------------------------------------ Defined in : follower.cpp
		F_STATE follower_state;
		
		void goInError() {this->follower_state = F_STATE::Error;}
	
		void gestTraj(); // In the loop, manage the state machine
		
		void rdv_callback(const std_msgs::msg::UInt64::SharedPtr msg);
	
		// Overrides from Custom Navigator --------------------------- Defined in : follower.cpp
		// Get the error and implement the corrector
		void calc_cmd_speed() override;
		void calc_ref_speed() override;
		
		void change_state(std::string ord) override;
		
		Pose2d convertPos(Pose2d p) override;
		
		void loop_fct() override;
		
		// Control functions
		void init_trajectory();
		TRAJECTORY getTrajectory(uint64_t date);
		Pose2d calcTrajError(TRAJECTORY t, Pose2d p);
};

uint64_t get_date_ms();

double distance(Pose2d p1, Pose2d p2);

double sinc(double x);
