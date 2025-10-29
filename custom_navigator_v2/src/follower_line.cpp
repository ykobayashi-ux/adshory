//#include "CustomNavigator.hpp"
#include "follower.hpp"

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

enum struct F_LINE_STATE
{
	RunUp, Ready, Waiting, Running, Finished, Error = -1
};

typedef Follower<F_LINE_STATE> FollowerLine;

template<class F_STATE>
void addLine(Follower<F_STATE>* nav);

template<class F_STATE>
Follower<F_STATE>::Follower(std::string name) : CustomNavigator(name)
{
	// Initialise the scenario's structure
	setPointsValues();
	RCLCPP_INFO(this->get_logger(), "Lecture ok : %0.2f",Scenario::manoeuvre_steer_angle);

	new_RDV = false;
	this->init_trajectory();
	
	// Subscribed : order (/rdv_date)
	sub_rdv_ = this->create_subscription
		<std_msgs::msg::UInt64>
		("rdv_date", 10,
		std::bind(&FollowerLine::rdv_callback, this, _1));
	// ------------ CSV
	time_t timestamp = time(nullptr);
	auto datetime  = *localtime(&timestamp);
	char date[12];
	strftime(date,12,"%Y-%m-%d",&datetime);
	std::string debut = "follow_";
	std::string date_s = date;
	std::string csv = ".csv";
	std::string under = "_";
	Path current = std::filesystem::current_path();
	this->file_path = current / (debut + date_s + csv);
	// Check existing file
	int nb = 1;
	int duplicated = access(this->file_path.c_str(), F_OK);
	while(duplicated != -1)
	{
		this->file_path = current / (debut + date_s + under + std::to_string(nb) + csv);
		duplicated = access(this->file_path.c_str(), F_OK);
		nb++;
	}
}

template<class F_STATE>
void Follower<F_STATE>::rdv_callback(const std_msgs::msg::UInt64::SharedPtr msg)
{
	if(this->follower_state == F_STATE::Ready and !this->new_RDV) // Check if the robot is available
	{
		uint64_t d = get_date_ms();
		// For the moment, the acceleration duration will always be the same (max_accel_duration)
		// It is not possible to acelerate faster to reach an early rendez-vous
		if(d + this->accel_duration > msg->data) // <=> rendez-vous not reachable
		{
			RCLCPP_INFO(this->get_logger(), "Impossible rendez-vous : date passed");
			return;
		}
		this->rdv_date = msg->data;
		this->new_RDV = true;
	}
}

template<class F_STATE>
void Follower<F_STATE>::loop_fct()
{
	this->loc.loopLocalize(this);
	this->gestTraj();
	this->calc_ref_speed();
	this->calc_cmd_speed();
	this->send_cmd_speed();
	addLine(this);
}

template<class F_STATE>
void Follower<F_STATE>::gestTraj()
{
	F_STATE state_pre = this->follower_state;
	
	switch(state_pre)
	{
		case F_STATE::RunUp:
		{
			auto pos = this->getPosition();
			if(std::abs(pos.x) < Scenario::start_preci
				&& std::abs(pos.y) < Scenario::start_preci)
			{
				this->follower_state = F_STATE::Ready;
			}
			break;
		}
		
		case F_STATE::Ready:
		{
			if(this->new_RDV)
			{
				uint64_t d = get_date_ms();
				if(d >= this->rdv_date - this->accel_duration)
				{
					// Starting date passed
					this->follower_state = F_STATE::Running;
				} else {
					// Waiting for starting date
					this->follower_state = F_STATE::Waiting;
				}
			}
			break;
		}
			
		case F_STATE::Waiting:
		{
			uint64_t d = get_date_ms();
			if(d >= this->rdv_date - this->accel_duration)
			{
				this->follower_state = F_STATE::Running;
			}
			break;
		}
		
		case F_STATE::Running: 
		{
			uint64_t d = get_date_ms();
			if(d >= this->rdv_date + this->traj_end_duration)
			{
				this->follower_state = F_STATE::Finished;
			}
			break;
		}
		
		case F_STATE::Finished:
		{
			this->endProgram();
			break;
		}
		
		case F_STATE::Error :
		{
			this->endProgram();
			break;
		}
		
		default: 
		{
			RCLCPP_INFO(this->get_logger(), "ERROR: Unhandled state reached");
			this->goInError();
			break;
		}
	}
	
	// State changes
	if(state_pre != this->follower_state)
	{
		std::string msg = state_str(this->follower_state);
		RCLCPP_INFO(this->get_logger(), "New state: %s", msg.c_str() );
	}
}

template<class F_STATE>
void Follower<F_STATE>::calc_cmd_speed()
{
	/* Handle the actuator defects
	 * 		Speed static error: Hide it by dividing the reference by the estimated defect
	 * 		Steering bias : Hide it by removing to the reference the estimated defect
	*/
	//RCLCPP_INFO(this->get_logger(), "call speed callback : %0.2f",this->getActualFrontSpeed());
	this->setFrontSpeedCommand(this->getFrontSpeedReference()/this->speedStaticError);
	this->setSteeringAngleCommand(this->getSteeringAngleReference()-this->steeringBias);
}

template<class F_STATE>
void Follower<F_STATE>::calc_ref_speed()
{
	/* Backstepping controller
	 * See (44)-(45) in https://doi.org/10.1016/S0005-1098(97)00055-1
	*/
	this->traj = getTrajectory(get_date_ms());
	Pose2d err = this->calcTrajError( this->traj,this->getPosition() );
	
	double v = this->Cx*err.x + this->traj.v*std::cos(err.theta);
	double w = err.y*sinc(err.theta)*this->traj.v + Ctheta*err.theta + this->traj.w;
	
	this->setFrontSpeedReference(v);
	this->setSteeringAngleReference(
		convert_trans_rot_vel_to_steering_angle(v, w, wheelbase)
	);
}

template<class F_STATE>
void Follower<F_STATE>::change_state(std::string ord)
{
	if(ord == "run")
	{
		this->startProgram();
		RCLCPP_INFO(this->get_logger(), "Programm started\n");
		
	} else if(ord == "stop" or ord == "pause") {
		this->endProgram();
		RCLCPP_INFO(this->get_logger(), "Programm stopped\n");
	}
}

template<class F_STATE>
Pose2d Follower<F_STATE>::convertPos(Pose2d p)
{
	//RCLCPP_INFO(this->get_logger(), "Xp : %0.2f ; Xf : %0.2f",p.x,Scenario::pt_start.x);
	// Translation
	double xv = p.x - Scenario::pt_start.x;
	double yv = p.y - Scenario::pt_start.y;
	double theta = Scenario::pt_start.theta;
	
	// Rotation matrix application
	Pose2d out;
	out.x = std::cos(theta)*xv + std::sin(theta)*yv;
	out.y = -std::sin(theta)*xv + std::cos(theta)*yv;
	out.theta = p.theta - theta;
	
	return out;
}

template<class F_STATE>
void Follower<F_STATE>::init_trajectory()
{
	// Set trajectory key timing
	// *1000 : s -> ms
	this->accel_duration = (uint64_t) (2*Scenario::dist_accel*1000
		/Scenario::matching_speed);
	this->following_duration = (uint64_t) (Scenario::long_traj/Scenario::matching_speed*1000);
	this->traj_end_duration = (uint64_t) ( (this->accel_duration + 
		this->following_duration + 2.0)*1000);
	// the constant at the end is a security, if the robot is late
	/*
	RCLCPP_INFO(this->get_logger(), "\ta_d \tf_d \tte_d");
	RCLCPP_INFO(this->get_logger(), "\t%ld \t%ld \t%ld",
		this->accel_duration,this->following_duration,this->traj_end_duration);
	*/
	
	this->accel_value = Scenario::matching_speed/
		(this->accel_duration/1000.0);
	RCLCPP_INFO(this->get_logger(), "Accel_value : %f",this->accel_value);
	
	// Set starting points for each trajectory parts
	this->pt_endAccel.x = Scenario::dist_accel;
	this->pt_endAccel.y = 0; this->pt_endAccel.theta = 0;
	/*
	RCLCPP_INFO(this->get_logger(), "pt_endAccel");
	RCLCPP_INFO(this->get_logger(), "\t\tx \ty \tz");
	RCLCPP_INFO(this->get_logger(), "\t\t%f \t%f \t%f",
		this->pt_endAccel.x,this->pt_endAccel.y,this->pt_endAccel.theta);
	*/
	
	this->pt_endFollow.x = Scenario::dist_accel + Scenario::long_traj;
	this->pt_endFollow.y = 0; this->pt_endFollow.theta = 0;
	/*
	RCLCPP_INFO(this->get_logger(), "pt_endFollow");
	RCLCPP_INFO(this->get_logger(), "\t\tx \ty \tz");
	RCLCPP_INFO(this->get_logger(), "\t\t%f \t%f \t%f",
		this->pt_endFollow.x,this->pt_endFollow.y,this->pt_endFollow.theta);
	*/
	
	this->pt_end.x = 2*Scenario::dist_accel + Scenario::long_traj;
	this->pt_end.y = 0; this->pt_end.theta = 0;
	/*
	RCLCPP_INFO(this->get_logger(), "pt_end");
	RCLCPP_INFO(this->get_logger(), "\t\tx \ty \tz");
	RCLCPP_INFO(this->get_logger(), "\t\t%f \t%f \t%f",
		this->pt_end.x,this->pt_end.y,this->pt_end.theta);
	*/
	
	if(this->accel_duration >= Scenario::max_accel_duration)
	{
		RCLCPP_INFO(this->get_logger(), "Error : incoherent scenario values");
		this->endProgram();
	}
}

template<class F_STATE>
TRAJECTORY Follower<F_STATE>::getTrajectory(uint64_t date)
{
	/* Generate the reference point depending on the date for a linear trajectory
	 */
	if(!this->new_RDV) {
		// No movement ordered
		return TRAJECTORY();
	}
	if(date < this->rdv_date - this->accel_duration)
		
	{
		// Movement not started
		return TRAJECTORY();
	}
	
	TRAJECTORY out = TRAJECTORY();
	if(date < this->rdv_date)
	// for time: /1000 : ms -> s
	{
		// Acceleration
		double t = (date - (this->rdv_date-this->accel_duration))/1000.0;
		out.x = 1.0/2.0*this->accel_value*t*t;
		out.y = 0;
		out.theta = 0;
		out.v = this->accel_value*t;
		out.w = 0;
	} else if(date < this->rdv_date + this->following_duration)
	{
		// Matching speed
		double t = ( date - this->rdv_date )/1000.0;
		out.x = Scenario::matching_speed*t + this->pt_endAccel.x;
		out.y = 0;
		out.theta = 0;
		out.v = Scenario::matching_speed;
		out.w = 0;
	} else if(date < this->rdv_date + this->following_duration + this->accel_duration)
	{
		// Decceleration
		double t = ( date - (this->rdv_date+this->following_duration) )/1000.0;
		out.x = -1.0/2.0*this->accel_value*t*t 
			+ Scenario::matching_speed*t + this->pt_endFollow.x;
		out.y = 0;
		out.theta = 0;
		out.v = -this->accel_value*t + Scenario::matching_speed;
		out.w = 0;
	} else {
		out.x = this->pt_end.x;
		out.y = 0;
		out.theta = 0;
		out.v = 0;
		out.w = 0;
	}
	
	return out;
}

template<class F_STATE>
Pose2d Follower<F_STATE>::calcTrajError(TRAJECTORY t, Pose2d p)
{
	double x_e = t.x - p.x;
	double y_e = t.y - p.y;
	
	Pose2d out;
	out.x = std::cos(p.theta)*x_e + std::sin(p.theta)*y_e;
	out.y = -std::sin(p.theta)*x_e + std::cos(p.theta)*y_e;
	out.theta = t.theta - p.theta;
	
	return out;
}

std::string state_str(F_LINE_STATE state){
	switch(state)
	{
		case F_LINE_STATE::RunUp : return "RunUp";
		case F_LINE_STATE::Ready : return "Ready";
		case F_LINE_STATE::Waiting : return "Waiting";
		case F_LINE_STATE::Running : return "Runing";
		case F_LINE_STATE::Finished : return "Finished";
		case F_LINE_STATE::Error : return "Error";
		default : return "Unknown";
	}
}

uint64_t get_date_ms()
{
	using namespace std::chrono;
	return duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();
}

double distance(Pose2d p1, Pose2d p2)
{
	return std::sqrt( (p2.x - p1.x)*(p2.x - p1.x) + (p2.y - p1.y)*(p2.y - p1.y) );
}

double sinc(double x)
{
	/* sinus cardinal for controller
	 */
	if(x == 0) {return 1;}
	return std::sin(x)/x;
}

//Write CSV
template<class F_STATE>
void addLine(Follower<F_STATE>* nav)
{
	std::fstream fout;
	fout.open(nav->file_path, std::ios::out | std::ios::app);
	
	auto now = std::chrono::system_clock::now();
	auto t = now.time_since_epoch();
	uint64_t d = std::chrono::duration_cast<std::chrono::milliseconds>(t).count();
	Pose2d p = nav->getPosition();
	
	fout << d << ","
		<< nav->rdv_date << ","
		<< nav->getActualFrontSpeed() << ","
		<< nav->getActualSteeringAngle() << ","
		<< nav->getFrontSpeedReference() << ","
		<< nav->getSteeringAngleReference() << ","
		<< p.x << ","
		<< p.y << ","
		<< p.theta << ","
		<< nav->traj.x << ","
		<< nav->traj.y << ","
		<< nav->traj.theta << ","
		<< nav->traj.v << ","
		<< nav->traj.w << ","
		<< nav->getFrontSpeedCommand() << ","
		<< nav->getSteeringAngleCommand() << ","
		<< "\n";
	fout.close();
}

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
	auto navigator = std::make_shared<FollowerLine>();
	rclcpp::spin(navigator);
	rclcpp::shutdown();
	return 0;
};
