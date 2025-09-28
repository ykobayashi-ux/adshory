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

using Pose2d = geometry_msgs::msg::Pose2D;

Follower::Follower(std::string name) : CustomNavigator(name)
{
	// Initialise the scenario's structure
	setPointsValues();
	RCLCPP_INFO(this->get_logger(), "Lecture ok : %0.2f",Scenario::manoeuvre_steer_angle);
	
	follower_state = F_STATE::RunUp;
	new_RDV = false;
	
	// Subscribed : order (/rdv_date)
	sub_rdv_ = this->create_subscription
		<std_msgs::msg::UInt64>
		("rdv_date", 10,
		std::bind(&Follower::rdv_callback, this, _1));
}

void Follower::rdv_callback(const std_msgs::msg::UInt64::SharedPtr msg)
{
	if(this->follower_state == F_STATE::Ready and !this->new_RDV) // Check if the robot is available
	{
		uint64_t d = get_date_ms();
		if(d > msg->data)
		{
			RCLCPP_INFO(this->get_logger(), "Impossible rendez-vous : date passed");
			return;
		}
		this->rdv_date = msg->data;
		this->new_RDV = true;
	}
}

void Follower::loop_fct()
{
	this->gestTraj();
	this->calc_ref_speed();
	this->calc_cmd_speed();
	this->send_cmd_speed();
}

void Follower::gestTraj()
{
	F_STATE state_pre = this->follower_state;
	
	switch(this->follower_state)
	{
		case F_STATE::RunUp :
		{
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::Ready;
			}
			break;
		}
		case F_STATE::Ready :
		{
			if(this->new_RDV)
			{
				uint64_t d = get_date_ms();
				if(this->rdv_date - d > Scenario::max_accel_duration)
				{
					this->follower_state = F_STATE::Waiting;
				} else {
					this->start_date = d;
					this->follower_state = F_STATE::Acceleration;
				}
				
				this->new_RDV = false;
			}
			
			break;
		}
		case F_STATE::Waiting :
		{
			uint64_t d = get_date_ms();
			if(this->rdv_date - d <= Scenario::max_accel_duration)
			{
				this->start_date = d;
				this->follower_state = F_STATE::Acceleration;
			}
			break;
		}
		case F_STATE::Acceleration :
		{	
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::Following;
			}
			break;
		}
		case F_STATE::Following :
		{
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::Decceleration;
			}
			break;
		}
		case F_STATE::Decceleration :
		{
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::GoBack;
			}
			break;
		}
		case F_STATE::GoBack :
		{
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::QuarterTurn0;
			}
			break;
		}
		case F_STATE::QuarterTurn0 :
		{
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::Front1;
			}
			break;
		}
		case F_STATE::Front1 :
		{
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::QuarterTurn1;
			}
			break;
		}
		case F_STATE::QuarterTurn1 :
		{
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::Front2;
			}
			break;
		}
		case F_STATE::Front2 :
		{
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::QuarterTurn2;
			}
			break;
		}
		case F_STATE::QuarterTurn2 :
		{
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::Front3;
			}
			break;
		}
		case F_STATE::Front3 :
		{
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::QuarterTurn3;
			}
			break;
		}
		case F_STATE::QuarterTurn3 :
		{
			if( this->isFinished() )
			{
				Pose2d p = this->getActualPosition();
				if( std::abs(p.x*p.x + p.y*p.y) <= Scenario::start_preci )
				{
					this->follower_state = F_STATE::Ready;
				} else {
					this->follower_state = F_STATE::Ajust3;
				}
			}
			break;
		}
		case F_STATE::Ajust3 :
		{
			if( this->isFinished() )
			{
				this->follower_state = F_STATE::RunUp;
			}
			break;
		}
	}
	
	// State changes
	if(state_pre != this->follower_state)
	{
		this->startPart();
		RCLCPP_INFO(this->get_logger(), "New state: %s", state_str(this->follower_state));
	}
}

void Follower::calc_cmd_speed() // -------------------------- TODO
{
	/* For this application, simply duplicate the reference to have the command 
	*/
	//RCLCPP_INFO(this->get_logger(), "call speed callback : %0.2f",this->getActualFrontSpeed());
	this->setFrontSpeedCommand(this->getFrontSpeedReference());
	this->setSteeringAngleCommand(this->getSteeringAngleReference());
}
	
void Follower::calc_ref_speed() // -------------------------- TODO
{
	/* Make the robot move with the entered steering angle until having made a U-turn
	*/
	//Pose2d buff = this->getActualPosition();
	//RCLCPP_INFO(this->get_logger(), "call pos callback : %0.2f",buff.x);
	
}

void Follower::change_state(std::string ord)
{
	if(ord == "run")
	{
		this->startProgram();
		// Start the Run-Up
		this->startPart();
		RCLCPP_INFO(this->get_logger(), "Programm started\n");
		
	} else if(ord == "stop" or ord == "pause") {
		follower_state = F_STATE::RunUp;
		this->endProgram();
		RCLCPP_INFO(this->get_logger(), "Programm stopped\n");
	}
}

void Follower::startPart()
{
	/* Switch between different conditions depending on the state
	 */
	
	// Unhandled states 
	//(Ready and Waiting are handled directely in gestTraj()
	if(this->follower_state == F_STATE::Error
		|| this->follower_state == F_STATE::Ready
		|| this->follower_state == F_STATE::Waiting)
	{return;}
	
	// Following state
	if(this->follower_state == F_STATE::Following)
	{this->start_Follow(); return;}
	
	// Speed Change states
	if(this->follower_state == F_STATE::Acceleration)
	{
		this->start_SpeedChange(
			Scenario::pt_rdv,
			Scenario::matching_speed,
			this->rdv_date - get_date_ms()
		);
		return;
	}
	
	if(this->follower_state == F_STATE::Decceleration)
	{
		this->start_SpeedChange(
			Scenario::pt_endDecel,
			0.0,
			Scenario::max_accel_duration
		);
		return;
	}
	
	
	// Backward states
	if(this->follower_state == F_STATE::RunUp)
	{
		this->start_Backward(
			Scenario::pt_runUp,
			'x'
		);
		return;
	}
	
	if(this->follower_state == F_STATE::GoBack)
	{
		this->start_Backward(
			Scenario::pt_endMatch,
			'x'
		);
		return;
	}
	
	// Quarter-Turn states
	if(this->follower_state == F_STATE::QuarterTurn0)
	{this->start_QuarterTurn(Scenario::pt_QT_0);return;}
	
	if(this->follower_state == F_STATE::QuarterTurn1)
	{this->start_QuarterTurn(Scenario::pt_QT_1);return;}
	
	if(this->follower_state == F_STATE::QuarterTurn2)
	{this->start_QuarterTurn(Scenario::pt_QT_2);return;}
	
	if(this->follower_state == F_STATE::QuarterTurn3)
	{this->start_QuarterTurn(Scenario::pt_QT_3);return;}
	
	// Straight Line states
	if(this->follower_state == F_STATE::Front1)
	{this->start_Front(Scenario::pt_SL_1,'y'); return;}
	
	if(this->follower_state == F_STATE::Front2)
	{this->start_Front(Scenario::pt_SL_2,'x'); return;}
	
	if(this->follower_state == F_STATE::Front3)
	{this->start_Front(Scenario::pt_SL_3,'y'); return;}
	
	// Adjustment states
	if(this->follower_state == F_STATE::Ajust0)
	{this->start_Adjustment(Scenario::pt_QT_0,'x');return;}
	
	if(this->follower_state == F_STATE::Ajust1)
	{this->start_Adjustment(Scenario::pt_QT_1,'x');return;}
	
	
	if(this->follower_state == F_STATE::Ajust2)
	{this->start_Adjustment(Scenario::pt_QT_2,'x');return;}
	
	if(this->follower_state == F_STATE::Ajust3)
	{this->start_Adjustment(Scenario::pt_QT_3,'x');return;}
}

POS_ERROR Follower::getPosError()
{
	/* Switch between different conditions depending on the state
	 */
	
	// Unhandled states
	if(this->follower_state == F_STATE::Error
		|| this->follower_state == F_STATE::Ready
		|| this->follower_state == F_STATE::Waiting)
	{return POS_ERROR();}
	
	// Following state
	if(this->follower_state == F_STATE::Following)
	{return this->getPosError_Follow();}
	
	// Speed Change states
	if(this->follower_state == F_STATE::Acceleration
		|| this->follower_state == F_STATE::Decceleration )
	{return this->getPosError_SpeedChange();}
	
	// Backward states
	if(this->follower_state == F_STATE::RunUp
		|| this->follower_state == F_STATE::GoBack )
	{return this->getPosError_Backward();}
	
	// Quarter-Turn states
	if(this->follower_state == F_STATE::QuarterTurn0
		|| this->follower_state == F_STATE::QuarterTurn1
		|| this->follower_state == F_STATE::QuarterTurn2
		|| this->follower_state == F_STATE::QuarterTurn3 )
	{return this->getPosError_QuarterTurn();}
	
	// Straight Line states
	if(this->follower_state == F_STATE::Front1
		|| this->follower_state == F_STATE::Front2
		|| this->follower_state == F_STATE::Front3 )
	{return this->getPosError_Front();}
	
	// Adjustment states
	if(this->follower_state == F_STATE::Ajust0
		|| this->follower_state == F_STATE::Ajust1
		|| this->follower_state == F_STATE::Ajust2
		|| this->follower_state == F_STATE::Ajust3 )
	{return this->getPosError_Adjustment();}
	
	return POS_ERROR();
}

double Follower::getSpeedError()
{
	/* Switch between different conditions depending on the state
	 */
	
	// Unhandled states
	if(this->follower_state == F_STATE::Error
		|| this->follower_state == F_STATE::Ready
		|| this->follower_state == F_STATE::Waiting)
	{return 0.0;}
	
	// Following state
	if(this->follower_state == F_STATE::Following)
	{return this->getSpeedError_Follow();}
	
	// Speed Change states
	if(this->follower_state == F_STATE::Acceleration
		|| this->follower_state == F_STATE::Decceleration )
	{return this->getSpeedError_SpeedChange();}
	
	// Backward states
	if(this->follower_state == F_STATE::RunUp
		|| this->follower_state == F_STATE::GoBack )
	{return this->getSpeedError_Backward();}
	
	// Quarter-Turn states
	if(this->follower_state == F_STATE::QuarterTurn0
		|| this->follower_state == F_STATE::QuarterTurn1
		|| this->follower_state == F_STATE::QuarterTurn2
		|| this->follower_state == F_STATE::QuarterTurn3 )
	{return this->getSpeedError_QuarterTurn();}
	
	// Straight Line states
	if(this->follower_state == F_STATE::Front1
		|| this->follower_state == F_STATE::Front2
		|| this->follower_state == F_STATE::Front3 )
	{return this->getSpeedError_Front();}
	
	// Adjustment states
	if(this->follower_state == F_STATE::Ajust0
		|| this->follower_state == F_STATE::Ajust1
		|| this->follower_state == F_STATE::Ajust2
		|| this->follower_state == F_STATE::Ajust3 )
	{return this->getSpeedError_Adjustment();}
	
	return 0.0;
}

bool Follower::isFinished()
{
	/* Switch between different conditions depending on the state
	 */
	
	// Unhandled states 
	//(Ready and Waiting are handled directely in gestTraj()
	if(this->follower_state == F_STATE::Error
		|| this->follower_state == F_STATE::Ready
		|| this->follower_state == F_STATE::Waiting)
	{return false;}
	
	// Following state
	if(this->follower_state == F_STATE::Following)
	{return this->isFinished_Follow();}
	
	// Speed Change states
	if(this->follower_state == F_STATE::Acceleration
		|| this->follower_state == F_STATE::Decceleration )
	{return this->isFinished_SpeedChange();}
	
	// Backward states
	if(this->follower_state == F_STATE::RunUp
		|| this->follower_state == F_STATE::GoBack )
	{return this->isFinished_Backward();}
	
	// Quarter-Turn states
	if(this->follower_state == F_STATE::QuarterTurn0
		|| this->follower_state == F_STATE::QuarterTurn1
		|| this->follower_state == F_STATE::QuarterTurn2
		|| this->follower_state == F_STATE::QuarterTurn3 )
	{return this->isFinished_QuarterTurn();}
	
	// Straight Line states
	if(this->follower_state == F_STATE::Front1
		|| this->follower_state == F_STATE::Front2
		|| this->follower_state == F_STATE::Front3 )
	{return this->isFinished_Front();}
	
	// Adjustment states
	if(this->follower_state == F_STATE::Ajust0
		|| this->follower_state == F_STATE::Ajust1
		|| this->follower_state == F_STATE::Ajust2
		|| this->follower_state == F_STATE::Ajust3 )
	{return this->isFinished_Adjustment();}
	
	return false;
}

std::string state_str(F_STATE state){
	switch(state)
	{
		case F_STATE::Error : return "Error";
		case F_STATE::RunUp : return "RunUp";
		case F_STATE::Ready : return "Ready";
		case F_STATE::Waiting : return "Waiting";
		case F_STATE::Acceleration : return "Acceleration";
		case F_STATE::Following : return "Following";
		case F_STATE::Decceleration : return "Decceleration";
		case F_STATE::GoBack : return "GoBack";
		case F_STATE::QuarterTurn0 : return "QuarterTurn0";
		case F_STATE::Ajust0 : return "Ajust0";
		case F_STATE::Front1 : return "Front1";
		case F_STATE::QuarterTurn1 : return "QuarterTurn1";
		case F_STATE::Ajust1 : return "Ajust1";
		case F_STATE::Front2 : return "Front2";
		case F_STATE::QuarterTurn2 : return "QuarterTurn2";
		case F_STATE::Ajust2 : return "Ajust2";
		case F_STATE::Front3 : return "Front3";
		case F_STATE::QuarterTurn3 : return "QuarterTurn3";
		case F_STATE::Ajust3 : return "Ajust3";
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

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
	auto navigator = std::make_shared<Follower>();
	rclcpp::spin(navigator);
	rclcpp::shutdown();
	return 0;
};
