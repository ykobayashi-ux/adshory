#include "CustomNavigator.hpp"

using Pose2d = geometry_msgs::msg::Pose2D;
using Pose = geometry_msgs::msg::Pose;

double Te = 0.1; // Sampling time (need to match loop time in CustomNavigator.cpp)

//Simulation
Pose2d nextState(Pose2d p, DriveSpeed cmd)
{
	Pose2d out;
	// Speed static gain
	double v = 0.9*cmd.speed;
	out.x = v*std::cos(p.theta)*Te + p.x;
	out.y = v*std::sin(p.theta)*Te + p.y;
	out.theta = (v*std::sin(cmd.steering_angle)/wheelbase)*Te + p.theta;
	return out;
}

Pose2d sim_pos;

Localizer::Localizer(std::string ip_serv, std::string ip_loc)
{
	//Not used but to define
	for(int i1 = 0; i1 < nSlideMean; i1++)
	{
		this->tPos[i1] = Pose();
	}
	this->idx_pos = 0;
	
	//sim_pos.x = 0; sim_pos.y = 0; sim_pos.theta = 0;
	sim_pos.x = 1.0; sim_pos.y = -1.0; sim_pos.theta = 0.1;
	
	this->connectStatus = true;
}

bool Localizer::isConnected() {return this->connectStatus;}

void Localizer::loopLocalize(void* caller)
{
	CustomNavigator* nav = (CustomNavigator*) caller;
	
	DriveSpeed buff;

	buff.speed = nav->getFrontSpeedCommand();
	buff.steering_angle = nav->getSteeringAngleCommand();
	
	sim_pos = nextState(sim_pos, buff);
	
	nav->setActualFrontSpeed(buff.speed);
	nav->setActualSteeringAngle(buff.steering_angle);
}

void Localizer::setRawPosition(Pose q)
{
	// no use for this application
}

Pose2d Localizer::getPosition()
{
	return sim_pos;
}

ErrorCode Localizer::connectNatNet(sNatNetClientConnectParams c_param)
{
	// No use for this application
	return ErrorCode::ErrorCode_OK;
}

void callback_natnet(sFrameOfMocapData* data, void* pUserData)
{
	// No use for this application
}
