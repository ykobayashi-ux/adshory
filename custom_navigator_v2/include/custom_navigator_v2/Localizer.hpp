#define NATNETLIB_EXPORTS

#include "NatNetTypes.h"
#include "NatNetClient.h"
#include "NatNetCAPI.h"

#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "tf2/LinearMath/Quaternion.hpp"

#include "conv_fun.hpp"

#include <string>
#include <iostream>

using Pose2d = geometry_msgs::msg::Pose2D;
using Pose = geometry_msgs::msg::Pose;

const int nSlideMean = 20;
const int robotID = 9; // ID of the Rigid body corresponding to the Robot

void callback_natnet(sFrameOfMocapData* data, void* pUserData);

class Localizer
{
	public:
		Localizer(std::string ip_serv = "192.168.100.202",
			std::string ip_loc = "192.168.100.73");
		Pose2d getPosition();
		bool isConnected();
		void loopLocalize(void* caller = nullptr);
		
		void setRawPosition(Pose q);
		
	protected: 
		bool connectStatus;
		
		Pose tPos[nSlideMean];	// Store the last nSlideMean measures
		int idx_pos;
		NatNetClient client;
		
		ErrorCode connectNatNet(sNatNetClientConnectParams c_param);
};
