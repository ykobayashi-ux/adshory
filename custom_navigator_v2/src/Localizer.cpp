#include "Localizer.hpp"

using Pose2d = geometry_msgs::msg::Pose2D;
using Pose = geometry_msgs::msg::Pose;

Localizer::Localizer(std::string ip_serv, std::string ip_loc)
{
	//Pose buff[nSlideMean];
	//this->tPos = buff;
	for(int i1 = 0; i1 < nSlideMean; i1++)
	{
		this->tPos[i1] = Pose();
	}
	this->idx_pos = 0;
	
	//this->client = NatNetClient();
	
	sNatNetClientConnectParams parameters = sNatNetClientConnectParams();
	parameters.connectionType = ConnectionType::ConnectionType_Unicast;
	parameters.serverCommandPort = 1510;
	parameters.serverDataPort = 1511;
	parameters.serverAddress = ip_serv.c_str();
	parameters.localAddress = ip_loc.c_str();
	parameters.multicastAddress = "0.0.0.0";
	
	this->connectStatus = true;
	
	ErrorCode err = this->connectNatNet(parameters);
	if(err != ErrorCode::ErrorCode_OK)
	{
		this->client.Disconnect();
		this->connectStatus = false;
	}
}

bool Localizer::isConnected() {return this->connectStatus;}

void Localizer::loopLocalize(void* caller)
{
	// No use for this application
}

void Localizer::setRawPosition(Pose q)
{
	//No conversion nor SlidingMean, it's done in getPosition to avoid useless computation
	this->tPos[this->idx_pos] = q;
	// Update idx to overwrite the oldest value
	this->idx_pos = (this->idx_pos + 1) % nSlideMean;
}

Pose2d Localizer::getPosition()
{
	Pose p = this->tPos[0];
	// Sliding mean (to supress noise)
	for(int i1 = 1; i1 < nSlideMean; i1++)
	{
		p.position.x += this->tPos[i1].position.x;
		p.position.y += this->tPos[i1].position.y;
		p.position.z += this->tPos[i1].position.z;
		
		p.orientation.x += this->tPos[i1].orientation.x;
		p.orientation.y += this->tPos[i1].orientation.y;
		p.orientation.z += this->tPos[i1].orientation.z;
		p.orientation.w += this->tPos[i1].orientation.w;
	}
	
	p.position.x = p.position.x/nSlideMean;
	p.position.y = p.position.y/nSlideMean;
	p.position.z = p.position.z/nSlideMean;
		
	p.orientation.x = p.orientation.x/nSlideMean;
	p.orientation.y = p.orientation.y/nSlideMean;
	p.orientation.z = p.orientation.z/nSlideMean;
	p.orientation.w = p.orientation.w/nSlideMean;
	
	// Conversion with change of coordonate system
	Pose2d out;
	//PoseToPose2d(p,out);
	out.x = -p.position.x;
	out.y = p.position.z;
			
	tf2::Quaternion q(
		p.orientation.x,
		p.orientation.y,
		p.orientation.z,
		p.orientation.w
	);
	tf2::Matrix3x3 m(q);
			
	double roll, pitch, yaw;
	m.getRPY(roll, pitch, yaw);
	//p_2d.theta = yaw;
	out.theta = pitch;
	
	return out;
}

ErrorCode Localizer::connectNatNet(sNatNetClientConnectParams c_param)
{
	// ------------------------- Connection -----------------
	auto err_connect = this->client.Connect(c_param);
	
	if(err_connect != ErrorCode::ErrorCode_OK){
		std::cout << "Erreur a la connection : " << err_connect << "\n";
		return err_connect;
	}
	
	// ------------------------- Check connection -----------------
	sServerDescription servDesc = sServerDescription();
	auto err_getDesc = this->client.GetServerDescription(&servDesc);
	
	if(err_getDesc != ErrorCode::ErrorCode_OK){
		std::cout << "Erreur a la demande de description : " << err_getDesc << "\n";
		return err_getDesc;
	}
	
	// ------------------------- Set Callback function -----------------
	auto error_setCallback = client.SetFrameReceivedCallback(callback_natnet,this);
	if(error_setCallback != ErrorCode::ErrorCode_OK){
		std::cout << "Erreur a l'ecriture de la callback function : " << error_setCallback << "\n";
		return error_setCallback;
	}
	
	return ErrorCode::ErrorCode_OK;
}

void callback_natnet(sFrameOfMocapData* data, void* pUserData)
{
	Localizer* loc = (Localizer*) pUserData;
	Pose p;
	
	int i1 = 0;
	bool flag = false;
	while(!flag && i1 < data->nRigidBodies)
	{
		auto element = data->RigidBodies[i1];
		if(element.ID == robotID)
		{
			flag = true;
			
			p.position.x = element.x;
			p.position.y = element.y;
			p.position.z = element.z;
			p.orientation.x = element.qx;
			p.orientation.y = element.qy;
			p.orientation.z = element.qz;
			p.orientation.w = element.qw;
		}
		i1++;
	}
	
	if(flag)
	{
		loc->setRawPosition(p);
	}
}
