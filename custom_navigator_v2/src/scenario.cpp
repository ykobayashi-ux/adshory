#include "follower.hpp"

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose2_d.hpp"
#include "std_msgs/msg/u_int64.hpp"

#include "rapidxml.hpp"
#include "rapidxml_utils.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <string>	
#include <ctime>
#include <cmath>
#include <iostream>

using namespace rapidxml;

using Pose2d = geometry_msgs::msg::Pose2D;

void load_xml(std::string file_name);

template<typename data_type>
data_type parse_scalar(xml_node<> *node);

Pose2d parse_point(xml_node<> *node);

//void parse_point(xml_node<> *node);

namespace Scenario
{	
	uint64_t max_accel_duration; 					// Optimal acceleration duration (ms)

	double start_preci;								// Precision required at the starting point (m)

	double long_traj;
	double larg_traj;
	double dist_accel;								// Distance for the Acceleration / Deceleration (m)

	double manoeuvre_steer_angle;					// Steering angle reference for quarter-turn (can be different in reality due to lack of precision) (degree)
	double ajust_steer_angle;						// Steering angle reference for ajustment (degree)
	double r_manoeuvre;							 	// Manoeuvre steering radius (m)
	double matching_speed;							// Speed during the following phase (m/s)
	double manoeuvre_speed;							// Speed during the manoeuvre phase (m/s)
		
	// -------- Points
	Pose2d pt_start;				// Starting point (origin)
	Pose2d pt_runUp;				// Target point to have run up distance
	Pose2d pt_rdv;					// Rendez-vous point
	Pose2d pt_endMatch;				// End of the following part
	Pose2d pt_endDecel;				// End of the deceleration
	
	// Ending point for each Quarter Turns
	Pose2d pt_QT_0;
	Pose2d pt_QT_1;
	Pose2d pt_QT_2;
	Pose2d pt_QT_3;
	
	// Ending point for each Straigth Lines
	Pose2d pt_SL_1;
	Pose2d pt_SL_2;
	Pose2d pt_SL_3;
}

void setPointsValues()
{
	using namespace Scenario;
	
	load_xml("scenario.xml");
	r_manoeuvre = cst::rob_empat/std::tan(manoeuvre_steer_angle/180*cst::pi);
	
	// -------- Points
	// Starting point (origin)
	/*
	pt_start.x = 0.0;
	pt_start.y = 0.0;
	pt_start.theta = 0.0;
	*/

	// Starting point (origin)
	pt_runUp.x = -dist_accel;
	pt_runUp.y = 0.0;
	pt_runUp.theta = 0.0;

	// Rendez-vous point
	pt_rdv.x = 0.0;
	pt_rdv.y = 0.0;
	pt_rdv.theta = 0.0;

	// End of the following part
	pt_endMatch.x = long_traj;
	pt_endMatch.y = 0.0;
	pt_endMatch.theta = 0.0;

	// End of the deceleration
	pt_endDecel.x = long_traj + dist_accel;
	pt_endDecel.y = 0.0;
	pt_endDecel.theta = 0.0;

	// Ending point for each Quarter Turn
	pt_QT_0.x = long_traj + r_manoeuvre;
	pt_QT_0.y = -r_manoeuvre;
	pt_QT_0.theta = -cst::pi/2;
	
	pt_QT_1.x = long_traj;
	pt_QT_1.y = -larg_traj - r_manoeuvre;
	pt_QT_1.theta = -cst::pi;

	pt_QT_2.x = -r_manoeuvre;
	pt_QT_2.y = -larg_traj;
	pt_QT_2.theta = cst::pi/2;
	
	pt_QT_3.x = 0.0;
	pt_QT_3.y = 0.0;
	pt_QT_3.theta = 0.0;

	// Ending point for each Quarter Turn
	pt_SL_1.x = long_traj + r_manoeuvre;
	pt_SL_1.y = -larg_traj - r_manoeuvre;
	pt_SL_1.theta = -cst::pi/2;

	pt_SL_2.x = 0.0;
	pt_SL_2.y = -larg_traj - r_manoeuvre;
	pt_SL_2.theta = -cst::pi;
	
	pt_SL_3.x = -r_manoeuvre;
	pt_SL_3.y = -r_manoeuvre;
	pt_SL_3.theta = cst::pi/2;
}

void load_xml(std::string file_name)
{
	using namespace Scenario;
	
	file<> src_file(file_name.c_str());
	std::cout << "Fle cree : \n";
	
	xml_document src_doc;
	src_doc.parse<0>(src_file.data());
	std::cout << "Data parse : \n";
	xml_node<> *root = src_doc.first_node();
	std::cout << "Premier node obtenu : \n";
	
	// ------------------ Scalar ----------------
	xml_node<> *current_scalar = root->first_node("scalar");
	std::cout << "Premier scalar obtenu : \n";
	int count = 0;
	while(current_scalar != 0)
	{
		std::string name = current_scalar->first_node("name")->value();
		std::cout << "Scalar " << count;
		std::cout << ": " << name << "\n";
		if(name == "max_accel_duration")
		{max_accel_duration = parse_scalar<uint64_t>(current_scalar);}
		
		else if(name == "start_preci")
		{start_preci = parse_scalar<double>(current_scalar);}
			
		else if(name == "long_traj")
		{long_traj = parse_scalar<double>(current_scalar);}
			
		else if(name == "larg_traj")
		{larg_traj = parse_scalar<double>(current_scalar);}
			
		else if(name == "dist_accel")
		{dist_accel = parse_scalar<double>(current_scalar);}
			
		else if(name == "manoeuvre_steer_angle")
		{manoeuvre_steer_angle = parse_scalar<double>(current_scalar);}
		
		else if(name == "ajust_steer_angle")
		{ajust_steer_angle = parse_scalar<double>(current_scalar);}
			
		else if(name == "matching_speed")
		{matching_speed = parse_scalar<double>(current_scalar);}
		
		else if(name == "manoeuvre_speed")
		{manoeuvre_speed = parse_scalar<double>(current_scalar);}
		
		current_scalar = current_scalar->next_sibling("scalar");
		count++;
	}
	
	// ------------------ Point ----------------
	xml_node<> *current_point = root->first_node("point");
	std::cout << "Premier point obtenu : \n";
	count = 0;
	while(current_point != 0)
	{
		std::string name = current_point->first_node("name")->value();
		std::cout << "Point " << count;
		std::cout << ": " << name << "\n";
		if(name == "pt_start")
		{pt_start = parse_point(current_point);}
		
		current_point = current_point->next_sibling("point");
		count++;
	}
	
	std::cout << "Starting Point: \n"
		<< "\tx\ty\ttheta\n" 
		<< '\t' << pt_start.x 
		<< '\t' << pt_start.y 
		<< '\t' << pt_start.theta 
	<< '\n';
}

template<typename data_type>
data_type parse_scalar(xml_node<> *node)
{
	std::string str_val = node->first_node("value")->value();
	
	if(std::is_same<data_type,uint64_t>::value)
	{
		return std::stoull(str_val);
	}
	
	if(std::is_same<data_type,double>::value)
	{
		return std::stod(str_val);
	}
}

Pose2d parse_point(xml_node<> *node)
{
	Pose2d out;
	out.x = std::stod( node->first_node("value")->
		first_node("x")->value() );
	out.y = std::stod( node->first_node("value")->
		first_node("y")->value() );
	out.theta = std::stod( node->first_node("value")->
		first_node("theta")->value() );
	return out;
}
