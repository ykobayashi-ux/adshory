#include "conv_fun.hpp"

// ------------------------- Conversion Fuctions --------------------------------------
double convert_steering_angle_to_trans_rot_vel(double vel, double delta, double wb) 
{
	if (delta == 0) {
		return 0;
	};
			
	auto rad = wb / std::tan(delta);
	return vel / rad;
};

double convert_trans_rot_vel_to_steering_angle(double vel, double omega, double wb)
{
	/* Inspired by Andrew Ealovega,
	 * "twist_to_ackermann"
	 * https://github.com/iscumd/twist_to_ackermann
	*/
			
	if (omega == 0 || vel == 0) {
		return 0;
	}

	// Remove negative so steering doesn't reverse when reversing.
	vel = std::abs(vel);

	auto rad = vel / omega;
	return std::atan(wb / rad);
};

void PoseToPose2d(const Pose & p, Pose2d & p_2d)
{
	/* Inspired by Marco Antonio Arruda,
	 * "conversion_node.cpp"
	 * https://gist.github.com/marcoarruda/f931232fe3490b7fa20dbb38da1195ac
	*/
	p_2d.x = p.position.x;
	p_2d.y = p.position.y;
			
	tf2::Quaternion q(
		p.orientation.x,
		p.orientation.y,
		p.orientation.z,
		p.orientation.w
	);
	tf2::Matrix3x3 m(q);
			
	double roll, pitch, yaw;
	m.getRPY(roll, pitch, yaw);
	p_2d.theta = yaw;
};

void Pose2dToPose(const Pose2d & p_2d, Pose & p)
{
	p.position.x = p_2d.x;
	p.position.y = p_2d.y;
	p.position.z = 0;
	
	tf2::Quaternion q {};
	q.setRPY(0,0,p_2d.theta);
	q.normalize();
	
	/*
	p.orientation.x = q.x;
	p.orientation.y = q.y;
	p.orientation.z = q.z;
	p.orientation.w = q.w;
	*/
	p.orientation = tf2::toMsg(q);
}

void twist_to_ackermann(Twist::SharedPtr data_in, DriveSpeed & out, double wb)
{
	/* Inspired by Andrew Ealovega,
	* "twist_to_ackermann"
	* https://github.com/iscumd/twist_to_ackermann
	*/
	out.speed = data_in->linear.x;
	out.steering_angle = convert_trans_rot_vel_to_steering_angle(
		data_in->linear.x, data_in->angular.z, wb);
};
		
void ackermann_to_twist(DriveSpeed & data_in, Twist::SharedPtr out, double wb)
{
	out->linear.x = data_in.speed;
	out->linear.y = 0;
	out->linear.z = 0;
	out->angular.x = 0;
	out->angular.y = 0;
	out->angular.z = convert_steering_angle_to_trans_rot_vel(
	data_in.speed, data_in.steering_angle, wb);
};
