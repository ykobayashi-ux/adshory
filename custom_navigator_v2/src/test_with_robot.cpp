#include "CustomNavigator.hpp"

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

class TestWithRobot : public CustomNavigator
{
	public:
		TestWithRobot(std::string name = "test_with_robot");
	protected:
		void calc_cmd_speed() override;
		void calc_ref_speed() override;
		void change_state(std::string ord) override;
};

TestWithRobot::TestWithRobot(std::string name) : CustomNavigator(name) {}

void TestWithRobot::calc_cmd_speed()
{
	/* For this application, simply duplicate the reference to have the command
	*/
	RCLCPP_INFO(this->get_logger(), "call speed callback : %0.2f",this->getActualFrontSpeed());
	this->setFrontSpeedCommand(this->getFrontSpeedReference());
}
	
void TestWithRobot::calc_ref_speed()
{
	/* Make the robot move at a speed of 0.1 for 5 sec
	*/
	Pose2d buff = this->getActualPosition();
	RCLCPP_INFO(this->get_logger(), "call pos callback : %0.2f",buff.x);
	if(this->getState() == STATE::Running) {
		if(this->getRunDuration() < 5 and std::abs(this->getFrontSpeedReference() - 0.1) > 0.001 ) {
			RCLCPP_INFO(this->get_logger(), "New Front Speed reference : %0.2f",0.1);
			this->setFrontSpeedReference(0.1);
		} else if(this->getRunDuration() >= 5 and this->getFrontSpeedReference() != 0.0) {
			RCLCPP_INFO(this->get_logger(), "New Front Speed reference : %0.2f",0.0);
			this->setFrontSpeedReference(0.0);
			
			// Stop the program
			this->endProgram();
		}
	}
}

void TestWithRobot::change_state(std::string ord)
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

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
	auto navigator = std::make_shared<TestWithRobot>();
	rclcpp::spin(navigator);
	rclcpp::shutdown();
	return 0;
};
