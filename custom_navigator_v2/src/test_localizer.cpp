#include "rclcpp/rclcpp.hpp"

#include "Localizer.hpp"

#include <iostream>
#include <chrono>

using Pose2d = geometry_msgs::msg::Pose2D;
using Pose = geometry_msgs::msg::Pose;

using namespace std::chrono_literals;

class TestLoc : public rclcpp::Node
{
	public :
		TestLoc()
		: Node("TestLoc")
		{
			//this->loc = Localizer();
			this->timer_cb = create_wall_timer(
				1000ms, std::bind(&TestLoc::timer_callback, this));
		}
	protected :
		Localizer loc;
		rclcpp::TimerBase::SharedPtr timer_cb;
		
		void timer_callback()
		{
			RCLCPP_INFO(this->get_logger(), "Current status: %s",this->loc.isConnected() ? "true" : "false");
			RCLCPP_INFO(this->get_logger(), "Current position:");
			
			Pose2d p = loc.getPosition();
			RCLCPP_INFO(this->get_logger(),"\tx\ty\ttheta\n");
			RCLCPP_INFO(this->get_logger(),"\t%3.2f\t%3.2f\t%3.2f\n",
			p.x,
			p.y,
			p.theta);
		}
};

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<TestLoc>();
	rclcpp::spin(node);
	rclcpp::shutdown();
	return 0;
};

/*
int main(int argc, char * argv[])
{
	Localizer loc = Localizer();
	
	bool co = loc.isConnected();
	bool out = false;
	while(co && !out)
	{
		std::string in;
		std::cout << "Enter Command (r: read, q: quit):\n";
		std::cin >> in;
		
		if(in == "q") {out = true;}
		if(in == "r")
		{
			Pose2d p = loc.getPosition();
			printf("\tx\ty\ttheta\n");
			printf("\t%3.2f\t%3.2f\t%3.2f\n",
			p.x,
			p.y,
			p.theta);
		}
	}
	return 0;
}
*/
