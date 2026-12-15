//
// Created by da on 03/08/23.
//
#include "System.h"
#include <string>
using namespace std;
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("direct_sonar_odometry");
    string setting = argv[1];
    System sys(node, setting);
    sys.runRos();

    return 0;
}
