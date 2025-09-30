/**
 * @file    final.cpp
 * @brief   Controller example for controlling the cameras of the robot.
 *
 * @author  Ryan Buckley 
 * @author  Alexander Economakis 
 * @date    11-05-2025 
*/

#include "MyRobot.h"

//Main program for functionallity
int main(int argc, char** argv)
{
    MyRobot* my_robot = new MyRobot();

    my_robot->run();

    delete my_robot;

    return 0;
}
