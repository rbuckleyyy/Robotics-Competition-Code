#ifndef MY_ROBOT_H_
#define MY_ROBOT_H_

/**
 * @file    MyRobot.h
 * @brief   Controller example for controlling the cameras of the robot.
 *
 * @author  Ryan Buckley 
 * @author  Alexander Economakis 
 * @date    11-05-2025 
*/

//Includes neccesary for different libraries used
#include <iostream>
#include <webots/Robot.hpp>
#include <webots/Camera.hpp>
#include <webots/Motor.hpp>
#include <webots/Compass.hpp>
#include <webots/DistanceSensor.hpp>
#include <math.h>
#include <webots/PositionSensor.hpp>
#include <webots/GPS.hpp>

//Using namespaces standard and webots
using namespace std;
using namespace webots;

//Defining the amount of distance sensors used in the program
#define NUM_DISTANCE_SENSOR 13

//Distance threshold
#define DIS_THRESH 5

//Threshold
#define THRESHOLD 50

//Macros for the use in odometry
#define WHEELS_DISTANCE 0.3606   //[=] meters
#define WHEEL_RADIUS    0.0825 //[=] meters

#define ENCODER_TICS_PER_RADIAN 1

extern bool INIT;

//Essentially the finite state machine for the robots
enum RobotState
{
  TURN_RIGHT,
  GO_FORWARD,
  TURN_LEFT,
  BACK_UPR,
  BACK_UPL,
  TOO_CLOSE_LEFT,
  TOO_CLOSE_RIGHT,
  TOO_CLOSE_BACK,
  FOLLOWING,
  TOO_CLOSE_FRONT,
  SEARCH_TAKEOVER,
};

//The different wall following formats for the wall follower
enum WallFollowState
{
  LEFT,
  RIGHT,
};

enum RescueState
{
  Zero,
  One,
  Two,
  Three,
  ESCAPE,
  DONE,
};


class MyRobot : public Robot {
    public:

        //The constructor for MyRobot
        MyRobot();

        //Destructor for MyRobot
        ~MyRobot();
        
        //Declaration for function that will convert bearing into degrees
        //For use in compass
        double convert_bearing_to_degrees(const double* in_vector);
        
        //Declaration for the wall following function
        void wallFollowerLogic(WallFollowState currentWallSide, double front_ir, double innerLeft_ir,double innerRight_ir,
                  double outerLeft_ir,double outerRight_ir,double OouterLeft_ir, double OouterRight_ir,
                  double back_ir,double backleft_ir,double backright_ir,double backouterRight_ir);
         
        //The running function of the program
        void run();
        
        //Function to output odometry
        void print_odometry();
        
        //Function for moving forward
        void moveForward();
        
        //Function for turning left
        void turnLeft();
        
        //Function for turning right
        void turnRight();
        
        //Functiomn for 360
        void TSurn();
        
    private:
        //control time step
        int _time_step; 
        //velocities for the motors
        double _left_speed, _right_speed; 

        // Camera sensors
        Camera *_forward_camera;
        Camera *_spherical_camera;
        
        //Array of all the distance sensors that will be used in the code
        DistanceSensor*_distance_sensor[NUM_DISTANCE_SENSOR];
        const char *ds_name[NUM_DISTANCE_SENSOR] = {"ds0", "ds15","ds1",
        "ds14","ds2","ds13","ds3","ds12", "ds7", "ds8","ds5","ds10","ds11"};



        // Motors
        Motor* _left_wheel_motor;
        Motor* _right_wheel_motor;
        
        //Compass declaration
        Compass *_my_compass;
        
        //The current state of the robot movement
        RobotState currentState;
        
        //The curernt state of the rescue algorithm
        RescueState state_value;
        
        //Which wall we will be following
        WallFollowState currentWall;
        
         //GPS declaration
        GPS * _gps;

        // Motor Position Sensor
        PositionSensor* _left_wheel_sensor;
        PositionSensor* _right_wheel_sensor;

        //Variables for odometry
        float _x, _y; // [=] meters
        float _theta; // [=] rad
        float _sr, _sl;  // [=] meters

        //Misc state tracking
        float saved_degree, current_degree;
        int person_counter; //counts the persons
        int wall_detected;
        int turned;

        //Helper functions for odometry and behaviors
        void compute_odometry();
        float encoder_tics_to_meters(float tics);
        void handleStateSearch(double perc_left, double perc_middle, double perc_right, double front_ir);
        void handleStateApproach(double perc_middle, double front_ir, double perc_left, double perc_right);
        void handleStateTurn(double innerLeft_ir);
        void handleStateCircle(double perc_right, double front_ir, double innerLeft_ir, double innerRight_ir);
};

#endif

