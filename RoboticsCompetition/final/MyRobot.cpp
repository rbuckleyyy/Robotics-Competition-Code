/**
 * @file    MyRobot.cpp
 * @brief   Controller example for controlling the cameras of the robot.
 *
 * @author  Ryan Buckley 
 * @author  Alexander Economakis 
 * @date    11-05-2025 
*/

//ADD GPS AND FINISHED CALCULUTOR
//EDIT COLLISION SENSORS
//MAKE SURE ROBOT GOES TO BACK WALL AFTER SAVING BOTH
//OUTPUT STATEMENT WHEN SOMEONE HAS BEEN SAVED

//WORLDS USED FOR IN CLASS COMPETITION 
//1,2,3,8,9

//WORLD 1:

//WORLD 2: 4:11

//WORLD 3: 4:31 (With alternating wall followers)
//WORLD 3: 4:41 (Without alternating wall followers)

//WORLD 4: 3:44 (Without alternating wall followers)
//WORLD 4: 3:20 (With alternating wall followers) 

//WORLD 5: 4:19 (Without alternating wall followers)
//WORLD 5: 4:22 (With alternating wall followers)

//WORLD 6: 4:32 (Without alternating wall followers)
//World 6: 3:16 (With alternating wall followers)

//World 7: 3:46 (Without alternating wall followers)
//World 7: 3:09 (With alternating wall followers)

//World 8: 4:01 (Without alternating wall followers)
//World 8: 4:18 (With alternating wall followers)

//World 9: 5:11 (Without alternating wall followers)
//World 9: 5:50 (With alterating wall followers) 

//World 10: DNF

#include "MyRobot.h"

//////////////////////////////////////////////
//The initializer for my robot
//This is where we set everything up correctly
MyRobot::MyRobot() : Robot()
{
    // init default values
    //Time step value increase for debugging
    _time_step = 64;

    //Initalizing the speed to zero
    _left_speed = 0;
    _right_speed = 0;   
    
    //Initializing the distance sensors
    for (int ind = 0; ind < NUM_DISTANCE_SENSOR; ind++)
    {
    cout << "Initializing distance sensor: " << ds_name[ind] <<endl;
    _distance_sensor[ind] = getDistanceSensor(ds_name[ind]);
    _distance_sensor[ind]->enable(_time_step);
    }

    // get cameras and enable them
    _forward_camera = getCamera("camera_f");
    _forward_camera->enable(_time_step);
    _spherical_camera = getCamera("camera_s");
    _spherical_camera->enable(_time_step);


    // Motor initialization
    _left_wheel_motor = getMotor("left wheel motor");
    _right_wheel_motor = getMotor("right wheel motor");

    // Set position to infinity to allow velocity control
    _right_wheel_motor->setPosition(INFINITY); 
    _left_wheel_motor->setPosition(INFINITY);

    // Set initial velocity to 0
    _right_wheel_motor->setVelocity(0.0);
    _left_wheel_motor->setVelocity(0.0);
    
    // get and enable the compass device
    _my_compass = getCompass("compass");
    _my_compass->enable(_time_step);
    
    //Initalize postion sensors for wheel encoders
    _left_wheel_sensor = getPositionSensor("left wheel sensor");
    _right_wheel_sensor = getPositionSensor("right wheel sensor");
    _left_wheel_sensor->enable(_time_step);
    _right_wheel_sensor->enable(_time_step);
    
    //Initailize the GPS
    _gps = getGPS("gps");
    _gps->enable(_time_step);
    
}




//////////////////////////////////////////////
//The deconstructor of the MyRobot to be executed at the end of 
//Code execution in order to shut everything down correctly
MyRobot::~MyRobot()
{
    // disable camera devices
    _forward_camera->disable();
    _spherical_camera->disable();
    
    //Disable the compass 
    _my_compass->disable();
    
    //Disable robot's sensors 
    _left_wheel_sensor->disable();
    _right_wheel_sensor->disable();
    
    //Disable the GPS on the robot
    _gps->disable();
    
    //Disable the distance sensors
    for (int ind = 0; ind < NUM_DISTANCE_SENSOR; ind++)
    {
    cout << "Disabling distance sensor: " << ds_name[ind] <<endl;
    _distance_sensor[ind]->disable();
    }
}

//////////////////////////////////////////////

void MyRobot::run()
{ 
    //Creating a double for our compass angle that will be used
    //Throughout the code in order to view the value of the compas
    double compass_angle;
    
    //Characters to be used for our RGB values
    unsigned char green = 0, red = 0, blue = 0;

    // get size of images for forward camera
    int image_width_f = _forward_camera->getWidth();
    int image_height_f = _forward_camera->getHeight();
    cout << "Size of forward camera image: " << image_width_f << ", " <<  image_height_f << endl;

    // get size of images for spherical camera
    int image_width_s = _spherical_camera->getWidth();
    int image_height_s = _spherical_camera->getHeight();
    cout << "Size of spherical camera image: " << image_width_s << ", " << image_height_s << endl;

    //Setting our start boolean to true in order to orientate
    //The robot later on 
    WallFollowState currentWallSide = RIGHT;
    bool start = true;
    
    cout << "" << endl;
    cout << "Welcome to the rescue robot" << endl;
    cout << "This robot has functionality: " << endl;
    cout << "    -Navigate through the maze" << endl;
    cout << "    -Rescue two people" << endl;
    cout << "    -Return to starting postion" << endl;
    cout << "In the console you can observe what actions the robot is executing to achieve these goals" << endl;
    cout << "Enjoy!" << endl;
    cout << "" << endl;
    
    while (step(_time_step) != -1)
    {        
        cout << "" << endl;
        //The sum values of the different areas
        int sum_left = 0, sum_forward = 0, sum_right = 0;
        //Setting the sum of yellow pixels that are counted in the image
        int yellow_pixel_count = 0;  
           
        //Refreshing all of our IR sensors with the values
        //From the array of all our distance sensors (defined in the header file)
        double front_ir = 0.0, innerLeft_ir = 0.0, innerRight_ir =
        0.0, outerLeft_ir = 0.0,outerRight_ir = 0.0, OouterLeft_ir = 0.0, OouterRight_ir = 0.0, back_ir = 0.0,
        backleft_ir = 0.0, backright_ir = 0.0, backouterRight_ir = 0.0;
        front_ir = 0.5*(_distance_sensor[0]->getValue()+_distance_sensor[1]->getValue());
        innerLeft_ir = _distance_sensor[2]->getValue();
        innerRight_ir = _distance_sensor[3]->getValue();
        outerLeft_ir = _distance_sensor[4]->getValue();
        outerRight_ir = _distance_sensor[5]->getValue();
        OouterLeft_ir = _distance_sensor[6]->getValue();
        OouterRight_ir = _distance_sensor[7]->getValue();
        back_ir = 0.5*(_distance_sensor[8]->getValue()+_distance_sensor[9]->getValue());
        backleft_ir = _distance_sensor[10]->getValue();
        backright_ir = _distance_sensor[11]->getValue();
        backouterRight_ir = _distance_sensor[12]->getValue();
         
        //Outputting all the values from the IR sensors
        //The main functionality of these is to make the debugging
        //Process easier  
        // cout << "Reading from frontIR " << front_ir << endl;
        // cout << "Reading from innerLeftIR " << innerLeft_ir << endl;
        // cout << "Reading from innerRightIR " << innerRight_ir << endl;  
        // cout << "Reading from outerLeftIR " << outerLeft_ir << endl; 
        // cout << "Reading from outerRightIR " << outerRight_ir << endl;
        // cout << "Reading from OouterLeftIR " << OouterLeft_ir << endl; 
        // cout << "Reading from OouterRightIR " << OouterRight_ir << endl; 
        // cout << "Reading from backIR " << back_ir << endl;
        // cout << "Reading from backleftIR " << backleft_ir << endl;
        // cout << "Reading from backrightIR " << backright_ir << endl;
        // cout << "Reading from backouterRightIR " << backouterRight_ir << endl;        
        
        //Passing our values into the wall follower logic in order for the robot to 
        //have the right functionality
        //Keep in mind the wall following logic can change between right following
        //And left following
        if(currentState != SEARCH_TAKEOVER)
        {
            wallFollowerLogic(currentWallSide, front_ir, innerLeft_ir, innerRight_ir,
            outerLeft_ir, outerRight_ir, OouterLeft_ir, OouterRight_ir,
            back_ir, backleft_ir, backright_ir, backouterRight_ir);       
        }
        else 
        {
            //Cout statement so user may know when the wall follower logic is turned off
            cout << "In search takeover wallfollower logic function not called" << endl;
        }
        //Getting the front image from the camera
        const unsigned char *image_f = _forward_camera->getImage();
        //Getting the spherical camera image
        const unsigned char *image_s = _spherical_camera->getImage();
        
        //For loop for scanning the image in search of green (people to save)
        for (int y = 0; y < image_height_f; y++)
        {
          for (int x = 0; x < image_width_f; x++) 
          {
              green = _forward_camera->imageGetGreen(image_f, image_width_f, x, y);
              red = _forward_camera->imageGetRed(image_f, image_width_f, x, y);
              blue = _forward_camera->imageGetBlue(image_f, image_width_f, x, y);

              // Detect green pixels and categorize them into left, center, and right regions
              if (green > 100 && green > red + 30 && green > blue + 30) 
              {
                  if (x < image_width_f * 0.15) {
                      sum_left++;
                  } else if (x < image_width_f * 0.85) {
                      sum_forward++;
                  } else {
                      sum_right++;
                  }
              }
          }
        }
        
                //For loop for scanning the image in search of green (people to save)
        for (int y = 0; y < image_height_s; y++)
        {
          for (int x = 0; x < image_width_s; x++) 
          {
              green = _spherical_camera->imageGetGreen(image_s, image_width_s, x, y);
              red = _spherical_camera->imageGetRed(image_s, image_width_s, x, y);
              blue = _spherical_camera->imageGetBlue(image_s, image_width_s, x, y);
              // Detect yellow pixels and count how many are observed by the camera 
              if (red > 100 && green > 100 && blue < 80 && abs(red - green) < 50) 
              {
                  yellow_pixel_count++;
              }
          }
        }
        
///////////////////////////////////////////////////////////////////////////
        // //This if statement will notify terminal when the robot is ontop of a yellow line
        // cout << "Yellow pixel count: " << yellow_pixel_count << endl;
        if(yellow_pixel_count >= 420)
        {
          //Getting the GPS values;
          float xPos = _gps->getValues()[2];   
          //Output the GPS values to the terminal for debbugging purposes
          // cout << "X position " << xPos << endl;
          // cout << "Y position " << yPos << endl;
          // cout << "Z position " << zPos << endl;

          int currentTime = getTime();
          if(xPos == -6 && currentTime >= 60)
          {
             cout << "" << endl;
             cout << "MISSION COMPLETE" << endl;
             cout << "At time: " << getTime() << endl;
             
             _right_wheel_motor->setVelocity(0);
             _left_wheel_motor->setVelocity(0);
             //Purposeful infinite loop in order to keep robot still
              while (true)
              {
                  step(_time_step);  //Keep simulation going yet robot will not have any logic
              }
          }
        }
///////////////////////////////////////////////////////////////////////////
        
        // Calculate percentages of green pixels in different regions
        double percentage_left_green = (sum_left / (float)(image_width_f * 0.15 * image_height_f)) * 100;
        double percentage_middle_green = (sum_forward / (float)(image_width_f * 0.70 * image_height_f)) * 100;
        double percentage_right_green = (sum_right / (float)(image_width_f * 0.15 * image_height_f)) * 100;
        
                
       //This if statement is executed at the start of the program
       //Its goal is to get the robot to face the back wall 
       //In order to start the wall following logic
       if(start == true)
       {     
              //Re-read compass value here to update condition
              const double *compass_val = _my_compass->getValues(); 
                               
              // //convert compass bearing vector to angle, in degrees
              
              compass_angle = convert_bearing_to_degrees(compass_val);  
              while (compass_angle < 10 || compass_angle < 350) 
              { 
              if(compass_angle < 360)
              {                           
              _left_speed = -5;
              _right_speed = 5;
              }
              else 
              {
              _left_speed = 5;
              _right_speed = -5;
              }
              _right_wheel_motor->setVelocity(_right_speed);
              _left_wheel_motor->setVelocity(_left_speed);
              step(_time_step);  // advance simulation

              //Re-read compass value here to update condition
              const double *compass_val = _my_compass->getValues(); 
                               
              // //convert compass bearing vector to angle, in degrees
              compass_angle = convert_bearing_to_degrees(compass_val);

              // //print sensor values to console for debugging
              //cout << "Compass angle (degrees): " << compass_angle << endl;
              }        
              //cout for debugging purposes        
              // cout << "Initial forward" << endl;
              while(front_ir == 0 || innerLeft_ir == 0 || innerRight_ir == 0)
              {
                step(_time_step);
                _left_speed = 7;
                _right_speed = 7;
                _right_wheel_motor->setVelocity(_right_speed);
                _left_wheel_motor->setVelocity(_left_speed);
                front_ir = 0.5*(_distance_sensor[0]->getValue()+_distance_sensor[1]->getValue());
                innerLeft_ir = _distance_sensor[2]->getValue();
                innerRight_ir = _distance_sensor[3]->getValue();
              }          
       } 
       start = false; 
            // //read the sensors
            const double *compass_val = _my_compass->getValues();

            // //convert compass bearing vector to angle, in degrees
            compass_angle = convert_bearing_to_degrees(compass_val);

            // //print sensor values to console
            // cout << "Compass angle (degrees): " << compass_angle << endl;
                
            //Statements to avoid collisions in our wall following                 
            if(back_ir > 600 || front_ir > 600 || innerRight_ir > 650 || innerLeft_ir > 650)
            {
              if(back_ir > 600)
              {            
              //cout << "Back_ir limit exceeded!" << endl;
              currentState = TOO_CLOSE_BACK;
              }
              if(front_ir > 600 || innerRight_ir > 650 || innerLeft_ir > 650)
              {
              //cout << "Front_ir limit exceeded!" << endl;
              //Different backup functions for different wall following formats
              if(currentWallSide == LEFT)
              {
                currentState = BACK_UPL;
              }
              else
              {
                currentState = BACK_UPR;
              }       
              } 
            } 
 
                            
                                     
          //Correction double that will be used in order to make fine adjustments and keep wall following smooth
          double correction = 0.0; 

          //Switch statements that will be used for our movement in wall following
          switch(currentState)
          {
          case TURN_RIGHT:
              cout << "Turning Right" << endl;
              _left_speed = 6.5;
              _right_speed = 2.5;
              break;
      
          case TURN_LEFT:
              cout << "Turning Left" << endl;
              _left_speed = 2.5;
              _right_speed = 6.5;
              break;
      
          case GO_FORWARD:
              cout << "Going forward" << endl;
              _left_speed = 7;
              _right_speed = 7;
              break;
      
          case BACK_UPR:
              cout << "Backing up (Right)" << endl;
              _left_speed = -5.5;
              _right_speed = -3;
              break;
      
          case BACK_UPL:
              cout << "Backing up (Left)" << endl;
              _left_speed = -3;
              _right_speed = -5.5;
              break;
      
          case TOO_CLOSE_LEFT:
              //Correction used here in order to make adjustments more smooth
              cout << "Too close to left" << endl;
              correction = 1.0;
              _left_speed = 6 - correction;
              _right_speed = 6 + correction;
              break;
      
          case TOO_CLOSE_RIGHT:
              //Correction used here in order to make adjustments more smooth
              cout << "Too close to right" << endl;
              correction = 1.0;
              _left_speed = 6 + correction;
              _right_speed = 6 - correction;
              break;
      
          case TOO_CLOSE_BACK:
              cout << "Too close to back" << endl;
              _left_speed = 4;
              _right_speed = 4;
              break;
      
          case FOLLOWING:
              cout << "Following" << endl;
              //Corretion used ot make the wall following as efficent as possible
              //Utilizes difference in sensors with small multiplier
              correction = (innerRight_ir - innerLeft_ir) * 0.005;
              _left_speed = 7 - correction;
              _right_speed = 7 + correction;
              break;
      
          case TOO_CLOSE_FRONT:
              cout << "Too close to front sensor" << endl;
              _left_speed = -4;
              _right_speed = -4;
              break;
          case SEARCH_TAKEOVER:
              //Search will take over the wall following operations
              cout << "In search takeover wall following disabled" << endl;
              break;                      
        }
            //These are the different states for our rescue algotithm
            //state zero is always searching for green once found it transfers to state approach
          //State one tracks the people and goes to them, spining once close enough
          //State two turns the robot so it is side on to the person
          //State three circles the person looking for the second human
          //State escape is for when we have found all the people and will start to initialize our going back process
          //State done is for when we are fully done and the wall following logic can take over
          //The commented cout statements were used in debugging
        switch(state_value) 
        {
          case Zero:
          {
              //cout << "In case zero" << endl;
              //Cout statements that print out the values of green in the different sections for debugging purposes
              // cout << "Percentage green left " << percentage_left_green << endl;
              // cout << "Percentage green middle " << percentage_middle_green << endl;
              // cout << "Percentage green right " << percentage_right_green << endl;              
              handleStateSearch(percentage_left_green, percentage_middle_green, percentage_right_green, front_ir);
              // //Re-read compass value here to update condition
              const double *compass_val = _my_compass->getValues(); 
              saved_degree = convert_bearing_to_degrees(compass_val);
              break;
          }
          case One:
          {
              //heads towards humans and captures them when close enough
              //cout << "In case One" << endl;
              currentState = SEARCH_TAKEOVER;
              handleStateApproach(percentage_middle_green, front_ir, percentage_left_green, percentage_right_green);
              break;
          }
          case Two:
          {
              //turns robot so it is side on to human
              //cout << "In case Two" << endl;
              currentState = SEARCH_TAKEOVER;
              handleStateTurn(OouterLeft_ir);
              break;
          }
          case Three:
          {
          
              //cirles the human so that it doesn't mistaken it a recpature it while looking for the second human and then repeats above for second human
              //cout << "In case Three" << endl;
              currentState = SEARCH_TAKEOVER;
              handleStateCircle(percentage_right_green, front_ir, OouterLeft_ir, OouterRight_ir);
              break;
          }
          case ESCAPE:
              //once both humans are found it escapes and goes back into the maze solver code
              //cout << "In case Escape" << endl;              
              while (compass_angle < 170 || compass_angle > 190) 
              { 
              //Setting the speeds to enable the robot to turn                          
              _left_speed = -5;
              _right_speed = 5;
              
              _right_wheel_motor->setVelocity(_right_speed);
              _left_wheel_motor->setVelocity(_left_speed);
              step(_time_step);  // advance simulation

              //Re-read compass value here to update condition
              const double *compass_val = _my_compass->getValues(); 
                               
              // //convert compass bearing vector to angle, in degrees
              compass_angle = convert_bearing_to_degrees(compass_val);

              // //print sensor values to console
              // cout << "Compass angle (degrees): " << compass_angle << endl;
              }                
              currentState = GO_FORWARD;
    
             // cout << "Setting state value to done" << endl;
              //LOGIC FOR switching wall follower sides
              if(currentWallSide == RIGHT)
              {
                currentWallSide = LEFT;
              }
              else
              {
                currentWallSide = RIGHT;
              }
              
              state_value = DONE;
              break;
          case DONE:
              //cout << "In done" << endl;
              currentState = GO_FORWARD;
              break;
        }
            

// Unified motor speed setting
_right_wheel_motor->setVelocity(_right_speed);
_left_wheel_motor->setVelocity(_left_speed);
                                                                          
}
}

//This area is where we will define all of our different functions
//////////////////////////////////////////////

//function to convert odometry bearing from radians to degrees
double MyRobot::convert_bearing_to_degrees(const double* in_vector) 
{
    double rad = atan2(in_vector[2], in_vector[0]);
    double deg = rad * (180.0 / M_PI);
    
    if(deg < 0.0)
    {
    deg = deg + 360.0;
    }
    return deg;
}

void MyRobot::wallFollowerLogic(WallFollowState currentWallSide, double front_ir, double innerLeft_ir,double innerRight_ir,
                  double outerLeft_ir,double outerRight_ir,double OouterLeft_ir, double OouterRight_ir,
                  double back_ir,double backleft_ir,double backright_ir,double backouterRight_ir)
{
            if (currentWallSide == RIGHT)
            {
            //This statement will make the robot turn right when the option is available
            if(front_ir < 30 && outerRight_ir == 0 && innerRight_ir == 0 && OouterRight_ir <= 650)
            {
              currentState = TURN_RIGHT;
            }         
            //This statement will make the robot go forward when the option is available   
            else if(front_ir < 900 && innerLeft_ir < 900 && innerRight_ir < 900 && OouterRight_ir < 800 && outerLeft_ir < 700 && OouterLeft_ir < 700)
            {   
              currentState = GO_FORWARD;
            }
            //This statement will cause the robot to follow the wall when appropriate                           
            else if(front_ir < 1000 && OouterRight_ir > 800 && outerRight_ir < 800)
            {
              cout << "Front clear and wall to right, following" << endl;
              currentState = FOLLOWING;           
            } 
            //This statement will let the robot adjust itself when it is too close to the right wall         
            if(innerRight_ir > 500 && outerRight_ir > 650 && OouterRight_ir > 700) 
            {
              cout << "Front clear too close to wall to right" << endl;
              currentState = TOO_CLOSE_RIGHT;                      
            }
            //This statement will let the robot adjust itslef when it is too close to the left wall
            if(front_ir < 600 && innerLeft_ir > 700 && outerLeft_ir > 950 && OouterLeft_ir > 950)
            {
              cout << "Too close to left wall" << endl;
              currentState = TOO_CLOSE_LEFT;
            } 
            }
            
            //Logic for when the wall follow side is set to left
            if(currentWallSide == LEFT)
            {
              // Turn left when the option is available
              if(front_ir < 30 && outerLeft_ir == 0 && innerLeft_ir == 0 && OouterLeft_ir <= 650)
              {
                  currentState = TURN_LEFT;
              }
              //This statement will allow the robot to go forward when it is appropriate
              else if(front_ir < 900 && innerLeft_ir < 900 && innerRight_ir < 900 &&
                      OouterLeft_ir < 800 && outerRight_ir < 700 && OouterRight_ir < 700)
              {
                  currentState = GO_FORWARD;
              }
              
              //This statement will allow the robot to follow the wall when appropriate
              else if(front_ir < 1000 && OouterLeft_ir > 800 && outerLeft_ir < 800)
              {
                  cout << "Front clear and wall to left, following" << endl;
                  currentState = FOLLOWING;
              }
          
              // If too close to the left wall
              if(innerLeft_ir > 500 && outerLeft_ir > 650 && OouterLeft_ir > 700)
              {
                  cout << "Front clear but too close to wall to left" << endl;
                  currentState = TOO_CLOSE_RIGHT;
              }
          
              // If too close to the right wall
              if(front_ir < 600 && innerRight_ir > 700 && outerRight_ir > 950 && OouterRight_ir > 950)
              {
                  cout << "Too close to right wall" << endl;
                  currentState = TOO_CLOSE_LEFT;
              }
              }              
}

//calculates the angleualr diffeence, used for turning the robot 180 sgrees
double angular_difference(double a, double b) {
    double diff = fmod((a - b + 540), 360) - 180;
    return fabs(diff);
}

//used for searching for the humans 
void MyRobot::handleStateSearch(double perc_left, double perc_middle, double perc_right, double front_ir) {
    if (perc_left + perc_middle + perc_right > 2)
    {
        //If we have enough percentage of green between all the segments we will pursure the human
        cout << "Human found approaching..." << endl;
        //Outputting the value of the front IR sensor for debugging purposes
        cout << "Front IR " << front_ir << endl;
        if (front_ir > 200) 
        {
            _left_speed = -5;
            _right_speed = -5;
            state_value = One;
            cout << "test" << endl;
            cout << "Human centered" << endl;
        } else 
        {
            double turn_strength = (perc_right - perc_left) * 0.1;
            cout << turn_strength << endl;
            turn_strength = max(-5.0, min(5.0, turn_strength));
            _left_speed = 8.0 + turn_strength;
            _right_speed = 8.0 - turn_strength;
            if((perc_middle + perc_right + perc_left) >= 100)
            {
                _left_speed = 5;
                _right_speed = 5;
                cout << "slow" << endl;
            }
            //clamp speed
            _left_speed = max(-10.0, min(10.0, _left_speed));
            _right_speed = max(-10.0, min(10.0, _right_speed));
        } 
        cout << "speedL " << _left_speed << endl;
        cout << "speedR " << _right_speed << endl;
            
    } 
}

//turns to capture the human
void MyRobot::handleStateApproach(double perc_middle, double front_ir, double perc_left, double perc_right) 
{   
    //This will add one to the counter of how many people we have saved
    person_counter++;
    cout << "Capturing Human " << person_counter << endl;
    
     //Re-read compass value here to update condition
    const double *compass_val = _my_compass->getValues(); 
         
    // //convert compass bearing vector to angle, in degrees
    current_degree = convert_bearing_to_degrees(compass_val);

    //This function causes the robot to do a 360 degree turn
    TSurn();
    
    cout << "Human centered and within distance" << endl; //if person 1 is already caught and has caught person 2 it will escape 
    if (person_counter == 2) 
    {
        cout << "In if statement" << endl;
        state_value = ESCAPE;
    }
    else //if no previous person has been caught it will continue to next state
    {
        cout << "In else statement" << endl;
        state_value = Two;
    }
}

void MyRobot::handleStateTurn(double innerLeft_ir) {
    //cout << "Turning robot" << endl;
    if (innerLeft_ir < 500) 
    {
        //cout << "In case 2 if " << innerLeft_ir << endl;
        _left_speed = 3;
        _right_speed = -3;
    } 
    else 
    {
        //cout << "In case 2 else " << innerLeft_ir << endl;
        _left_speed = 0;
        _right_speed = 0;
        person_counter = 1;
        state_value = Three;
    }
}

void MyRobot::handleStateCircle(double perc_right, double front_ir, double innerLeft_ir, double innerRight_ir) {
    cout << "Circling person 1 ..." << endl;
    double desired_ir = 700;
    double adjust = 0;
    double base_speed = 5.0;
    //Re-read compass value here to update condition
    const double *compass_val = _my_compass->getValues(); 
       
    //convert compass bearing vector to angle, in degrees
    saved_degree = convert_bearing_to_degrees(compass_val);   

    if (front_ir > 400 && innerLeft_ir < 700 && wall_detected == 0) {
        cout << "Wall detected in front. Reversing circle direction." << endl;
        _left_speed = 3;
        _right_speed = -3;
        wall_detected = 1;
            
        //Re-read compass value here to update condition
        const double *compass_val = _my_compass->getValues(); 
           
        //convert compass bearing vector to angle, in degrees
        saved_degree = convert_bearing_to_degrees(compass_val);    
        turned = 0;
        return;
    }

    if (wall_detected == 1) 
        {
        if (turned == 0 && angular_difference(current_degree, saved_degree) >= 170.0) {
            turned = 1;
            cout << "Completed turnaround, now circling clockwise." << endl;
        }
        if (turned == 1)
        {
            double errorR = desired_ir - innerRight_ir;
            adjust = errorR * 0.005;
            adjust = max(-1.5, min(1.5, adjust));
            _left_speed = base_speed + adjust;
            _right_speed = base_speed - adjust;
        } else 
        {
            _left_speed = 3;
            _right_speed = -3;
        }
    } 
    else 
    {
       cout << "Circling counter-clockwise" << endl;
        double errorL = desired_ir - innerLeft_ir;
        adjust = errorL * 0.005;
        adjust = max(-1.5, min(1.5, adjust));
        _left_speed = base_speed - adjust;
        _right_speed = base_speed + adjust;
    }

    if (perc_right > 5.0) {
        cout << "Second person detected!" << endl;
        _left_speed = 0;
        _right_speed = 0;
        state_value = Zero;
        wall_detected = 0;
        turned = 0;
    }
}


// Compute odometry based on encoder values
void MyRobot::compute_odometry() {
    float left_wheel_meters = encoder_tics_to_meters(this->_left_wheel_sensor->getValue());
    float right_wheel_meters = encoder_tics_to_meters(this->_right_wheel_sensor->getValue());

    float diff_sl = left_wheel_meters - _sl;
    float diff_sr = right_wheel_meters - _sr;

    _sl = left_wheel_meters;
    _sr = right_wheel_meters;

    _x = _x + ((diff_sr + diff_sl) / 2 * cos(_theta + (diff_sr - diff_sl) / (2 * WHEELS_DISTANCE)));
    _y = _y + ((diff_sr + diff_sl) / 2 * sin(_theta + (diff_sr - diff_sl) / (2 * WHEELS_DISTANCE)));
    _theta = _theta + (diff_sr - diff_sl) / WHEELS_DISTANCE;
}

// Convert encoder tics to meters
float MyRobot::encoder_tics_to_meters(float tics)
 {
    return tics / ENCODER_TICS_PER_RADIAN * WHEEL_RADIUS;
}

// Print robot's current odometry
void MyRobot::print_odometry() 
{
    cout << "x: " << _x << " y: " << _y << " theta: " << _theta << endl;
}

void MyRobot::TSurn() {
    cout << "360 initialized" << endl;

    float prev_angle = convert_bearing_to_degrees(_my_compass->getValues());
    float accumulated_rotation = 0;
    //Setting the speeds to let the robot execute the 360
    _left_speed = -3;
    _right_speed = 3;

    //While loop to keep track of 360 rotation while being executed
    while (accumulated_rotation < 360) {
        _right_wheel_motor->setVelocity(_right_speed);
        _left_wheel_motor->setVelocity(_left_speed);
        step(_time_step);  // Advance simulation

        //Floats to get the current angle and how far we have turned
        float current_angle = convert_bearing_to_degrees(_my_compass->getValues());
        float delta = current_angle - prev_angle;

        //Code to properly implement overflow
        //361 will instead be 1 with this 
        if (delta < -180) delta += 360;
        if (delta > 180) delta -= 360;

        //Using float apsolute to see how far we have actually changed
        accumulated_rotation += fabs(delta);
        prev_angle = current_angle;
        //Optional cout statement for debugging purposes
        //cout << "Accumulated rotation: " << accumulated_rotation << " (current angle: " << current_angle << ")" << endl;
    }

    //Stopping the motors after the 360 is complete 
    _right_wheel_motor->setVelocity(0);
    _left_wheel_motor->setVelocity(0);

    //Output statement to visualize when the robot is done with 360
    cout << "360 complete" << endl;
}




//////////////////////////////////////////////

