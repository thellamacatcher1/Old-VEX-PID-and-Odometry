#pragma region VEXcode Generated Robot Configuration
// Make sure all required headers are included.
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>


#include "vex.h"

using namespace vex;

// Brain should be defined by default
brain Brain;


// START IQ MACROS
#define waitUntil(condition)                                                   \
  do {                                                                         \
    wait(5, msec);                                                             \
  } while (!(condition))

#define repeat(iterations)                                                     \
  for (int iterator = 0; iterator < iterations; iterator++)
// END IQ MACROS


// Robot configuration code.
inertial BrainInertial = inertial();
motor leftwheel = motor(PORT3, true);
motor rightwheel = motor(PORT5, false);
gyro Gyro9 = gyro(PORT9);
pneumatic Pneumatic4 = pneumatic(PORT4);
touchled TouchLED10 = touchled(PORT10);
distance DistanceFront = distance(PORT8);
motor IntakeOuttakeA = motor(PORT1, false);
motor IntakeOuttakeB = motor(PORT2, true);
motor IntakeOuttakeC = motor(PORT6, true);
bumper Bumper12 = bumper(PORT12);
distance DistanceBack = distance(PORT11);
motor Strafing = motor(PORT7, false);

#pragma endregion VEXcode Generated Robot Configuration

// Include the IQ Library
#include "vex.h"

// Allows for easier use of the VEX Library
using namespace vex;

// CALIBRATIONS
void CalibrateWalkStraight();
void CalibrateRotationHeading();
void CalibrateWalkturn();
// FRAMEWORKS
void RotationHeading_clockwise_heading_KP_threshold_Stop(bool clockwise, double targetHeading, double KPFactor = 1, double threshold = 3, bool Stop=true);
void WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(double Distance, bool Forward, double targetHeading, bool detectDistance = false, double maxSpeed = 100 ,double KPFactor=1,double StopDistance=0,bool enableDerivative = false, bool traceDisplacement = true);
void WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(double Distance, bool Forward, double targetHeading, bool detectDistance=false, double maxSpeed=100,double KPFactor=1,double StopDistance=0,bool enableDerivative = false, double initialDisplacement=0,double StrafeKP=1);
void Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(bool Clockwise, bool Forward, double targetHeading, double maxSpeed = 1, double KPFactor = 1, double threshold = 6, bool InwardStrafe=true, double StrafeFactor = 1);
void WalkturnFAST_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor_noDamping(bool Clockwise, bool Forward, double targetHeading, double maxSpeed = 1, double KPFactor = 1, double threshold = 6, bool InwardStrafe=true, double StrafeFactor = 1, bool noDamping=true);
void StopRobot();
void WaitBumper(double waitTime);
void resetWheelPosition_initTravel_initDisplacement(float initialTravel = 0, float initialDisplacement = 0);
void updateWheelPositions(float offAngle, float gyroHeading);
float getWheelTravel(int i);
float max (float A, float B);
float min (float A, float B);
// ANGLE CALCULATION
float RecalculateOffAngleTurn_clockwise_offAngle(bool Clockwise, float offAngle);
float RecalculateOffAngleWalk_offAngle(float offAngle);
float sumOffAngles(bool checkThreshold = false, float threshold = 5);
void resetOffAngles(double initialValue=0);
int ptrMoveUpOffAngles(int currentPtr);
int ptrMoveDownOffAngles(int currentPtr);
// SHARED MOTOR ACTIONS
void SpinIntakeOuttake_Position(double Position);
void ResetIntakeOuttakePosition();
void StopIntakeOuttake();
void Intake();
// DRIVING PLAN
void Zoom1();
void Zoom2();
void Zoom3();
void Initialize();
void InitializeLogging();
// GLOBAL VARIABLE
int Brain_precision = 0, Console_precision = 0; 
float effectCircumference, GearRatio, whiteBrightness, LeftVelocityF, RightVelocityF, LeftVelocityRev, RightVelocityRev, StrafeSecs, StrafeDistance;
float offAngles[20] = {0}; // moving arerage
float wheelPositions[2][3]; //  [0current/1previous][0left/1right/2strafe]
float totalTravel=0, totalDisplacement =0, accumulativeX, accumulativeY; // travel on the target direction, displacement perpendicular to target direction
int ptrOffAngles = 0, arraySize = 5;
bool enableLogging = false;
const double pi=3.14159265358979323846;
int WHcounter=0, WTcounter=0, RHcounter=0, WHDcounter=0;

// CUSTOM EVENTS 
event StrafeLeftDistance = event();
event StrafeLeft = event();
event StrafeRight = event();
event StrafeRightDistance = event();
event zigzag = event();
event zigzag1 = event();
event preDump = event();

// CALIBRATIONS
void CalibrateRotationHeading() {
  enableLogging = true;
  //WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(200.0, true, 180);
  // test clockwise try big angle AND 20 degree angle turn
  resetWheelPosition_initTravel_initDisplacement();
  RotationHeading_clockwise_heading_KP_threshold_Stop(true, 150, 1);
  // test counter clockwise try big angle AND 20 degree angle turn
  //RotationHeading_clockwise_heading_KP_threshold_Stop(false,270);
  StopRobot();
  
  Brain.playSound(siren);
}

void CalibrateWalkStraight() {
  enableLogging = true;
  resetWheelPosition_initTravel_initDisplacement();
  // test walk heading with initial off angle and find the tolerance angle; test walk heading with blocks stuck and causing friction
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(800.0, true, 0, false, 1, 1,0,false,true);
  StopRobot();
  Brain.playSound(siren);

}

void CalibrateWalkturn() {
  enableLogging = true;
  // test walk turn logic, clockwise/counter, forward/reverse walk
  resetWheelPosition_initTravel_initDisplacement();
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(300.0, true, 180, false, 100, 1);
  resetWheelPosition_initTravel_initDisplacement();
  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(false, true, 270, 100, 1, 8, false, 50);
 // WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(800.0, true, 225, false, 1, 1, 0, true, true);
    //full load kp = 1.5
    //empty bot kp = 1

  StopRobot();
  // test walkheading -> walkturn -> walkheading to make sure the final walk heading is stable 
  Brain.playSound(siren);

}

// FRAMEWORKS
void RotationHeading_clockwise_heading_KP_threshold_Stop(bool clockwise, double targetHeading, double KPFactor, double threshold, bool Stop) {
    float offAngle = 0;
    resetOffAngles();
    arraySize = 5;
    float sumOffAngle = 0; 
    float angleChange = 0;
    float gyroHeading;

    //data logging
    FILE *AutoData;
    if (enableLogging){
      AutoData = fopen("RotationHeading.txt","a");
      RHcounter ++;
      fprintf(AutoData, "\n\n\n%d ,%d, %d, %11.6f \n", RHcounter, RHcounter, RHcounter, Brain.Timer.value());
      fprintf(AutoData, "       Time,targetAngle,  GyroAngle,   offAngle,sumOffAngle,  control P,  control I,      off_0,      off_1,      off_2,      off_3,      off_4,      off_5,      off_6,      off_7,      off_8,      off_9,CurrLeftPos,CurrRighPos,CurrStraPos,PrevLeftPos,PrevRighPos,PrevStraPos,TotalTravel,TotalDispla,      accuX,      accuY\n");
    }
    auto fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,\n";

   if (clockwise) {
    // offAngle is negative and increasing when target is on the clockwise side
      leftwheel.spin(forward);
      rightwheel.spin(reverse);
      gyroHeading = Gyro9.heading();
      offAngle = targetHeading - gyroHeading;
      offAngle = RecalculateOffAngleTurn_clockwise_offAngle(true, offAngle);
      updateWheelPositions(offAngle, gyroHeading);
      while (offAngle < -threshold) {
        // integral control term starts at 20 degree to aid push over small angle
        if(offAngle > -20)
        {
          offAngles[ptrOffAngles] = offAngle;
          sumOffAngle = sumOffAngles();          
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }
        //proportional + integral control
        leftwheel.setVelocity(((offAngle * -0.6 * KPFactor + sumOffAngle * -0.18) ), percent);
        rightwheel.setVelocity(((offAngle * 0.6* KPFactor + sumOffAngle * 0.18)), percent);
        if (enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offAngle*0.65*KPFactor,sumOffAngle*0.15,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec); // runs every 20 ms
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(true, offAngle);
        updateWheelPositions(offAngle, gyroHeading);
      }

      // this is to stop rotation by derivative control
      angleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
      // angleChange is positive and reduce, push the robot counter clockwise to stop it.  
      // stop when rotation reverse
      if (enableLogging){
        fprintf(AutoData, "Stopping\n");
        fprintf(AutoData, "       Time,targetAngle,  GyroAngle,   offAngle,sumOffAngle,angleChange,control Val,      off_0,      off_1,      off_2,      off_3,      off_4,      off_5,      off_6,      off_7,      off_8,      off_9,CurrLeftPos,CurrRighPos,CurrStraPos,PrevLeftPos,PrevRighPos,PrevStraPos,TotalTravel,TotalDispla,      accuX,      accuY\n");
      }
      fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,\n";

      while (angleChange > 0.2) { 
        leftwheel.setVelocity((angleChange * -200 ), percent);
        rightwheel.setVelocity((angleChange * 200 ), percent);
        if (enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,angleChange,angleChange*200,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        // differential control term
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        offAngles[ptrOffAngles] = offAngle;
        angleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
        ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
      }
    }
    else {
    // counter clockwise
      leftwheel.spin(reverse);
      rightwheel.spin(forward);
      // offAngle is positive and reducing when target is on the counter clockwise side
      gyroHeading = Gyro9.heading();
      offAngle = targetHeading - gyroHeading;
      offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
      updateWheelPositions(offAngle,gyroHeading);
       // prepare for integral control 
      while (offAngle > threshold) {
        // integral control term
        if(offAngle < 20){
          offAngles[ptrOffAngles] = offAngle;
          sumOffAngle = sumOffAngles();          
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }     
        leftwheel.setVelocity((offAngle * -0.6 * KPFactor + sumOffAngle * -0.18), percent);
        rightwheel.setVelocity((offAngle * 0.6 * KPFactor + sumOffAngle * 0.18), percent);
        if (enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offAngle*0.65*KPFactor,sumOffAngle*0.15,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
      }

      // stop robot by derivative control
      angleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
      if (enableLogging){
        fprintf(AutoData, "Stopping\n");
        fprintf(AutoData, "       Time,targetAngle,  GyroAngle,   offAngle,sumOffAngle,angleChange,control Val,      off_0,      off_1,      off_2,      off_3,      off_4,      off_5,      off_6,      off_7,      off_8,      off_9,CurrLeftPos,CurrRighPos,CurrStraPos,PrevLeftPos,PrevRighPos,PrevStraPos,TotalTravel,TotalDispla,      accuX,      accuY\n");
      }
      fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,\n";

      // angleChange is negative and increase, push the robot clockwise to stop it.  
      // stop when rotation reverse
      while (angleChange <= -0.2) {
        leftwheel.setVelocity((angleChange * -200 ), percent);
        rightwheel.setVelocity((angleChange * 200 ), percent);
        if (enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,angleChange,angleChange*100,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        // differential control term
        angleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
        offAngles[ptrOffAngles] = offAngle;
        ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
      }
    }

    if(Stop){
      leftwheel.setStopping(hold);
      rightwheel.setStopping(hold);
      leftwheel.stop();
      rightwheel.stop();
    }

    if (enableLogging) fclose(AutoData);

}

void WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(double Distance, bool Forward, double targetHeading, 
    bool detectDistance, double maxSpeed, double KPFactor, double StopDistance, bool enableDerivative, bool traceDisplacement) {
  // detectDistance: stop at line black; speedRatio: 0 - 1, Slow speed only for forward moving
  float RightVelocity, LeftVelocity;
  float currentSpeed;
  float offAngle = 0;
  float gyroHeading = Gyro9.heading();
  float offAnglePrevious = targetHeading - gyroHeading;
  offAnglePrevious = RecalculateOffAngleWalk_offAngle(offAnglePrevious);
  arraySize = 10;
  resetOffAngles();
  float sumOffAngle = 0; 
  float angleChange = 0;
  float angleChangePrevious = 0;
  int bumperCounter = 0;
  int distanceCounter = 0; 
  //data logging
  FILE *AutoData;
  if(enableLogging){
    AutoData = fopen("WalkHeading.txt","a");
    WHcounter ++;
    fprintf(AutoData, "\n\n\n%d ,%d, %d, %11.6f \n", WHcounter, WHcounter, WHcounter, Brain.Timer.value());
    fprintf(AutoData, "       Time,targetAngle,  GyroAngle,   offAngle,sumOffAngle,angleChange,  control P,  control  I, control D,      off_0,      off_1,      off_2,      off_3,      off_4,      off_5,      off_6,      off_7,      off_8,      off_9,CurrLeftPos,CurrRighPos,CurrStraPos,PrevLeftPos,PrevRighPos,PrevStraPos,TotalTravel,TotalDispla,      accuX,      accuY\n");
  }
  auto fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,\n";
  // DISABLE DERIVATIVE TERM the model is too complex to converge!! 4/15. Use derivative at the end of walkturn 
  enableDerivative = false;

  if (Forward) {
    LeftVelocity = LeftVelocityF ;
    RightVelocity = RightVelocityF ;
    leftwheel.setVelocity(LeftVelocity, percent);
    rightwheel.setVelocity(RightVelocity, percent);
    leftwheel.spin(forward);
    rightwheel.spin(forward);
    updateWheelPositions(offAnglePrevious,gyroHeading);

    while (!(Distance < totalTravel || distanceCounter > 2)) {
      gyroHeading = Gyro9.heading();
      offAngle = targetHeading - gyroHeading;
      offAngle = RecalculateOffAngleWalk_offAngle(offAngle);
      //build in maximum speed
      currentSpeed = (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
      LeftVelocity = LeftVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
      RightVelocity = RightVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;

      //when angleChange is positive, the robot is moving to counter clociwise direction, we need to push clockwise to dampen it. 
      //derivative term only use at the begining of the walk to compensate the walk turn effect. 
      if(enableDerivative){
        angleChangePrevious = angleChange; // use angleChange and angleChangePrevious to determine if the rotation of the robot is reversed and stop derivative term  
        if(offAnglePrevious == 0){
          angleChange = 1;      
        } else {
          angleChange = offAngle - offAnglePrevious;
        }
        offAnglePrevious = offAngle;

        if (angleChange * angleChangePrevious < 0)
          enableDerivative = false;
      } else{
        angleChange = 0;
      }

      // offAngle is negative when target is on the clockwise side
      offAngles[ptrOffAngles] = offAngle;
      ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
      
      // integral term only used when the past 20 off angles are within 8 degrees. which means stable driving. 
      sumOffAngle = sumOffAngles(true, 8);  
      // prevent integral term overpush, set integral term to zero when the offAngle sign changes 
      if ((offAngle*sumOffAngle) <0){
        sumOffAngle = 0;    
      }
      sumOffAngle=0;
      
      if (detectDistance){
        if(DistanceFront.isObjectDetected()&(DistanceFront.objectDistance(mm)< StopDistance)){
          distanceCounter ++;
        }
      }

      // trace displacement only when derivative term are done to reduce complexity 
      if (traceDisplacement && !enableDerivative){
        if(offAngle<10 && offAngle>-10 && (totalDisplacement>10 || totalDisplacement<-10)){
          // adjust only when the target is off by 10mm
          Strafing.spin(forward);
          if (totalDisplacement > 10) {
            // totalDisplacement positive move left
            //Strafing.setVelocity(-  max(totalDisplacement * 2,70)  * KPFactor,percent);
            Strafing.setVelocity(min(-LeftVelocityF*(100-5*abs(offAngle))/100,0),percent);
          } else if (totalDisplacement < -10 ) {      
            // totalDisplacement negative, move right
            //Strafing.setVelocity(+ max(totalDisplacement * 2, 70) * KPFactor,percent);
            Strafing.setVelocity(max(LeftVelocityF*(100-5*abs(offAngle))/100,0),percent);
          }
        }
        else {
          Strafing.setStopping(brake);
          Strafing.stop();
        }
      }
     
      if (offAngle > 25.0) {
        Strafing.stop();
        RotationHeading_clockwise_heading_KP_threshold_Stop(false, targetHeading,KPFactor*1.5,5, false);
        leftwheel.setVelocity(LeftVelocity, percent);
        rightwheel.setVelocity(RightVelocity, percent);
        arraySize = 10;        
        resetOffAngles();
      } else if (offAngle < -25.0) {
        Strafing.stop();
        RotationHeading_clockwise_heading_KP_threshold_Stop(true, targetHeading,KPFactor*1.5,5, false);
        leftwheel.setVelocity(LeftVelocity, percent);
        rightwheel.setVelocity(RightVelocity, percent);
        arraySize = 10;
        resetOffAngles();
      } else if (offAngle > 1.0) {
        // move counter clockwise
        leftwheel.setVelocity((LeftVelocity * (1.0 - offAngle * 0.055*KPFactor*(1-currentSpeed*0.005)  - sumOffAngle* 0.005 - angleChange * 0.2)), percent);
        rightwheel.setVelocity(RightVelocity, percent);
      } else if (-1.0 > offAngle) {      
        // move clockwise
        rightwheel.setVelocity((RightVelocity * (1.0 + offAngle * 0.055*KPFactor*(1-currentSpeed*0.005) + sumOffAngle* 0.005 - angleChange * 0.2)), percent);
        leftwheel.setVelocity(LeftVelocity, percent);
      } else {
        rightwheel.setVelocity(RightVelocity, percent);
        leftwheel.setVelocity(LeftVelocity, percent);
      }

      if(enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,angleChange, offAngle * 0.06*KPFactor ,sumOffAngle* 0.016,angleChange * 0.2,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
      if(enableDerivative)
        wait(60,msec);
      else
        wait(60, msec);

      updateWheelPositions(offAngle, gyroHeading);
  
    }

  }
  else {
    //reverse
    LeftVelocity = LeftVelocityRev * maxSpeed;
    RightVelocity = RightVelocityRev * maxSpeed;
    leftwheel.setVelocity((-1.0 * LeftVelocity), percent);
    rightwheel.setVelocity((-1.0 * RightVelocity), percent);
    leftwheel.spin(forward);
    rightwheel.spin(forward);
    updateWheelPositions(offAnglePrevious,gyroHeading);

    while (!(Distance > totalTravel || (bumperCounter > 5.0 || distanceCounter > 2.0))) {
      // offAngle is negative when target is on the clockwise side
      gyroHeading = Gyro9.heading();
      offAngle = targetHeading - gyroHeading;
      offAngle = RecalculateOffAngleWalk_offAngle(offAngle);
      //build in maximum speed
      currentSpeed = (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
      LeftVelocity = LeftVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed+currentSpeed)/maxSpeed))/100;
      RightVelocity = RightVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed+currentSpeed)/maxSpeed))/100;


      if(enableDerivative){
        angleChangePrevious = angleChange;
          angleChange = offAngle - offAnglePrevious;
        offAnglePrevious = offAngle;
        if ((angleChange >0 && angleChangePrevious < 0) ||(angleChange<0 && angleChangePrevious>0))
          enableDerivative = false;
      } else{
        angleChange = 0;
      }

      // offAngle is negative when target is on the clockwise side
      offAngles[ptrOffAngles] = offAngle;

      ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
      // integral term only used when the past 20 off angles are within 5 degrees. which means stable driving. 
      sumOffAngle = sumOffAngles(true);      
      // prevent integral term overpush, set integral term to zero when the offAngle sign changes 
      if (offAngle * sumOffAngle <0)
        sumOffAngle = 0;    
      // disable integral term
      sumOffAngle=0;

      //check if distance is less than 100 this is only used in zoom3
      if (detectDistance){
        if(DistanceBack.isObjectDetected()&(DistanceBack.objectDistance(mm)<StopDistance)){
          distanceCounter ++;
        }
      }
      //bumper check
      {
        if(Bumper12.pressing()){
          bumperCounter = bumperCounter+1;
        }
      }

      // trace displacement only when derivative term are done to reduce complexity 
      if (traceDisplacement && !enableDerivative){
        if(offAngle<10 && offAngle>-10 && (totalDisplacement>10 || totalDisplacement<-10)){
          // adjust only when the target is off by 10mm
          Strafing.spin(forward);
          if (totalDisplacement > 10) {
            // totalDisplacement positive move left
            //Strafing.setVelocity(-  max(totalDisplacement * 2,70)  * KPFactor,percent);
            Strafing.setVelocity(min(-LeftVelocityF*(100-5*abs(offAngle))/100,0),percent);
          } else if (totalDisplacement < -10 ) {      
            // totalDisplacement negative, move right
            //Strafing.setVelocity(+ max(totalDisplacement * 2, 70) * KPFactor,percent);
            Strafing.setVelocity(max(LeftVelocityF*(100-5*abs(offAngle))/100,0),percent);
          }
        }
        else {
          Strafing.setStopping(brake);
          Strafing.stop();
        }
      }

      if (offAngle > 25.0) {
        RotationHeading_clockwise_heading_KP_threshold_Stop(false, targetHeading,KPFactor*1.5,5,false);
        leftwheel.setVelocity((-1.0 * LeftVelocity), percent);
        rightwheel.setVelocity((-1.0 * RightVelocity), percent);
        arraySize = 10;        
        resetOffAngles();
      } else if (offAngle < -25.0) {
        RotationHeading_clockwise_heading_KP_threshold_Stop(true, targetHeading,KPFactor*1.5,5, false);
        leftwheel.setVelocity((-1.0 * LeftVelocity), percent);
        rightwheel.setVelocity((-1.0 * RightVelocity), percent);
        arraySize = 10;        
        resetOffAngles();
      } else if (offAngle > 1.0) {
        // Reverse counter clockwise
        rightwheel.setVelocity(((-1.0 * RightVelocity) * (1.0 - offAngle * 0.055*KPFactor*(1+currentSpeed*0.005) - sumOffAngle* 0.005 - angleChange * 0.16)), percent);
        leftwheel.setVelocity((-1.0 * LeftVelocity), percent);
      } else if (-1.0 > offAngle) {
        // Reverse clockwise
        leftwheel.setVelocity(((-1.0 * LeftVelocity) * (1.0 + offAngle * 0.055*KPFactor*(1+currentSpeed*0.005) + sumOffAngle* 0.005 - angleChange * 0.16)), percent);
        rightwheel.setVelocity((-1.0 * RightVelocity), percent);
      } else {
        leftwheel.setVelocity((-1.0 * LeftVelocity), percent);
        rightwheel.setVelocity((-1.0 * RightVelocity), percent);
      }
      if(enableLogging)  fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,angleChange, offAngle * 0.05*KPFactor ,sumOffAngle* 0.016,angleChange * 0.15,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);

      wait(60, msec);
      updateWheelPositions(offAngle, gyroHeading);

    }
  }
  if(enableLogging) fclose(AutoData);
}

// this is used for walk straight with long drifting. No angle adjustment while long drift.
void WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(double Distance, bool Forward, double targetHeading, 
    bool detectDistance, double maxSpeed, double KPFactor, double StopDistance, bool enableDerivative, double targetDisplacement, double StrafeKP) {
  // detectDistance: stop at line black; speedRatio: 0 - 1, Slow speed only for forward moving
  float RightVelocity, LeftVelocity;
  float currentSpeed;
  float gyroHeading = Gyro9.heading();
  float offAngle = targetHeading - gyroHeading;
  offAngle = RecalculateOffAngleWalk_offAngle(offAngle);
  arraySize = 10;
  resetOffAngles();
  float sumOffAngle = 0; 
  float angleChange = 0;
//  float angleChangePrevious = 0;
  int bumperCounter = 0;
  int distanceCounter = 0; 
  int stage = 1; // stage 1, initial drift, no error angle adjustment; stage 2, stop drift, reverse drift power, starg angle adjustment; stage 3, back to normal
  bool forwardDrift;
  float driftRate = 0;

  //data logging
  FILE *AutoData;
  if(enableLogging){
    AutoData = fopen("WalkHeadingDrift.txt","a");
    WHDcounter ++;
    fprintf(AutoData, "\n\n\n%d ,%d, %d, %11.6f \n", WHDcounter, WHDcounter, WHDcounter, Brain.Timer.value());
    fprintf(AutoData, "       Time,targetAngle,  GyroAngle,   offAngle,sumOffAngle,angleChange,  control P,  control  I, control D,      off_0,      off_1,      off_2,      off_3,      off_4,      off_5,      off_6,      off_7,      off_8,      off_9,CurrLeftPos,CurrRighPos,CurrStraPos,PrevLeftPos,PrevRighPos,PrevStraPos,TotalTravel,TotalDispla,      accuX,      accuY\n");
  }
  auto fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f ,%11.6f,%11.6f,%11.6f,%11.6f,\n";
  // DISABLE DERIVATIVE TERM the model is too complex to converge!! 4/15. Use derivative at the end of walkturn 
  enableDerivative = false;

  if (targetDisplacement > totalDisplacement ) {
    // totalDisplacement positive move left
    Strafing.setVelocity(100* KPFactor,percent);
    Strafing.spin(forward);
    forwardDrift = true;
  } else {      
    // totalDisplacement negative, move right
    Strafing.setVelocity(-100 * KPFactor,percent);
    Strafing.spin(forward);
    forwardDrift = false;
  }

  if (Forward) {
    LeftVelocity = LeftVelocityF ;
    RightVelocity = RightVelocityF ;
    leftwheel.setVelocity(LeftVelocity, percent);
    rightwheel.setVelocity(RightVelocity, percent);
    leftwheel.spin(forward);
    rightwheel.spin(forward);
    updateWheelPositions(offAngle,gyroHeading);

    while (!(Distance < totalTravel || distanceCounter > 2)) {
      gyroHeading = Gyro9.heading();
      offAngle = targetHeading - gyroHeading;
      offAngle = RecalculateOffAngleWalk_offAngle(offAngle);
      //build in maximum speed
      currentSpeed = (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
      LeftVelocity = LeftVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
      RightVelocity = RightVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;

/*      //when angleChange is positive, the robot is moving to counter clociwise direction, we need to push clockwise to dampen it. 
      //derivative term only use at the begining of the walk to compensate the walk turn effect. 
      if(enableDerivative){
        angleChangePrevious = angleChange; // use angleChange and angleChangePrevious to determine if the rotation of the robot is reversed and stop derivative term  
        if(offAnglePrevious == 0){
          angleChange = 1;      
        } else {
          angleChange = offAngle - offAnglePrevious;
        }
        offAnglePrevious = offAngle;

        if (angleChange * angleChangePrevious < 0)
          enableDerivative = false;
      } else{
        angleChange = 0;
      }

      // offAngle is negative when target is on the clockwise side
      offAngles[ptrOffAngles] = offAngle;
      ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
      
      // integral term only used when the past 20 off angles are within 8 degrees. which means stable driving. 
      sumOffAngle = sumOffAngles(true, 8);  
      // prevent integral term overpush, set integral term to zero when the offAngle sign changes 
      if ((offAngle*sumOffAngle) <0){
        sumOffAngle = 0;    
      }
      //disable integral
      sumOffAngle=0;
*/      
      if (detectDistance){
        if(DistanceFront.isObjectDetected()&(DistanceFront.objectDistance(mm)< StopDistance)){
          distanceCounter ++;
        }
      }

      if(stage == 1){
        // stage 1, initial drift only. Left right wheel is controled by maximum speed value.
        rightwheel.setVelocity(RightVelocity, percent);
        leftwheel.setVelocity(LeftVelocity, percent);
        if(forwardDrift && (targetDisplacement - totalDisplacement) < 30 ){ // target is on the right. Start damping at 30mm
          stage = 2;
        }
        else if ((!forwardDrift) && (totalDisplacement - targetDisplacement) < 30){ // target is on the left.
          stage = 2;
        }
        else if(abs(targetDisplacement - totalDisplacement) < 70){
          if (targetDisplacement - totalDisplacement > 0 ) {
            Strafing.setVelocity((targetDisplacement - totalDisplacement+10)* KPFactor*StrafeKP,percent);
          } else {      
            Strafing.setVelocity(((targetDisplacement - totalDisplacement-10)) * KPFactor*StrafeKP,percent);
          }
        }
      }
      else if (stage == 2){
        // stage 2, start damping, push to opposite direction
        if(stage ==2){
          driftRate = getWheelTravel(2);
          if(forwardDrift && driftRate>1){
            Strafing.setVelocity(-driftRate*10*StrafeKP,percent);
          }
          else if((!forwardDrift) && driftRate<-1){
            Strafing.setVelocity(driftRate*10*StrafeKP,percent);
          } 
          else{     // stop damping  when drift rate lower than 1mm
            stage =3;
            Strafing.stop();
          } 
        }
        // stage = 2, check every 20ms kp rate is lower 
          if (offAngle > 1.0) {
            // move counter clockwise
            leftwheel.setVelocity((LeftVelocity * (1.0 - offAngle * 0.055*(1-currentSpeed*0.005)*KPFactor/3  - sumOffAngle* 0.005 - angleChange * 0.2)), percent);
            rightwheel.setVelocity(RightVelocity, percent);
          } else if (-1.0 > offAngle) {      
            // move clockwise
            rightwheel.setVelocity((RightVelocity * (1.0 + offAngle * 0.055*(1-currentSpeed*0.005)*KPFactor/3 + sumOffAngle* 0.005 - angleChange * 0.2)), percent);
            leftwheel.setVelocity(LeftVelocity, percent);
          } else {
            rightwheel.setVelocity(RightVelocity, percent);
            leftwheel.setVelocity(LeftVelocity, percent);
        }
      }  
      else { // stage = 3
        // stage = 2, 3, control angle 
        if (offAngle > 25.0) {
            Strafing.stop();
            RotationHeading_clockwise_heading_KP_threshold_Stop(false, targetHeading,KPFactor*1.5,5, false);
            leftwheel.setVelocity(LeftVelocity, percent);
            rightwheel.setVelocity(RightVelocity, percent);
            arraySize = 10;        
            resetOffAngles();
          } else if (offAngle < -25.0) {
            Strafing.stop();
            RotationHeading_clockwise_heading_KP_threshold_Stop(true, targetHeading,KPFactor*1.5,5, false);
            leftwheel.setVelocity(LeftVelocity, percent);
            rightwheel.setVelocity(RightVelocity, percent);
            arraySize = 10;
            resetOffAngles();
          } else if (offAngle > 1.0) {
            // move counter clockwise
            leftwheel.setVelocity((LeftVelocity * (1.0 - offAngle * 0.055*(1-currentSpeed*0.005)*KPFactor  - sumOffAngle* 0.005 - angleChange * 0.2)), percent);
            rightwheel.setVelocity(RightVelocity, percent);
          } else if (-1.0 > offAngle) {      
            // move clockwise
            rightwheel.setVelocity((RightVelocity * (1.0 + offAngle * 0.055*(1-currentSpeed*0.005)*KPFactor + sumOffAngle* 0.005 - angleChange * 0.2)), percent);
            leftwheel.setVelocity(LeftVelocity, percent);
          } else {
            rightwheel.setVelocity(RightVelocity, percent);
            leftwheel.setVelocity(LeftVelocity, percent);
        }
      }
 
      if(enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,angleChange, offAngle * 0.06*KPFactor ,sumOffAngle* 0.016,angleChange * 0.2,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
      if(stage == 1 or stage == 2)
        wait(20,msec);
      else
        wait(60, msec);
      updateWheelPositions(offAngle,gyroHeading);

    }
  }
  else {
    //reverse
    LeftVelocity = LeftVelocityRev ;
    RightVelocity = RightVelocityRev ;
    leftwheel.setVelocity(-LeftVelocity, percent);
    rightwheel.setVelocity(-RightVelocity, percent);
    leftwheel.spin(forward);
    rightwheel.spin(forward);
    updateWheelPositions(offAngle,gyroHeading);

    while (!(Distance > totalTravel || (bumperCounter > 5.0 || distanceCounter > 2.0))) {
      // offAngle is negative when target is on the clockwise side
      gyroHeading = Gyro9.heading();
      offAngle = targetHeading - gyroHeading;
      offAngle = RecalculateOffAngleWalk_offAngle(offAngle);

      //build in maximum speed
      currentSpeed = (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
      LeftVelocity = LeftVelocityRev * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
      RightVelocity = RightVelocityRev * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;

 /*     if(enableDerivative){
        angleChangePrevious = angleChange;
          angleChange = offAngle - offAnglePrevious;
        offAnglePrevious = offAngle;
        if ((angleChange >0 && angleChangePrevious < 0) ||(angleChange<0 && angleChangePrevious>0))
          enableDerivative = false;
      } else{
        angleChange = 0;
      }

      // offAngle is negative when target is on the clockwise side
      offAngles[ptrOffAngles] = offAngle;
      ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);

      // integral term only used when the past 20 off angles are within 5 degrees. which means stable driving. 
      sumOffAngle = sumOffAngles(true);      
      // prevent integral term overpush, set integral term to zero when the offAngle sign changes 
      if (offAngle * sumOffAngle <0)
        sumOffAngle = 0;   

      // disable integral
      sumOffAngle=0; 
*/
      //check if distance is less than 100 this is only used in zoom3
      if (detectDistance){
        if(DistanceBack.isObjectDetected()&(DistanceBack.objectDistance(mm)<StopDistance)){
          distanceCounter ++;
        }
      }

      //bumper check
      {
        if(Bumper12.pressing()){
          bumperCounter = bumperCounter+1;
        }
      }

      if(stage == 1){
        // stage 1, initial drift only. Left right wheel is controled by maximum speed value.
        rightwheel.setVelocity(-RightVelocity, percent);
        leftwheel.setVelocity(-LeftVelocity, percent);
        if(forwardDrift && (targetDisplacement - totalDisplacement) < 30 ){ // target is on the right. Start damping at 30mm
          stage = 2;
        }
        else if ((!forwardDrift) && (totalDisplacement - targetDisplacement) < 30){ // target is on the left.
          stage = 2;
        }
        else if(abs(targetDisplacement - totalDisplacement) < 70){
          if (targetDisplacement - totalDisplacement > 0 ) {
            Strafing.setVelocity((targetDisplacement - totalDisplacement+10)* KPFactor*StrafeKP,percent);
          } else {      
            Strafing.setVelocity(((targetDisplacement - totalDisplacement-10)) * KPFactor*StrafeKP,percent);
          }
        }
      }
      else if (stage == 2){
        // stage 2, start damping, push to opposite direction
        if(stage ==2){
          driftRate = getWheelTravel(2);
          if(forwardDrift && driftRate>1){
            Strafing.setVelocity(-driftRate*10*StrafeKP,percent);
          }
          else if((!forwardDrift) && driftRate<-1){
            Strafing.setVelocity(driftRate*10*StrafeKP,percent);
          } 
          else{     // stop damping  when drift rate lower than 1mm
            stage =3;
            Strafing.stop();
          } 
        }
        // stage = 2, check every 20ms kp rate is lower 
        if (offAngle > 1.0) {
          // Reverse counter clockwise
          rightwheel.setVelocity((-RightVelocity * (1.0 - offAngle * 0.055*KPFactor - sumOffAngle* 0.016 - angleChange * 0.16)), percent);
          leftwheel.setVelocity(-LeftVelocity, percent);
        } else if (-1.0 > offAngle) {
          // Reverse clockwise
          leftwheel.setVelocity((-LeftVelocity * (1.0 + offAngle * 0.055*KPFactor + sumOffAngle* 0.016 - angleChange * 0.16)), percent);
          rightwheel.setVelocity(-RightVelocity, percent);
        } else {
          leftwheel.setVelocity(-LeftVelocity, percent);
          rightwheel.setVelocity(-RightVelocity, percent);
        }
      }
      else {
        // Stage 3
       if (offAngle > 25.0) {
          RotationHeading_clockwise_heading_KP_threshold_Stop(false, targetHeading,KPFactor*1.5,5,false);
          leftwheel.setVelocity((-1.0 * LeftVelocity), percent);
          rightwheel.setVelocity((-1.0 * RightVelocity), percent);
          arraySize = 10;        
          resetOffAngles();
        } else if (offAngle < -25.0) {
          RotationHeading_clockwise_heading_KP_threshold_Stop(true, targetHeading,KPFactor*1.5,5, false);
          leftwheel.setVelocity((-1.0 * LeftVelocity), percent);
          rightwheel.setVelocity((-1.0 * RightVelocity), percent);
          arraySize = 10;        
          resetOffAngles();
        } else if (offAngle > 1.0) {
          // Reverse counter clockwise
          rightwheel.setVelocity(((-1.0 * RightVelocity) * (1.0 - offAngle * 0.055*KPFactor - sumOffAngle* 0.016 - angleChange * 0.16)), percent);
          leftwheel.setVelocity((-1.0 * LeftVelocity), percent);
        } else if (-1.0 > offAngle) {
          // Reverse clockwise
          leftwheel.setVelocity(((-1.0 * LeftVelocity) * (1.0 + offAngle * 0.055*KPFactor + sumOffAngle* 0.016 - angleChange * 0.16)), percent);
          rightwheel.setVelocity((-1.0 * RightVelocity), percent);
        } else {
          leftwheel.setVelocity((-1.0 * LeftVelocity), percent);
          rightwheel.setVelocity((-1.0 * RightVelocity), percent);
        }
      }
      if(enableLogging)  fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,angleChange, offAngle * 0.05*KPFactor ,sumOffAngle* 0.016,angleChange * 0.15,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
      if(stage == 1 or stage == 2)
        wait(20,msec);
      else
        wait(60, msec);
      updateWheelPositions(offAngle,gyroHeading);

    }
  }

  if(enableLogging) fclose(AutoData);
}


void Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(bool Clockwise, bool Forward, double targetHeading, double maxSpeed, 
    double KPFactor, double threshold, bool InwardStrafe, double StrafeFactor) {
  // slows one side down but deosn't make it go negative,slowed down side gets faster as it apporaches target angle
  // Always call walk heading before call walk turn
  //data logging
  FILE *AutoData ;
  if(enableLogging){
    AutoData = fopen("WalkTurn.txt","a");
    WTcounter ++;
    fprintf(AutoData, "\n\n\n%d ,%d, %d, %11.6f \n", WTcounter, WTcounter, WTcounter, Brain.Timer.value());
    fprintf(AutoData, "       Time,targetAngle,  GyroAngle,   offAngle,sumOffAngle,  control P,  control  I,      off_0,      off_1,      off_2,      off_3,      off_4,      off_5,      off_6,      off_7,      off_8,      off_9,CurrLeftPos,CurrRighPos,CurrStraPos,PrevLeftPos,PrevRighPos,PrevStraPos,TotalTravel,TotalDispla,      accuX,      accuY\n");
  }
  auto fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f ,%11.6f,%11.6f,\n";

  int bumperCounter = 0;
  float LeftVelocity,RightVelocity, currentSpeed;
  float gyroHeading = Gyro9.heading();
  float offAngle = targetHeading - gyroHeading;
  float offangleChange;
  offAngle = RecalculateOffAngleTurn_clockwise_offAngle(Clockwise, offAngle);
  resetOffAngles();
  arraySize = 5;
  float sumOffAngle = 0; 
  if (Forward) {
    LeftVelocity = LeftVelocityF ;
    RightVelocity = RightVelocityF ;
    if (Clockwise) {
      //forward clockwise, off angle is neg and getting bigger when getting closer
      leftwheel.setVelocity(LeftVelocity, percent);
      updateWheelPositions(offAngle,gyroHeading);
      if (InwardStrafe)
        Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      else
        Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      Strafing.spin(forward);

      while (offAngle < -threshold) {
      // integral control
        if(offAngle < 20)  {
          offAngles[ptrOffAngles] = offAngle;
          sumOffAngle = sumOffAngles();          
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }     
        rightwheel.setVelocity(RightVelocity * (1.0 + offAngle * 0.013 * KPFactor + sumOffAngle * 0.0013), percent);
        if (InwardStrafe)
          Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        else
          Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        if(enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offAngle * 0.02,sumOffAngle * 0.002,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(true, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        //build in maximum speed
        currentSpeed = (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
        LeftVelocity = LeftVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
        RightVelocity = RightVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;

      }
    }
    else {
      //walk forward counter clockwise, offangle is pos and getting smaller 
      rightwheel.setVelocity(RightVelocity, percent);
      if (InwardStrafe)
        Strafing.setVelocity(-100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      else 
        Strafing.setVelocity(100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      Strafing.spin(forward);
      while (offAngle > threshold) {
      // off angle is pos and getting smaller
      // integral control
        if(offAngle < 20)  {
          offAngles[ptrOffAngles] = offAngle;
          sumOffAngle = sumOffAngles();          
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }     
        leftwheel.setVelocity(LeftVelocity * (1.0 - offAngle * 0.017 * KPFactor - sumOffAngle * 0.0026), percent);
        if (InwardStrafe)
          Strafing.setVelocity(-100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        else 
          Strafing.setVelocity(100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        if(enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offAngle * 0.02,sumOffAngle * 0.004,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        //build in maximum speed
        currentSpeed = (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
        LeftVelocity = LeftVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
        RightVelocity = RightVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
      }
    }
  }
  else {
    // walk reverse 
    LeftVelocity = LeftVelocityRev ;
    RightVelocity = RightVelocityRev ;
    if (Clockwise) {
      // off angle is neg and getting bigger when getting closer
      rightwheel.setVelocity((-1.0 * RightVelocity), percent);
      if (InwardStrafe)
        Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      else
        Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      Strafing.spin(forward);      
      while (bumperCounter < 5.0 && offAngle < -threshold) {
        // integral control
        if(offAngle < 20)  {
          offAngles[ptrOffAngles] = offAngle;
          sumOffAngle = sumOffAngles();          
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }     
        leftwheel.setVelocity((-1.0 * LeftVelocity) * (1.0 + offAngle * 0.02 * KPFactor + sumOffAngle * 0.002), percent);
        if (InwardStrafe)
          Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        else
          Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        if(enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offAngle * 0.02,sumOffAngle * 0.004,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(true, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        //build in maximum speed
        currentSpeed = - (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
        LeftVelocity = LeftVelocityRev * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
        RightVelocity = RightVelocityRev * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
      }
    }
    else {
      //walk reverse counter clockwise, offAngle is pos and getting small
      leftwheel.setVelocity((-1.0 * LeftVelocity), percent);
      if (InwardStrafe)
        Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      else
        Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      Strafing.spin(forward);         
      while (bumperCounter < 5.0 && offAngle > threshold) {
      // Off angle is pos and getting smaller
      // integral control
        if(offAngle < 20)  {
          offAngles[ptrOffAngles] = offAngle;
          sumOffAngle = sumOffAngles();          
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }     
        rightwheel.setVelocity(- RightVelocity * (1.0 - offAngle * 0.02 * KPFactor - sumOffAngle * 0.002), percent);
        if (InwardStrafe)
          Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        else
          Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        if(enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offAngle * 0.02,sumOffAngle * 0.002,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        //build in maximum speed
        currentSpeed = - (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
        LeftVelocity = LeftVelocityRev * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
        RightVelocity = RightVelocityRev * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
      }
    }
  }
  Strafing.stop();

// this is derivative term to stop turning copy from rotation heading.

  if(Clockwise){
      // this is to stop rotation by derivative control 
      // Forward clockwise momentum, offAngle is negative and increasing, offAngleChange is positive reducing, Push -L & +R .  
      // Reverse clockwise momentum, offAngle is negative and increasing, offAngleChange is positive, Push -L & +R .  
      // stop when rotation reverse
      offangleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
      if (enableLogging){
        fprintf(AutoData, "Stopping\n");
        fprintf(AutoData, "       Time,targetAngle,  GyroAngle,   offAngle,sumOffAngle,angleChange,control Val,      off_0,      off_1,      off_2,      off_3,      off_4,      off_5,      off_6,      off_7,      off_8,      off_9,CurrLeftPos,CurrRighPos,CurrStraPos,PrevLeftPos,PrevRighPos,PrevStraPos,TotalTravel,TotalDispla,      accuX,      accuY\n");
      }
      fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f ,%11.6f,%11.6f,\n";

      while (offangleChange > 0.2) { 
        leftwheel.setVelocity((offangleChange * -200 ), percent);
        rightwheel.setVelocity((offangleChange * 200 ), percent);
        if (enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offangleChange,offangleChange*200,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        // differential control term
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        offAngles[ptrOffAngles] = offAngle;
        offangleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
        ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
      }
  } else{
      // stop robot by derivative control
      // Forward ounterclockwise momentum, offAngle is positve and reducing, offAngleChange is negative increasing, Push +L & -R
      // Reverse counterclockwise momentum, offAngle is positve and reducing, offAngleChange is negative increasing, Push +L & -R
      // stop when rotation reverse
      // Both Forward & Reverse formula seems same!!
      offangleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
      if (enableLogging){
        fprintf(AutoData, "Stopping\n");
        fprintf(AutoData, "       Time,targetAngle,  GyroAngle,   offAngle,sumOffAngle,angleChange,control Val,      off_0,      off_1,      off_2,      off_3,      off_4,      off_5,      off_6,      off_7,      off_8,      off_9,CurrLeftPos,CurrRighPos,CurrStraPos,PrevLeftPos,PrevRighPos,PrevStraPos,TotalTravel,TotalDispla,      accuX,      accuY\n");
      }
      fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f ,%11.6f,%11.6f,\n";

      while (offangleChange < -0.2) {
        leftwheel.setVelocity((offangleChange * -200 ), percent);
        rightwheel.setVelocity((offangleChange * 200 ), percent);
        if (enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offangleChange,offangleChange*100,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        // differential control term
        offAngles[ptrOffAngles] = offAngle;
        offangleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
        ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
      }
  }
  if(enableLogging) fclose(AutoData);
}

void WalkturnFAST_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor_noDamping(bool Clockwise, bool Forward, double targetHeading, double maxSpeed, 
    double KPFactor, double threshold, bool InwardStrafe, double StrafeFactor, bool noDamping) {
  // slows one side down but deosn't make it go negative,slowed down side gets faster as it apporaches target angle
  // Always call walk heading before call walk turn
  //data logging
  FILE *AutoData ;
  if(enableLogging){
    AutoData = fopen("WalkTurn.txt","a");
    WTcounter ++;
    fprintf(AutoData, "\n\n\n%d ,%d, %d, %11.6f \n", WTcounter, WTcounter, WTcounter, Brain.Timer.value());
    fprintf(AutoData, "       Time,targetAngle,  GyroAngle,   offAngle,sumOffAngle,  control P,  control  I,      off_0,      off_1,      off_2,      off_3,      off_4,      off_5,      off_6,      off_7,      off_8,      off_9,CurrLeftPos,CurrRighPos,CurrStraPos,PrevLeftPos,PrevRighPos,PrevStraPos,TotalTravel,TotalDispla,      accuX,      accuY\n");
  }
  auto fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f ,%11.6f,%11.6f,\n";

  int bumperCounter = 0;
  float LeftVelocity,RightVelocity, currentSpeed;
  float gyroHeading = Gyro9.heading();
  float offAngle = targetHeading - gyroHeading;
  float offangleChange;
  offAngle = RecalculateOffAngleTurn_clockwise_offAngle(Clockwise, offAngle);
  resetOffAngles();
  arraySize = 5;
  float sumOffAngle = 0; 
  if (Forward) {
    LeftVelocity = LeftVelocityF ;
    RightVelocity = RightVelocityF ;
    if (Clockwise) {
      //forward clockwise, off angle is neg and getting bigger when getting closer
      leftwheel.setVelocity(LeftVelocity, percent);
      updateWheelPositions(offAngle,gyroHeading);
      if (InwardStrafe)
        Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      else
        Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      Strafing.spin(forward);

      while (offAngle < -threshold) {
      // integral control
        if(offAngle < 20)  {
          offAngles[ptrOffAngles] = offAngle;
          sumOffAngle = sumOffAngles();          
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }     
        rightwheel.setVelocity(max(RightVelocity * (1.0 + offAngle * 0.013 * KPFactor + sumOffAngle * 0.0013),0), percent);
        if (InwardStrafe)
          Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        else
          Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        if(enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offAngle * 0.02,sumOffAngle * 0.002,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(true, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        //build in maximum speed
        currentSpeed = (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
        LeftVelocity = LeftVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
        RightVelocity = RightVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;

      }
    }
    else {
      //walk forward counter clockwise, offangle is pos and getting smaller 
      rightwheel.setVelocity(RightVelocity, percent);
      if (InwardStrafe)
        Strafing.setVelocity(-100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      else 
        Strafing.setVelocity(100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      Strafing.spin(forward);
      while (offAngle > threshold) {
      // off angle is pos and getting smaller
      // integral control
        if(offAngle < 20)  {
          offAngles[ptrOffAngles] = offAngle;
          sumOffAngle = sumOffAngles();          
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }     
        leftwheel.setVelocity(max(LeftVelocity * (1.0 - offAngle * 0.017 * KPFactor - sumOffAngle * 0.0026),0), percent);
        if (InwardStrafe)
          Strafing.setVelocity(-100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        else 
          Strafing.setVelocity(100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        if(enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offAngle * 0.02,sumOffAngle * 0.004,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        //build in maximum speed
        currentSpeed = (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
        LeftVelocity = LeftVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
        RightVelocity = RightVelocityF * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
      }
    }
  }
  else {
    // walk reverse 
    LeftVelocity = LeftVelocityRev ;
    RightVelocity = RightVelocityRev ;
    if (Clockwise) {
      // off angle is neg and getting bigger when getting closer
      rightwheel.setVelocity((-1.0 * RightVelocity), percent);
      if (InwardStrafe)
        Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      else
        Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      Strafing.spin(forward);      
      while (bumperCounter < 5.0 && offAngle < -threshold) {
        // integral control
        if(offAngle < 20)  {
          offAngles[ptrOffAngles] = offAngle;
          sumOffAngle = sumOffAngles();          
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }     
        leftwheel.setVelocity(min(-LeftVelocity * (1.0 + offAngle * 0.02 * KPFactor + sumOffAngle * 0.002),0), percent);
        if (InwardStrafe)
          Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        else
          Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        if(enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offAngle * 0.02,sumOffAngle * 0.004,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(true, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        //build in maximum speed
        currentSpeed = - (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
        LeftVelocity = LeftVelocityRev * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
        RightVelocity = RightVelocityRev * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
      }
    }
    else {
      //walk reverse counter clockwise, offAngle is pos and getting small
      leftwheel.setVelocity((-1.0 * LeftVelocity), percent);
      if (InwardStrafe)
        Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      else
        Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
      Strafing.spin(forward);         
      while (bumperCounter < 5.0 && offAngle > threshold) {
      // Off angle is pos and getting smaller
      // integral control
        if(offAngle < 20)  {
          offAngles[ptrOffAngles] = offAngle;
          sumOffAngle = sumOffAngles();          
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }     
        rightwheel.setVelocity(min(- RightVelocity * (1.0 - offAngle * 0.02 * KPFactor - sumOffAngle * 0.002),0), percent);
        if (InwardStrafe)
          Strafing.setVelocity( 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        else
          Strafing.setVelocity(- 100* offAngle * 0.013 * KPFactor * 0.2 * StrafeFactor, percent);
        if(enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offAngle * 0.02,sumOffAngle * 0.002,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
        wait(20, msec);
        gyroHeading = Gyro9.heading();
        offAngle = targetHeading - gyroHeading;
        offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
        updateWheelPositions(offAngle,gyroHeading);
        //build in maximum speed
        currentSpeed = - (rightwheel.velocity(percent) + leftwheel.velocity(percent))/2;
        LeftVelocity = LeftVelocityRev * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
        RightVelocity = RightVelocityRev * (maxSpeed + (100-maxSpeed)*((maxSpeed-currentSpeed)/maxSpeed))/100;
      }
    }
  }
  Strafing.stop();

// this is derivative term to stop turning copy from rotation heading.
  if(!noDamping){
    if(Clockwise){
        // this is to stop rotation by derivative control 
        // Forward clockwise momentum, offAngle is negative and increasing, offAngleChange is positive reducing, Push -L & +R .  
        // Reverse clockwise momentum, offAngle is negative and increasing, offAngleChange is positive, Push -L & +R .  
        // stop when rotation reverse
        offangleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
        if (enableLogging){
          fprintf(AutoData, "Stopping\n");
          fprintf(AutoData, "       Time,targetAngle,  GyroAngle,   offAngle,sumOffAngle,angleChange,control Val,      off_0,      off_1,      off_2,      off_3,      off_4,      off_5,      off_6,      off_7,      off_8,      off_9,CurrLeftPos,CurrRighPos,CurrStraPos,PrevLeftPos,PrevRighPos,PrevStraPos,TotalTravel,TotalDispla,      accuX,      accuY\n");
        }
        fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f ,%11.6f,%11.6f,\n";

        while (offangleChange > 0.2) { 
          leftwheel.setVelocity((offangleChange * -200 ), percent);
          rightwheel.setVelocity((offangleChange * 200 ), percent);
          if (enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offangleChange,offangleChange*200,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
          wait(20, msec);
          // differential control term
          gyroHeading = Gyro9.heading();
          offAngle = targetHeading - gyroHeading;
          offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
          updateWheelPositions(offAngle,gyroHeading);
          offAngles[ptrOffAngles] = offAngle;
          offangleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }
    } else{
        // stop robot by derivative control
        // Forward ounterclockwise momentum, offAngle is positve and reducing, offAngleChange is negative increasing, Push +L & -R
        // Reverse counterclockwise momentum, offAngle is positve and reducing, offAngleChange is negative increasing, Push +L & -R
        // stop when rotation reverse
        // Both Forward & Reverse formula seems same!!
        offangleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
        if (enableLogging){
          fprintf(AutoData, "Stopping\n");
          fprintf(AutoData, "       Time,targetAngle,  GyroAngle,   offAngle,sumOffAngle,angleChange,control Val,      off_0,      off_1,      off_2,      off_3,      off_4,      off_5,      off_6,      off_7,      off_8,      off_9,CurrLeftPos,CurrRighPos,CurrStraPos,PrevLeftPos,PrevRighPos,PrevStraPos,TotalTravel,TotalDispla,      accuX,      accuY\n");
        }
        fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f,%11.6f ,%11.6f,%11.6f,\n";

        while (offangleChange < -0.2) {
          leftwheel.setVelocity((offangleChange * -200 ), percent);
          rightwheel.setVelocity((offangleChange * 200 ), percent);
          if (enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),targetHeading,gyroHeading,offAngle,sumOffAngle,offangleChange,offangleChange*100,offAngles[0],offAngles[1],offAngles[2],offAngles[3],offAngles[4],offAngles[5],offAngles[6],offAngles[7],offAngles[8],offAngles[9],wheelPositions[0][0],wheelPositions[0][1],wheelPositions[0][2],wheelPositions[1][0],wheelPositions[1][1],wheelPositions[1][2],totalTravel,totalDisplacement,accumulativeX,accumulativeY);
          wait(20, msec);
          gyroHeading = Gyro9.heading();
          offAngle = targetHeading - gyroHeading;
          offAngle = RecalculateOffAngleTurn_clockwise_offAngle(false, offAngle);
          updateWheelPositions(offAngle,gyroHeading);
          // differential control term
          offAngles[ptrOffAngles] = offAngle;
          offangleChange = offAngle - offAngles[ptrMoveDownOffAngles(ptrOffAngles)];
          ptrOffAngles = ptrMoveUpOffAngles(ptrOffAngles);
        }
    }
  }

  if(enableLogging) fclose(AutoData);
}

void StopRobot() {
  rightwheel.stop();
  leftwheel.stop();
  Strafing.stop();
}


void StopRobotKeepStrafing() {
  rightwheel.stop();
  leftwheel.stop();
}

void WaitBumper(double waitTime) {
  double startTime =  Brain.Timer.value();
  while (!(Bumper12.pressing() or (Brain.Timer.value() - startTime) >waitTime)) {
    wait(20,msec);
  }  
}

void resetWheelPosition_initTravel_initDisplacement(float initialTravel, float initialDisplacement){
  leftwheel.setPosition(0, turns);
  rightwheel.setPosition(0, turns);
  Strafing.setPosition(0, turns);
  for(int i=0; i<2; i++)
    for (int j=0; j<3; j++)
      wheelPositions[i][j] = 0;
  totalTravel = initialTravel;
  totalDisplacement = initialDisplacement;
}

void updateWheelPositions(float offAngle, float gyroHeading){
  for (int j=0;j<3;j++)
    wheelPositions[1][j] = wheelPositions[0][j]; // current value in the array becomes previous value
  wheelPositions[0][0] = leftwheel.position(turns);
  wheelPositions[0][1] = rightwheel.position(turns);
  wheelPositions[0][2] = Strafing.position(turns);
  // update travel and displacement To use this well, make sure walkheading use same target angle as the prior walk turn or rotation 
  float sideWheelTravel = ((getWheelTravel(0) + getWheelTravel(1))/2*effectCircumference);
  float strafeWheelTravel = getWheelTravel(2)*200;
  totalTravel += sideWheelTravel * cos(offAngle*pi/180) - strafeWheelTravel*sin(offAngle*pi/180);
  totalDisplacement += sideWheelTravel * sin(offAngle*pi/180) + strafeWheelTravel*cos(offAngle*pi/180);
  accumulativeX += sideWheelTravel * sin(gyroHeading*pi/180) - strafeWheelTravel * cos(gyroHeading*pi/180);
  accumulativeY += -sideWheelTravel * cos(gyroHeading*pi/180) - strafeWheelTravel *sin(gyroHeading*pi/180);
}

float getWheelTravel(int i){   // i=0 left wheel; i=1 right wheel; i=2 strafing wheel
  return wheelPositions[0][i] - wheelPositions[1][i] ;
}

float max (float A, float B){
  if (A>B) 
    return A;
  else
    return B;
}

float min (float A, float B){
  if (A<B) 
    return A;
  else
    return B;
}

// ANGLE CALCULATIONS
float RecalculateOffAngleTurn_clockwise_offAngle(bool Clockwise, float offAngle) {
  if (offAngle > 180.0) {
    offAngle = offAngle - 360.0;
  } else if (-180.0 > offAngle) {
    offAngle = offAngle + 360.0;
  } else {
  }
  return offAngle;
/*
  // FOR TURNS CLOSE TO 0 and 360 DEG
  if (Clockwise && offAngle > 0.0) {
    offAngle = offAngle - 360.0;
  } else if ((!Clockwise) && 0.0 > offAngle) {
    offAngle = offAngle + 360.0;
  } else {
  }
  return offAngle;
  */
}

float RecalculateOffAngleWalk_offAngle(float offAngle) {
  // FOR WALKSTRAIGHT CLOSE TO 0 and 360 DEG
  if (offAngle > 180.0) {
    offAngle = offAngle - 360.0;
  } else if (-180.0 > offAngle) {
    offAngle = offAngle + 360.0;
  } else {
  }
  return offAngle;
}


float sumOffAngles(bool checkThreshold, float threshold) {
  float total=0;
  bool zeroOut = false;
  for(int i = 0; i < arraySize - 1; i++){
    if(checkThreshold && (offAngles[i]>threshold || offAngles[i]<-threshold || offAngles[i]==0)) // zero is initial value. do not use integral if not accumulated enough.
      zeroOut = true;
    total = total + offAngles[i];
  }
  if (zeroOut)
    return 0;
  else
    return total;
}

void resetOffAngles(double initialValue) {
  for(int i = 0; i < 19; i++)
    offAngles[i] = initialValue;
  ptrOffAngles = 0;
}

int ptrMoveUpOffAngles(int currentPtr){
  if(currentPtr == arraySize - 1)
  return  0;
else
  return currentPtr + 1;
}

int ptrMoveDownOffAngles(int currentPtr){
  if(currentPtr == 0)
  return  arraySize - 1;
else
  return currentPtr - 1;
}


// SHARE MOTOR ACTIONS
void SpinIntakeOuttake_Position(double Position) {
  IntakeOuttakeA.spinToPosition(Position, turns, false);
  IntakeOuttakeB.spinToPosition(Position, turns, false);
  IntakeOuttakeC.spinToPosition(Position, turns, true);
}

void ResetIntakeOuttakePosition() {
  IntakeOuttakeA.setPosition(0, turns);
  IntakeOuttakeB.setPosition(0, turns);
  IntakeOuttakeC.setPosition(0, turns);
}

void StopIntakeOuttake() {
  IntakeOuttakeA.stop();
  IntakeOuttakeB.stop();
  IntakeOuttakeC.stop();
}

void Intake() {
  Pneumatic4.extend(cylinder1);
  wait(0.5, seconds);

  IntakeOuttakeA.spin(forward);
  IntakeOuttakeB.spin(forward);
  IntakeOuttakeC.spin(forward);
}


// DRIVING PLAN
void Zoom1() {
  Pneumatic4.pumpOff();
 // Pneumatic4.extend(cylinder2);


  accumulativeX = 0;
  accumulativeY = 0;
  resetWheelPosition_initTravel_initDisplacement();
  Intake();
  // go north
  //Pneumatic4.retract(cylinder2);

  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(235.0, true, 180.0, false, 70, 1, 0, false, false);
  StopRobot();
  wait(0.4, seconds);
/*
  WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(750.0, true, 180.0, false, 30, 1, 950, false, -300);
  Strafing.stop();

  // WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(400.0, true, 180.0, false, 100, 1, 0, false, false);
//  StopRobot();
//  wait(0.7, seconds);
  //WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(550.0, true, 180.0, true, 30, 1, 950, false, false);
  //turn angle to prepare go left
//  Brain.playSound(siren);
*/
  resetWheelPosition_initTravel_initDisplacement();
  float Y = accumulativeY;
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(-100, true, 225, false, 60, 1, 0, false, false);//dummy code
  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(false, true, 225, 100, 1.4, 8, false, 10);
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace((830 - Y)/cos(45*pi/180) - totalDisplacement*sin(45*pi/180)-150, true, 225.0, false, 40, 1, 0, false, false);
  //StopRobot();
  //wait(1, seconds);
  // go Left

  resetWheelPosition_initTravel_initDisplacement(-accumulativeX, accumulativeY-830);
  //RotationHeading_clockwise_heading_KP_threshold_Stop(false,270, 1.6, 7, false); 
  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(false, true, 270, 100, 1.7, 8, true, 2);
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(925.0, true, 270.0, false, 30, 1, 0, false, true);
  StopRobot();
  wait(0.4, seconds);
    WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(1100.0, true, 270.0, false, 30, 1, 0, false, true);

//  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(1350.0, true, 270.0, false, 20, 1, 0, false, true);
  WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(1550.0, true, 270.0, false, 20, 1, 0, false, -400,10);


  StopRobot();
  wait(0.3, seconds);
    LeftVelocityF = 90.0;
  RightVelocityF = 100.0;
  WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(1650.0, true, 270.0, false, 30, 1, 0, false, -300);
  resetWheelPosition_initTravel_initDisplacement(accumulativeY, accumulativeX+1800);
    LeftVelocityF = 95.0;
  RightVelocityF = 100.0;
  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(true, true, 225, 100, 3, 8, true,10);
  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(true, true, 180, 100, 1.7, 8, false,10);
      LeftVelocityF = 85.0;
  RightVelocityF = 100.0;
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(830, true, 180.0, false, 100, 1, 0, false, true);

/*
  // before 90 deg turn south trace X at -1000
  resetWheelPosition_initTravel_initDisplacement(1000-accumulativeY, -1500 - accumulativeX);

  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(false, true, 0.0, 100, 1.6, 8, false,1.2);
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(600.0, true, 0.0, false, 30, 1, 0, false, true);
  resetWheelPosition_initTravel_initDisplacement();
  float X =accumulativeX;
  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(true, true, 235.0, 100, 1.2, 8, true,1);
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(250.0, true, 235.0, false, 100, 1, 0, false, true);
  resetWheelPosition_initTravel_initDisplacement();

  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(true, true, 180.0, 100, 0.7, 8, false,4);
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(-(-1600 - X )*sin(45*pi/180)+totalDisplacement, true, 180.0, false, 30, 1, 0, false, true);
*/
   StopRobot();
  wait(0.1, seconds);
   leftwheel.setVelocity(LeftVelocityRev-10, percent);
  rightwheel.setVelocity(RightVelocityRev, percent);
  leftwheel.spin(reverse);
  rightwheel.spin(reverse);
  StrafeSecs=3;
  StrafeLeft.broadcast();
  //seperate thread for bucket action
  Pneumatic4.pumpOn();


  WaitBumper(3); 
  StopRobot();

  Pneumatic4.extend(cylinder2);
  wait(1, seconds);
  
}

void Zoom2() {
  resetWheelPosition_initTravel_initDisplacement(0,-320);// trace turning position to 400
  accumulativeX = 0; accumulativeY = 0;
  Intake();
  Pneumatic4.pumpOff();


  //go North Fast, Slow
  Pneumatic4.retract(cylinder2);
      LeftVelocityF = 85.0;
  RightVelocityF = 100.0;
  WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(700, true, 180.0, false, 100, 1, 0, false, -100);
  totalDisplacement = accumulativeX - 220;;
      LeftVelocityF = 95.0;
  RightVelocityF = 100.0;
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(815, true, 180.0, false, 70,1,370, false, true);
  resetWheelPosition_initTravel_initDisplacement();
  float Y = accumulativeY;

  //RotationHeading_clockwise_heading_KP_threshold_Stop(true,135,6,4,false);

//  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(true, true, 130, 100, 1.5, 8, false, 1.5);
  WalkturnFAST_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor_noDamping(true,true,135,100,1.5,8,false,1.5);

  // walk to location where robot Y is 1000, the travel distance to 135 degree is (1000-Y)/sing(45), the displacement on the 135 degree should be adjusted so that robot does not hit the wall
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace((1100-Y)/sin(45*pi/180)+totalDisplacement*cos(45*pi/180), true, 135, false, 70,1,0, false, false);

  StopRobot();
  wait(0.3, seconds);
  // go East
  resetWheelPosition_initTravel_initDisplacement (accumulativeX, -(accumulativeY-1280)); //Trace Y at 1250
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(0, true, 90, false, 30,1,0, false, false);// this line is not executed. Only to start turn
  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(true, true, 90, 100, 1.2, 8, false, 5);

  StopRobot();
  wait(0.5,seconds);

  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(1000 , true, 90, false, 70, 1.2, 0, false, true);
  StopRobot();
  wait(1,seconds);
 
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(1200 , true, 90, false, 30, 1.2, 0, false, true);
  StopRobot();
  wait(0.5, seconds);
  //WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(1300 , true, 90, false, 30, 1.2, 0, false, true);

  //StopRobot();
  //wait(1, seconds);

// backoff prepare for middle lane
  totalDisplacement =  -(accumulativeY-1255); // trace Y at 1200 
 /* 
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(1000.0, false, 90, false, 100, 1, 0, false, true);

  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(500.0, false, 90, true, 30, 1, 450, false, true);
*/
  WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(610, false, 90, false, 100, 1, 0, false, 0);
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(620.0, true, 90, false, 30, 1, 0, false, true);


//  StopRobot();
//  wait(0.5,seconds);
  resetWheelPosition_initTravel_initDisplacement();

  //turn to middle lane use high strafing for the tight space
  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(true, true, 45, 100, 6, 4, false, 35);
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(200, true, 45, false, 30, 1, 0, false, true);
  //RotationHeading_clockwise_heading_KP_threshold_Stop(true,45,6,4,false);
  //StopRobot();
  //wait(0.5,seconds);
  // take 1300 as the reference Y point, line up robot at X=900 
  resetWheelPosition_initTravel_initDisplacement(1300 - accumulativeY, -(accumulativeX - 900)); // trace X at 900
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(-100, true, 45, false, 30, 1, 0, false, false);// this line not executed. Only to start walkturn
  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(true, true, 0, 100, 3, 1.5, false, 10);
  //StopRobot();

  //wait(0.5, seconds);
  
  //go south in middle lane
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(650.0, true, 0, false, 60,1, 0, false, true);
  //StopRobot();
 // wait(0.5, seconds);

  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(750.0, true, 0, false, 100,1, 0, false, true);
  //StopRobot();

  //wait(.5, seconds);
  float currentX = accumulativeX;
  //hit red block
  
  leftwheel.spin(forward);
  rightwheel.spin(forward);
  wait(0.1, seconds);
StopIntakeOuttake();
  wait(0.1, seconds);

  StopRobot();

  resetWheelPosition_initTravel_initDisplacement(0,-(currentX - 880));
  //back off to prepare dump
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(-300.0, false, 0, false, 100, 1, 0, false, true);
  Intake();

  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(-700.0, false, 0, true, 100,1,180, false, true);
  resetWheelPosition_initTravel_initDisplacement();
  WalkturnFAST_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor_noDamping(false,false,70,100,1.5,8,false,8);
  Pneumatic4.pumpOn();


//  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(false, false, 75, 100, 1.5, 8, false, 10);
    //WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(10.0, false, 60, false, 100, 1, 0, false, false);

  //Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(false, false, 90, 100, 2, 8, false, 10);

  //StopRobot();

  //turning 
  //StrafeSecs = 3.0;
//  StrafeLeft.broadcast();
 // RotationHeading_clockwise_heading_KP_threshold_Stop(false,70, 2,3, false); // use 70 degree because of overturn and that is an angle to the wall
  //go left
  StrafeSecs = 3.5;
  StrafeLeft.broadcast();
  Strafing.setVelocity(100, percent);
  
  leftwheel.setVelocity(LeftVelocityRev-10, percent);
  rightwheel.setVelocity(RightVelocityRev, percent);
  leftwheel.spin(reverse);
  rightwheel.spin(reverse);
  WaitBumper(3);
  Pneumatic4.extend(cylinder2);
  StopRobot();
  wait(1.0, seconds);
  Pneumatic4.retract(cylinder2);

}

void Zoom3() {
  accumulativeX = 0;
  accumulativeY = 0;
  resetWheelPosition_initTravel_initDisplacement();
  Pneumatic4.pumpOff();
//StopIntakeOuttake();

 Intake();
  // go right
  //WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(350.0, true, 90.0, false, 25, 4, 0, false, 180);
  //WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(650.0, true, 90.0, false, 45, 1.5, 0, false, 50);
  //WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(1050.0, true, 90.0, false, 45, 1.5, 0, false, 190);

//  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(1100, true, 90, false, 100, 1, 0, false, false);
  LeftVelocityF = 85.0;
  RightVelocityF = 100.0;

  WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(350.0, true, 90.0, false, 100, 1, 0, false, 90);
  LeftVelocityF = 95.0;
  RightVelocityF = 100.0;


  resetWheelPosition_initTravel_initDisplacement();
  float Y = accumulativeY;  
  WalkturnFAST_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor_noDamping(true,true,45,100,1.5,8,false,8);
  // walk to Y = -700, the following walk turn takes another 200 Y to trace -900
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(-(-700-Y)/sin(45*pi/180) -totalDisplacement, true, 45, false, 100, 1, 0, false, false);
  resetWheelPosition_initTravel_initDisplacement(accumulativeX,-accumulativeY - 900);
  WalkturnFAST_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor_noDamping(false,true,90,100,1.5,8,false,8);


  //WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(950, true, 90, false, 100, 1.2, 0, false, false);
//  resetWheelPosition_initTravel_initDisplacement();
//  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(true, true, 25, 100, 1.75, 8, false, 1.3);
  // go with angle toward goal use two angle to prevent caught by supply zone
//  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(300, true, 25, false, 100, 1, 0, false, false);
//  resetWheelPosition_initTravel_initDisplacement();
//  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(600, true, 30, false, 100, 1, 0, false, false);
//  Walkturn_Clockwise_Forward_Heading_maxSpeed_KP_threshold_inward_strafFactor(false, true, 90, 100, 1.75, 8, true, 3);
  
  // go right
  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(1550, true, 90, false, 100, 1.2,0, false, true);

  WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(1700, true, 90, true, 100, 1.2,170, false, false);
  // start rotate
  StrafeSecs= 5;
  StrafeRight.broadcast();
        Pneumatic4.pumpOn();

  RotationHeading_clockwise_heading_KP_threshold_Stop(false,175,3,8,false); // use 170 degree because of overturn and that is an angle to the wall
  // go south with dump
  StopIntakeOuttake();

  preDump.broadcast();
 // WalkHeading_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_traceDisplace(50, false, 180, false, 100, 1.2, 0, false, false);
   //StopRobot();

  leftwheel.setVelocity(LeftVelocityRev, percent);
  rightwheel.setVelocity(RightVelocityRev-10, percent);
  leftwheel.spin(reverse);
  rightwheel.spin(reverse);
  //seperate thread for bucket action
  WaitBumper(3); 
  StopRobot();
      Pneumatic4.pumpOff();

  // wait for 3.75 or at 59 second move forward to avoid penalty
  double startTime = Brain.Timer.value();
  double currentTime = startTime;
  bool done = false;
  while (!(done)){
    currentTime = Brain.Timer.value();
    if(currentTime > 60){done = true;}
    if((currentTime-startTime)>2.25){done=true;}
    wait(20,msec);
  }

  // move forward to park
  leftwheel.setVelocity(70, percent);
  rightwheel.setVelocity(100, percent);
  leftwheel.spin(forward); 
  rightwheel.spin(forward);
}


void Initialize() {
  // for straigt walk velosity by percentage
  // F: fast forward; S slow forward; Rev, backward (only one speed)
  Pneumatic4.retract(cylinder2);
  Pneumatic4.retract(cylinder1);
  Pneumatic4.extend(cylinder1);
  leftwheel.setStopping(hold);
  rightwheel.setStopping(hold);
  LeftVelocityF = 95.0;
  RightVelocityF = 100.0;
  LeftVelocityRev = 100.0;
  RightVelocityRev = 100.0;
  GearRatio = 2.0;
  effectCircumference = 200.0 * GearRatio;
  StrafeSecs = 0.0;
  StrafeDistance = 0.0;
  // set Motor velocity and torque
  IntakeOuttakeA.setVelocity(100.0, percent);
  IntakeOuttakeB.setVelocity(100.0, percent);
  IntakeOuttakeC.setVelocity(100.0, percent);
  IntakeOuttakeA.setMaxTorque(100.0, percent); 
  IntakeOuttakeB.setMaxTorque(100.0, percent); 
  IntakeOuttakeC.setMaxTorque(100.0, percent);
  leftwheel.setPosition(0.0, turns);
  leftwheel.setMaxTorque(100.0, percent);
  rightwheel.setMaxTorque(100.0, percent);
  Gyro9.calibrate(calNormal);
  Gyro9.setHeading(180.0, degrees);
  Brain.playSound(tada);
  TouchLED10.setBrightness(50);
}

void InitializeLogging(){
  enableLogging = true;
  if(enableLogging){
    FILE *AutoDataRH = fopen("RotationHeading.txt","w");
    if (AutoDataRH == NULL) {
      enableLogging = false; // confirm file opens okay
      TouchLED10.setColor(red);
    }
    else {
      fprintf(AutoDataRH, "Open File %11.6f \n", Brain.Timer.value());
      fclose(AutoDataRH);
      TouchLED10.setColor(blue_green);
    }
  }
  if(enableLogging){
    FILE *AutoDataWH = fopen("WalkHeading.txt","w");
    if(AutoDataWH == NULL) enableLogging = false; // confirm file opens okay
    if(enableLogging){
      fprintf(AutoDataWH, "Open File %11.6f \n", Brain.Timer.value());
      fclose(AutoDataWH);
    }
  }
  if(enableLogging){
    FILE *AutoDataWHD = fopen("WalkHeadingDrift.txt","w");
    if(AutoDataWHD == NULL) enableLogging = false; // confirm file opens okay
    if(enableLogging){
      fprintf(AutoDataWHD, "Open File %11.6f \n", Brain.Timer.value());
      fclose(AutoDataWHD);
    }
  }
  if(enableLogging){
    FILE *AutoDataWT = fopen("WalkTurn.txt","w");
    if(AutoDataWT == NULL) enableLogging = false;
    if(enableLogging){
      fprintf(AutoDataWT, "Open File %11.6f \n", Brain.Timer.value());
      fclose(AutoDataWT);
    }
  }
  if(enableLogging){
    FILE *AutoDataWT = fopen("PreDump.txt","w");
    if(AutoDataWT == NULL) enableLogging = false;
    if(enableLogging){
      fprintf(AutoDataWT, "Open File %11.6f \n", Brain.Timer.value());
      fclose(AutoDataWT);
    }
  }

}

// EVENT CALL BACK FUNCTIONS
// "when TouchLED10 pressed" hat block
void onevent_TouchLED10_pressed_0() {
  InitializeLogging();
  Brain.Timer.reset();

 Zoom1();  
 Zoom2();
 Zoom3();


//  CalibrateWalkturn();
 // CalibrateWalkStraight();
  //CalibrateRotationHeading();
 //leftwheel.setVelocity(95, percent);
//rightwheel.setVelocity(RightVelocityF, percent);
//StrafeDistance=400;
//resetWheelPosition_initTravel_initDisplacement(0);
//WalkHeadingDrift_distance_forward_heading_detectDistance_maxSpeed_KP_stopDistane_enableDerivative_targetDisplace_strafeKP(1000.0, true, 180.0, false, 100, 1, 0, false, 350);

//StopRobot();

/*
 leftwheel.spin(forward);
 rightwheel.spin(forward);
 wait(3, seconds);
  StopRobot();
*/
}

// "when buttonCheck pressed" hat .block
void onevent_buttonCheck_pressed_0() {
  /*
  auto fmt = "%8.2f %s ,., %8.2f, %s";
  FILE *AutoData = fopen("test.txt","a");
  fprintf(AutoData, fmt ,12.356, ",", 12.345,"\n");
  fprintf(AutoData, "End of file");
  fclose(AutoData);
 */
}

// "when started" hat block
int whenStarted1() {
  
  Initialize();
  Brain.playSound(tada);
  // print distance sensor
while (true) {
  //Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1,1);
  Brain.Screen.print("%f",Gyro9.heading());
    Brain.Screen.setCursor(2,1);
  Brain.Screen.print("%f",BrainInertial.gyroRate(yaxis,dps));
      Brain.Screen.setCursor(3,1);
  Brain.Screen.print("%f",BrainInertial.gyroRate(xaxis,dps));
      Brain.Screen.setCursor(4,1);
  Brain.Screen.print("%f",totalTravel);
      Brain.Screen.setCursor(5,1);
  Brain.Screen.print("%f",totalDisplacement);

  wait(20,msec);
}
  return 0;
  
}

// "when started" hat block
int whenStarted2() {
  return 0;
}

// "when started" hat block
int whenStarted3() {
  return 0;
}

// CUSTOM EVENTS
// "when I receive StrafeRight" hat block
void onevent_StrafeRight_0() {
  Strafing.setVelocity(100.0, percent);
  Strafing.spin(forward);
  WaitBumper(StrafeSecs);
 // wait(StrafeSecs, seconds);
  Strafing.stop();
}

// "when I receive StrafeLeft" hat block
void onevent_StrafeLeft_0() {
  Strafing.setVelocity(100.0, percent);
  Strafing.spin(reverse);
  WaitBumper(StrafeSecs);
  Strafing.stop();
}

// "when I receive StrafeRightDistance" hat block
void onevent_StrafeRightDistance_0() {
  Strafing.setVelocity(100.0, percent);
  Strafing.spinFor(forward, (StrafeDistance / 200.0), turns, true);
  Brain.playSound(siren);

}

// "when I receive StrafeLeftDistance" hat block
void onevent_StrafeLeftDistance_0() {
  Strafing.setVelocity(100.0, percent);
  Strafing.spinFor(reverse, (StrafeDistance / 200.0), turns, true);
}

// "when I receive zigzag" hat block
void onevent_zigzag_0() {
  Strafing.setVelocity(70.0, percent);
  Strafing.spinFor(forward, 0.85, turns);
  Strafing.spinFor(reverse, 0.6, turns);
  wait(0.5, seconds);
  Strafing.spinFor(forward, 0.4, turns);
}

// "when I receive zigzag1" hat block not used 
void onevent_zigzag_1() {
  Strafing.setVelocity(100.0, percent);
  Strafing.spin(reverse);
  wait(1.5,seconds);
  Strafing.spinFor(forward, (90 / 200.0), turns, true);
  Strafing.spinFor(reverse, (30 / 200.0), turns, true);
}

// "when I receive preDump" hat block
void onevent_preDump_0() {
  FILE *AutoData ;
  if(enableLogging){
    AutoData = fopen("PreDump.txt","a");
    fprintf(AutoData, "PreDump %11.6f \n", Brain.Timer.value());
    fprintf(AutoData, "CurrentTime,  startTime,     Bumper,   Distance,DetectObject\n");
  }
  auto fmt = "%11.6f,%11.6f,%11.6f,%11.6f,%11.6f\n";

  wait(0.25,seconds);
  Pneumatic4.retract(cylinder1);
  if (enableLogging) fprintf(AutoData,"Cylinder Retract Time %11.6f\n",Brain.Timer.value());
  wait(0.5, seconds);
  ResetIntakeOuttakePosition();
  IntakeOuttakeA.setStopping(hold);
  IntakeOuttakeB.setStopping(hold);
  IntakeOuttakeC.setStopping(hold);
  // pre raise
  SpinIntakeOuttake_Position(0.6);
  if (enableLogging) fprintf(AutoData,"Spin First Time %11.6f\n",Brain.Timer.value());
  // max 2 sec. or distance less than 40mm or bumper pressed
  double startTime = Brain.Timer.value();
  double currentTime = startTime;
  bool done = false;
  while (!(done)){
    wait(20,msec);
    currentTime = Brain.Timer.value();
    if(Bumper12.pressing()){done=true;}
    if((currentTime-startTime)>1.5){done=true;}
    if (DistanceBack.isObjectDetected()&(DistanceBack.objectDistance(mm)<40)){done=true;}
    float BP = Bumper12.pressing()?1:0;
    float OBJ = DistanceBack.isObjectDetected()?1:0;
    if (enableLogging) fprintf(AutoData,fmt,Brain.Timer.value(),startTime,BP,DistanceBack.objectDistance(mm),OBJ);
  }
  // full raise
  SpinIntakeOuttake_Position(1.65);
  if (enableLogging) fclose(AutoData);
}

void onevent_buttonleft_pressed_0() {
          Strafing.setVelocity( - 50, percent);
          Strafing.spin(reverse);
          wait(3,seconds);
          Strafing.stop();
}

void onevent_buttonright_pressed_0() {
          Strafing.setVelocity(50,percent);
          Strafing.spin(reverse);
          wait(3,seconds);
          Strafing.stop();
}

int main() {
  // register event handlers
  Brain.buttonCheck.pressed(onevent_buttonCheck_pressed_0);
  Brain.buttonLeft.pressed(onevent_buttonleft_pressed_0);
  Brain.buttonRight.pressed(onevent_buttonright_pressed_0);
  TouchLED10.pressed(onevent_TouchLED10_pressed_0);
  StrafeRight(onevent_StrafeRight_0);
  StrafeLeft(onevent_StrafeLeft_0);
  StrafeRightDistance(onevent_StrafeRightDistance_0);
  StrafeLeftDistance(onevent_StrafeLeftDistance_0);
  zigzag(onevent_zigzag_0);
  zigzag1(onevent_zigzag_1);
  preDump(onevent_preDump_0);

  wait(15, msec);
  vex::task ws1(whenStarted2);
  vex::task ws2(whenStarted3);
  whenStarted1();
}

