#ifndef DRIVING
#define DRIVING 

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <list> 
#include <cmath>
#include <iostream>

#include "vex.h"
#include "robot_config.h"
#include "ball_handler.h"
#include "pid_control.h"

using namespace vex; 
using namespace std;

void setBrakeForIndividualMotors(const brakeType& mode) {
    LeftMotor1.setBrake(mode);
    LeftMotor2.setBrake(mode);
    LeftMotor3.setBrake(mode);

    RightMotor1.setBrake(mode);
    RightMotor2.setBrake(mode);
    RightMotor3.setBrake(mode);
}

double forward_speed_sent_into_brain = 0;
double turn_speed_sent_into_brain    = 0;

int max_motor_spd = 70;    
double slew_forward = 0.1; 
double slew_turn    = 0.95; 

bool signFlip(double a, double b) {
    return (a > 0 && b < 0 || a < 0 && b > 0);
}

// bool flipped_throttle = false; 
int arcadeDrivingTask() {
    brakeType lastBrake = brakeType::coast;

    while (true) {
        double forwardSpeed = -Controller1.Axis3.position(percent);
        double turnSpeed    =  Controller1.Axis1.position(percent);

        if (fabs(forwardSpeed) < 8) forwardSpeed = 0;
        if (fabs(turnSpeed) < 8)    turnSpeed = 0;

        double kF = signFlip(forwardSpeed, forward_speed_sent_into_brain) ? 0.08 : slew_forward; 
        forward_speed_sent_into_brain += kF * (forwardSpeed - forward_speed_sent_into_brain);
        turn_speed_sent_into_brain    += slew_turn    * (turnSpeed    - turn_speed_sent_into_brain);

        double left  = forward_speed_sent_into_brain - turn_speed_sent_into_brain;
        double right = forward_speed_sent_into_brain + turn_speed_sent_into_brain;

        left  = std::max(-(double)max_motor_spd, std::min((double)max_motor_spd, left));
        right = std::max(-(double)max_motor_spd, std::min((double)max_motor_spd, right));

        bool stopped =
            (fabs(LeftGroup.velocity(vex::percent))  < 2.0) &&
            (fabs(RightGroup.velocity(vex::percent)) < 2.0);

        bool zeroCmd = (left == 0.0 && right == 0.0);

        brakeType desired = (stopped && zeroCmd) ? brakeType::hold : brakeType::coast;

        if (desired != lastBrake) {
            setBrakeForIndividualMotors(desired);
            lastBrake = desired;
        }

        LeftGroup.spin(vex::forward,  left,  vex::percent);
        RightGroup.spin(vex::forward, right, vex::percent);

        vex::task::sleep(10);
    }
    return 0;
}

int shared_intake_lg_tasks() {
    while (true) {
        if (activate_intake || activate_tongue) {
            intakeBall(); 
        } else if (activate_outtake_top_goal) {
            outtakeBall(); 
        } else if (activate_outtake_low_goal) {
            scoringLowGoal();
        } else if (activate_outtake_mid_goal) {
            scoringMidGoal(); 
        } else stop_mechanism_motors(); 
        
        vex::task::sleep(10);
    }
    return 0; 
}

void driverControl() {
    vex::task outake(outakeTask);
    vex::task shared_task(shared_intake_lg_tasks);
    vex::task driveTask(arcadeDrivingTask);
    
    while (true) {
        vex::task::sleep(10);
    }

}
 
#endif 




