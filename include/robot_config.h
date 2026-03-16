#ifndef ROBOT_CONFIG 
#define ROBOT_CONFIG 

#include "vex.h"

using namespace vex;


// empty ports: 6, 15, 16, 17, 21
brain Brain;

motor LeftMotor1 = motor(PORT18, ratio6_1, false);
motor LeftMotor2 = motor(PORT2, ratio6_1, true);
motor LeftMotor3 = motor(PORT3, ratio6_1, true);
motor LeftMotor4 = motor(PORT4, ratio6_1, false);

motor RightMotor1 = motor(PORT11, ratio6_1, false);
motor RightMotor2 = motor(PORT9, ratio6_1, true);
motor RightMotor3 = motor(PORT10, ratio6_1, false);
motor RightMotor4 = motor(PORT8, ratio6_1, true);

motor roller_intake_top = motor(PORT19, ratio36_1, true);
motor roller_intake_bot = motor(PORT13, ratio36_1, false);
motor roller_tongue = motor(PORT8, ratio18_1, false);

motor outtake_roller_bot = motor(PORT5, ratio6_1, true);
motor outtake_roller_top = motor(PORT17, ratio6_1, false);

rotation rotVert = rotation(PORT20, true);
rotation rotHor = rotation(PORT8, false);
inertial inertial_sen = inertial(PORT16);

optical inspection_optical_sensor_1 = optical(PORT20);
optical inspection_optical_sensor_2 = optical(PORT16);

vision::signature BLUE_BLOCK(
  1,
  -3197, -2185, -2691,   // uMin, uMax, uMean
   5349,  6951,  6150,   // vMin, vMax, vMean
   2.5, 0
);

vision::signature RED_BLOCK(
  2,
   8173, 10923,  9548,   // uMin, uMax, uMean
  -1075,  -511,  -793,   // vMin, vMax, vMean
   2.5, 0
);

vision::signature TOWER(
    1,
    2979, 4013, 3496,
    -3039, -1837, -2438,
    2.5, 0
);

vision vision_1(
    PORT7,
    70,
    TOWER
);

digital_out pneu_tongue = digital_out(Brain.ThreeWirePort.A);
digital_out pneu_descore = digital_out(Brain.ThreeWirePort.C);
digital_out pneu_top = digital_out(Brain.ThreeWirePort.D);


controller Controller1 = controller(primary);
vex::motor_group LeftGroup(LeftMotor1, LeftMotor2, LeftMotor3, LeftMotor4);
vex::motor_group RightGroup(RightMotor1, RightMotor2, RightMotor3, RightMotor4);

// mechanism activation flags 
static bool activate_intake = false; 
static bool activate_two_front_wheels = false; 
static bool activate_chains = false; 
static bool activate_outtake_low_goal = false; 
static bool activate_outtake_top_goal = false; 
static bool activate_outtake_mid_goal = false; 
static bool activate_pneumatics = false; 
// static bool activate_descore_sticks = false; 
static bool activate_tongue = false; 


// prevButton flags 
static bool prevIntakeButton = false; 
static bool prevOuttakeButton_lg = false; 
static bool prevOuttakeButton_tg = false; 
bool prevOuttakeButton_mg = false;
static bool prevPneumaticButton = false; 
static bool prevOverrideSortingBtn = false;    
static bool prevDescoreButton = false; 
static double target_heading = 0;
static bool prevTongueBtn = false; 

void initializeRandomSeed(){
    int systemTime = Brain.Timer.systemHighResolution();
    double batteryCurrent = Brain.Battery.current();
    double batteryVoltage = Brain.Battery.voltage(voltageUnits::mV);

    int seed = int(batteryVoltage + batteryCurrent * 100) + systemTime;

    srand(seed);
}

static double wrapDeg(double deg){
    while (deg > 180) deg -= 360;
    while (deg < -180) deg += 360;
    return deg;
}

void preAuton() {
    initializeRandomSeed(); 
    inertial_sen.calibrate();
    while (inertial_sen.isCalibrating()) wait(10, msec);

    pneu_tongue.set(activate_tongue); //Set pneumatics to initial position
    pneu_descore.set(true);
    // Get initial heading from inertial
    target_heading = wrapDeg(inertial_sen.rotation(degrees));
}

void initOpticalSensor() {
    inspection_optical_sensor_1.integrationTime(5);
    inspection_optical_sensor_1.objectDetectThreshold(50);

    inspection_optical_sensor_2.integrationTime(5);
    inspection_optical_sensor_2.objectDetectThreshold(50);
}

void stop_mechanism_motors() {
    roller_intake_top.stop(vex::brakeType::coast); 
    roller_intake_bot.stop(vex::brakeType::coast); 

    outtake_roller_bot.stop(vex::brakeType::hold);
    roller_tongue.stop(vex::brakeType::coast);
    outtake_roller_top.stop(vex::brakeType::coast);
}
#endif 