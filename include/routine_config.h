#ifndef ROUTINE_CONFIG
#define ROUTINE_CONFIG

#include "auto_drive.h"
#include "vex.h"
#include "odometry.h"
#include "ball_handler.h"
#include "color_sort.h"

#include <vector>
#include <map>
#include <functional>
#include <tuple>

using namespace vex;
using namespace std;

static double err_x = 0; 
static double err_y = 0; 
static double err_headings = 0; 

class AutoDrive;

enum Side { LEFT, RIGHT };
enum Distance {LONG_DISTANCE, SHORT_DISTANCE};

enum RoutineID { R0, R1, R2, R3 };

struct Step {
    enum Type { STRAIGHT, BACKWARD, TURN_LEFT, TURN_RIGHT, TOP_GOAL, MIDDLE_GOAL,LOW_GOAL, STOP, BALL_LOADING, RESET, FIX_HEADING, TONGUE_PNEUMATICS, DESCORE, NO_BACKTRACKSCORING, FILTER_SORT, VISION_FIX} type;
    double v1;
    double v2; 
    bool v3; 
    double v4; 
    bool v5; 
};

using RoutineStep = function<void(AutoDrive&, Odometry&)>;
using Routine     = vector<RoutineStep>;
using Key         = pair<RoutineID, Side>;

static const double wheel_c = M_PI * 0.0508;


static void printOdom(Odometry& odom) {
    double x = odom.getX();
    double y = odom.getY();
    double h = odom.get_headings();

    Controller1.Screen.clearScreen();
    Controller1.Screen.setCursor(1, 1);
    Controller1.Screen.print("x: %.2f", x);
    Controller1.Screen.setCursor(2, 1);
    Controller1.Screen.print("y: %.2f", y);
    Controller1.Screen.setCursor(3, 1);
    Controller1.Screen.print("heading: %.2f", h);
}

static double encoder_ticks(double meters){
    return (meters / wheel_c) * 360; 
}   


static double x_corrected(Odometry& odom) {
    return odom.getX() + err_x; 
}

static double y_corrected(Odometry& odom) {
    return odom.getY() + err_y; 
}

static double heading_corrected(Odometry& odom) {
    return wrapDeg(odom.get_headings() + err_headings); 
}


static void addStraight(Routine& actions, double distance, double v, bool is_motor_running, double speed) {
    actions.push_back([distance, v, is_motor_running, speed](AutoDrive &d, Odometry& odom) {
        stop_mechanism_motors();

        odom.update();
        double x0 = x_corrected(odom);
        double y0 = y_corrected(odom);

        double ticks = encoder_ticks(distance);
        double kP, kD; 

        kP = 0.028; 
        kD = 0.0; 
        d.goStraightPID(-ticks, odom, v, kP, kD, speed, 8, v, is_motor_running);

        odom.update();
        double x1 = x_corrected(odom);
        double y1 = y_corrected(odom);

        double dx = x1 - x0;
        double dy = y1 - y0;

        double th = v * M_PI / 180.0;
        double ux = sin(th), uy = cos(th);
        double px = uy,      py = -ux;

        double forward_actual = dx * ux + dy * uy;
        double lateral_actual = dx * px + dy * py;

        double dist_expected = +distance;

        err_y += (dist_expected - forward_actual);
        err_x += (0.0 - lateral_actual);

        double imuH  = wrapDeg(inertial_sen.rotation(degrees));
        double odomH = wrapDeg(odom.get_headings());

        double hErr = wrapDeg(imuH - odomH);
        err_headings = wrapDeg(err_headings + hErr);


        inspection_optical_sensor_1.setLight(ledState::off);
        inspection_optical_sensor_2.setLight(ledState::off);
        printOdom(odom);
    });
}



static void addBackward(Routine& actions, double distance, double v,  bool is_motor_running, double speed, double filter_ball = true) {
    actions.push_back([distance, v, is_motor_running, speed, filter_ball](AutoDrive &d, Odometry& odom) {
        stop_mechanism_motors(); 
        odom.update();
        double x0 = x_corrected(odom);
        double y0 = y_corrected(odom);

        double ticks = encoder_ticks(distance);
        double kP, kD; 

        kP = 4.9; 
        kD = 0.1; 
        d.goBackwardPID(ticks, odom, v, kP, kD, speed, 8, v, is_motor_running);

        odom.update();
        double x1 = x_corrected(odom);
        double y1 = y_corrected(odom);

        double dx = x1 - x0;
        double dy = y1 - y0;

        double th = v * M_PI / 180.0;
        double ux = sin(th), uy = cos(th);
        double px = uy,      py = -ux;

        double forward_actual = dx * ux + dy * uy;
        double lateral_actual = dx * px + dy * py;

        double dist_expected = -distance;

        err_y += (dist_expected - forward_actual);
        err_x += (0.0 - lateral_actual);

        double imuH  = wrapDeg(inertial_sen.rotation(degrees));
        double odomH = wrapDeg(odom.get_headings());

        double hErr = wrapDeg(imuH - odomH);
        err_headings = wrapDeg(err_headings + hErr);

        inspection_optical_sensor_1.setLight(ledState::off);
        inspection_optical_sensor_2.setLight(ledState::off);
        printOdom(odom);
    });
}


static void addTurnRight(Routine& actions, double angleDeg, Distance type = Distance::LONG_DISTANCE) {
    actions.push_back([angleDeg, type](AutoDrive &d, Odometry& odom) {

        target_heading = target_heading + angleDeg;   

        double kP = 0, kD = 0; 

        // 0.4 and 1 
        if (type == Distance::LONG_DISTANCE)
            kP = 0.45, kD = 16.15;
        else if (type == Distance::SHORT_DISTANCE)
            kP = 0.35, kD = 16.15; 
        
        d.turnToHeadingPD(target_heading, odom, kP, kD, 10, 0.2, 1800, 0.4);

        odom.update();
        double imuH  = wrapDeg(inertial_sen.rotation(degrees));
        double odomH = wrapDeg(odom.get_headings());

        double hErr = wrapDeg(imuH - odomH);
        err_headings = wrapDeg(err_headings + hErr);

        printOdom(odom);
    });
}

static void addTurnLeft(Routine& actions, double angleDeg, Distance type = Distance::LONG_DISTANCE) {
    actions.push_back([angleDeg, type](AutoDrive &d, Odometry& odom) {
        target_heading = target_heading - angleDeg; 
        double kP = 0, kD = 0; 
        if (type == Distance::LONG_DISTANCE)
            kP = 0.25, kD = 7.15;
        else if (type == Distance::SHORT_DISTANCE)
            kP = 0.35, kD = 16.15; 
        
        d.turnToHeadingPD(target_heading, odom, kP, kD, 15, 0.1, 2000, 0.4);

        odom.update();
        double imuH  = wrapDeg(inertial_sen.rotation(degrees));
        double odomH = wrapDeg(odom.get_headings());

        double hErr = wrapDeg(imuH - odomH);
        err_headings = wrapDeg(err_headings + hErr);

        printOdom(odom);
    });
}


static void addFix(Routine& actions,
                   double desired_heading,
                   double kMaxLat = 0.25,   
                   double kMaxFwd = 0.25, int timeOut = 200) {
    actions.push_back([desired_heading, kMaxLat, kMaxFwd, timeOut](AutoDrive &d, Odometry& odom) {
            timer t; t.reset(); 

            double h = inertial_sen.rotation(degrees);
            double hErr = desired_heading - h;

            while (t.time() < timeOut) {
                if (hErr > 0) {
                    RightGroup.setVelocity(10, percent);
                    LeftGroup.setVelocity(15, percent);
                    RightGroup.spin(vex::reverse);
                    LeftGroup.spin(vex::forward);

                } else {
                    RightGroup.setVelocity(15, percent);
                    LeftGroup.setVelocity(10, percent);
                    RightGroup.spin(vex::forward);
                    LeftGroup.spin(vex::reverse);
                }
                wait(20, msec);
            } 
        
            RightGroup.stop(vex::brakeType::brake);
            LeftGroup.stop(vex::brakeType::brake);
            odom.update();
    });
}

static void visionFix(Routine& actions, int timeOutms = 3000, double kP = 4.9) {
    actions.push_back([timeOutms, kP](AutoDrive &d, Odometry& odom) {
        const double imageCenter = 158.0;
        const double offsetX = 10; 
        const double deadbandPx = 4.0;  

        vex::timer t;
        t.reset();
        
        int noObjectCount = 0;  
        bool aligned = false;

        while (t.time(vex::msec) < timeOutms) {
            vision_1.takeSnapshot(TOWER);
            
            // if (vision_1.objectCount <= 0) {
            //     noObjectCount++;
            //     if (noObjectCount > 10) {  
            //         Controller1.Screen.print("Tower lost!");
            //         break;  
            //     }
            //     wait(200, msec);
            //     continue;
            // } else {
            //     Controller1.Screen.print("Tower found!");
            // }

            if (vision_1.largestObject.exists) {
                    Controller1.Screen.print("RED BLOCK found!");
                vex::vision::object tower = vision_1.largestObject;
                double errPx = tower.centerX - (imageCenter + offsetX);

                if (fabs(errPx) <= deadbandPx) {
                    aligned = true;
                    break;  
                }

                double stepDeg = errPx * 0.15; 
                stepDeg = fmax(-5.0, fmin(5.0, stepDeg)); 
                
                double current = inertial_sen.rotation(vex::degrees);
                double target = current - stepDeg;

                d.turnToHeadingPD(target, odom, 0.33, 0.08, 12, 0.05, 1200);
                wait(20, vex::msec);
            }
        }

        if (aligned) {
            Controller1.Screen.print("Aligned with Tower!");
        }
    });
}


static void addTopGoal(Routine& actions, int wait_ms) {
    actions.push_back([wait_ms](AutoDrive &d, Odometry& odom) {
        timer t; t.reset();

        inspection_optical_sensor_1.setLight(ledState::on);
        inspection_optical_sensor_1.setLightPower(50, percent);

        auto runColorSortFor = [&](int duration_ms) {
            timer tt; tt.reset();

            outtake_roller_bot.setVelocity(100, percent);
            outtake_roller_bot.spin(vex::reverse);
            // outtake_roller_top.setVelocity(100, percent);
            // outtake_roller_top.spin(vex::forward);
            wait(100, msec);
            while (tt.time(msec) < duration_ms) {
                if (inspection_optical_sensor_1.isNearObject()) {
                    double hue = inspection_optical_sensor_1.hue();
                    TEAM ball_color = teamFromHue(hue);

                    if (ball_color == my_team) outtakeBall();
                    else if (ball_color == my_opponent) {
                        intakeBall(); 
                    }
                    else intakeBall();
                } else {
                    intakeBall(); 
                }

                wait(10, msec);
            }
        };

        runColorSortFor(wait_ms / 3);

        scoringLowGoal();
        wait(200, msec);

        runColorSortFor(2 * wait_ms / 3);

        odom.update();
        printOdom(odom);

        stop_mechanism_motors();
        inspection_optical_sensor_1.setLight(ledState::off);
    });
}

static void addColorSort(Routine& actions, int wait_ms) {
    actions.push_back([wait_ms](AutoDrive &d, Odometry& odom) {
        timer t; t.reset();
        scoringLowGoal();
        wait(200, msec);
        inspection_optical_sensor_1.setLight(ledState::on); 
        inspection_optical_sensor_1.setLightPower(50, percent);
        while (t.time(msec) < wait_ms) {
            if (inspection_optical_sensor_1.isNearObject()) {
                double hue = inspection_optical_sensor_1.hue();
                TEAM ball_color = teamFromHue(hue);
                if (ball_color == my_opponent) outtakeBall();
                else intakeBall(); 
            } else {
                intakeBall(); 
            }
            wait(10, msec);
        }

        odom.update();
        printOdom(odom);

        stop_mechanism_motors();
        inspection_optical_sensor_1.setLight(ledState::off);
    });
}

static void addTopGoalNoBT(Routine& actions, int wait_ms) {
    actions.push_back([wait_ms](AutoDrive &d, Odometry& odom) {
        timer t; t.reset();
        scoringLowGoal();
        wait(200, msec);
        while (t.time(msec) < wait_ms) {
            // colorSort().rejectBalls();
            roller_intake_top.setVelocity(100, percent);
            roller_intake_top.spin(vex::reverse);

            roller_intake_bot.setVelocity(100, percent);
            roller_intake_bot.spin(vex::reverse);

            outtake_roller_bot.setVelocity(100, percent);
            outtake_roller_bot.spin(vex::reverse);

            roller_tongue.setVelocity(100, percent);
            roller_tongue.spin(vex::reverse);

            outtake_roller_top.setVelocity(100, percent);
            outtake_roller_top.spin(vex::reverse);
            wait(10, msec);
        }

        odom.update();
        printOdom(odom);

        stop_mechanism_motors();
        inspection_optical_sensor_1.setLight(ledState::off);
    });
}
static void addMiddleGoal(Routine& actions, double wait_time) {
    actions.push_back([wait_time](AutoDrive &d, Odometry& odom) {
        timer t; t.reset(); 
        while (t.time(msec) < wait_time) {
            scoringMidGoal(); 
            wait(10, msec);
        }
        odom.update();
        printOdom(odom);
    });
}

static void addLowGoal(Routine& actions, double wait_time) {
    actions.push_back([wait_time](AutoDrive &d, Odometry& odom) {
        timer t; t.reset(); 
        while (t.time(msec) < wait_time) {
            scoringLowGoal();
            wait(10, msec);
        }
        odom.update();
        printOdom(odom);
    });
}

static void addBallLoading(Routine& actions, int wait_time_ms) {
    actions.push_back([wait_time_ms](AutoDrive& d, Odometry& odom) {
        timer t; t.reset();
        while (t.time(msec) < wait_time_ms) {
            colorSort().rejectBalls();

            // roller_intake_bot.stop(brakeType::hold);

            outtake_roller_bot.stop(brakeType::hold);
            outtake_roller_top.stop(brakeType::coast);

            roller_intake_top.setVelocity(100, percent);
            roller_intake_top.spin(vex::reverse);

            roller_intake_bot.setVelocity(100, percent);
            roller_intake_bot.spin(vex::reverse);

            roller_tongue.setVelocity(100, percent);
            roller_tongue.spin(vex::reverse);
            
            LeftGroup.setVelocity(10, percent);
            RightGroup.setVelocity(10, percent);

            LeftGroup.spin(vex::reverse);
            RightGroup.spin(vex::reverse);
            wait(10, msec);
        }

        odom.update();
        printOdom(odom);
        stop_mechanism_motors(); 
    });
}


static void addMotorStop(Routine& actions) {
    actions.push_back([](AutoDrive &d, Odometry& odom) {
        stop_mechanism_motors();  
        pneu_descore.set(false);
        pneu_tongue.set(true), 
        inspection_optical_sensor_1.setLight(ledState::off);
        inspection_optical_sensor_2.setLight(ledState::off);
        odom.update();
        printOdom(odom);
    });
}

static void tongue_pneumatics(Routine& actions, bool pneumatics) {
    actions.push_back([pneumatics](AutoDrive &d, Odometry& odom) {
        pneu_tongue.set(pneumatics);
        pneu_descore.set(!pneumatics);
    });
}

static void resetOdom(Routine& actions) {
    actions.push_back([](AutoDrive &d, Odometry& odom) {
        err_x = 0; 
        err_y = 0; 
        err_headings = 0; 
        target_heading = wrapDeg(inertial_sen.rotation(degrees)); 
    });   
}
static Routine buildRoutine(const vector<Step>& steps) {
    Routine actions;
    for (const auto &s : steps) {
        switch (s.type) {
            case Step::STRAIGHT:      addStraight(actions, s.v1, s.v2, s.v3, s.v4); break;
            case Step::BACKWARD:      addBackward(actions, s.v1, s.v2, s.v3, s.v4); break;
            case Step::TURN_LEFT:     addTurnLeft(actions, s.v1); break;
            case Step::TURN_RIGHT:    addTurnRight(actions, s.v1); break;
            case Step::TOP_GOAL:      addTopGoal(actions, s.v1); break;
            case Step::FILTER_SORT:      addColorSort(actions, s.v1); break;
            case Step::MIDDLE_GOAL:      addMiddleGoal(actions, s.v1); break;
            case Step::LOW_GOAL:      addLowGoal(actions, s.v1); break;
            case Step::STOP:          addMotorStop(actions); break;
            case Step::BALL_LOADING:  addBallLoading(actions, s.v1); break;
            case Step::FIX_HEADING:           addFix(actions, s.v2); break;
            case Step::RESET:          resetOdom(actions); break; 
            case Step::TONGUE_PNEUMATICS: tongue_pneumatics(actions, s.v3); 
            case Step::NO_BACKTRACKSCORING: addTopGoalNoBT(actions, s.v1); break; 
            case Step::VISION_FIX: visionFix(actions, s.v1); break; 
        }
    }
    return actions;
}

// static vector<Step> skills = {
//     {Step::STRAIGHT, 1.02, 1950, false, 20},
//     {Step::TURN_LEFT, 90, Distance::LONG_DISTANCE}, 
//     {Step::TONGUE_PNEUMATICS, 0, 0, true},
//     {Step::STRAIGHT, 0.31, 1300, false, 22},
//     {Step::BALL_LOADING, 1000}, 
//     {Step::BACKWARD, 0.31, 300, false, 22},
//     {Step::STRAIGHT, 0.31, 650, false, 22},
//     {Step::BALL_LOADING, 800}, 
//     {Step::TONGUE_PNEUMATICS, 0, 0, false},
//     {Step::BACKWARD, 0.5, 1000, false, 20},    
//     {Step::TURN_RIGHT, 48, Distance::LONG_DISTANCE}, 
//     {Step::BACKWARD, 1.02, 1300, false, 20}, 
//     {Step::TURN_LEFT, 45, Distance::LONG_DISTANCE}, 
//     {Step::BACKWARD, 0.31, 2200, false, 30},
//     {Step::TURN_LEFT, 90, Distance::LONG_DISTANCE}, 
//     {Step::BACKWARD, 0.31, 1000, false, 22},
//     {Step::TURN_LEFT, 90, Distance::LONG_DISTANCE}, 
//     {Step::BACKWARD, 0.5, 1000, false, 20},
//     {Step::NO_BACKTRACKSCORING, 1000},
//     {Step::NO_BACKTRACKSCORING, 1000},
//     {Step::TONGUE_PNEUMATICS, 0, 0, true},
//     {Step::STRAIGHT, 0.31, 2000, false, 22},
//     {Step::BALL_LOADING, 1000}, 
//     {Step::BACKWARD, 0.31, 300, false, 22},
//     {Step::STRAIGHT, 0.31, 650, false, 22},
//     {Step::BALL_LOADING, 800}, 
//     {Step::BACKWARD, 0.5, 2000, false, 20},
//     {Step::NO_BACKTRACKSCORING, 1000},
//     {Step::NO_BACKTRACKSCORING, 1000},
//     {Step::TONGUE_PNEUMATICS, 0, 0, false},
//     {Step::STRAIGHT, 0.31, 300, false, 22},
//     {Step::TURN_RIGHT, 90, Distance::LONG_DISTANCE}, 
//     {Step::STRAIGHT, 0.31, 2850, false, 35},
//     {Step::TURN_LEFT, 90, Distance::LONG_DISTANCE}, 
//     {Step::TONGUE_PNEUMATICS, 0, 0, true},
//     {Step::STRAIGHT, 0.31, 1500, false, 22},
//     {Step::BALL_LOADING, 1000}, 
//     {Step::BACKWARD, 0.31, 300, false, 22},
//     {Step::STRAIGHT, 0.31, 700, false, 22},
//     {Step::BALL_LOADING, 1000}, 
//     {Step::BACKWARD, 0.31, 300, false, 22},
//     {Step::STRAIGHT, 0.31, 650, false, 22},
//     {Step::BALL_LOADING, 1000},
//     {Step::BACKWARD, 0.5, 2000, false, 20},
//     {Step::NO_BACKTRACKSCORING, 1000},
//     {Step::NO_BACKTRACKSCORING, 1000},
// };

// static vector<Step> regular_routine_1 = {
//     {Step::STRAIGHT, 1.02, 1960, false, 20},
//     {Step::TURN_LEFT, 85, Distance::LONG_DISTANCE}, 
//     {Step::TONGUE_PNEUMATICS, 0, 0, true},
//     {Step::STRAIGHT, 0.31, 1000, true, 22},
//     {Step::BALL_LOADING, 500}, 
//     {Step::BACKWARD, 0.31, 150, true, 22},
//     {Step::STRAIGHT, 0.31, 400, true, 22},
//     {Step::BALL_LOADING, 300}, 
//     {Step::BACKWARD, 0.5, 1000, true, 20},
//     {Step::VISION_FIX, 1000}, 
//     {Step::BACKWARD, 0.5, 1000, false, 20},
//     {Step::FIX_HEADING, 90},
//     {Step::BACKWARD, 0.5, 200, false, 20},
//     {Step::NO_BACKTRACKSCORING, 775},
//     {Step::STRAIGHT, 0.31, 500, true, 22},
//     {Step::TURN_LEFT, 30, Distance::LONG_DISTANCE}, 
//     {Step::NO_BACKTRACKSCORING, 850},
//     {Step::TURN_RIGHT, 22.5, Distance::LONG_DISTANCE}, 
//     // {Step::VISION_FIX, 700}, 
//     {Step::STRAIGHT, 0.31, 800, true, 22},
//     {Step::BALL_LOADING, 1000}, 
//     {Step::BACKWARD, 0.5, 1000, true, 20},
//     {Step::VISION_FIX, 1500}, 
//     {Step::BACKWARD, 0.5, 1000, false, 20},
//     {Step::FIX_HEADING, 90},
//     {Step::BACKWARD, 0.5, 200, false, 20},
//     {Step::NO_BACKTRACKSCORING, 2000},
//     {Step::STRAIGHT, 1.02, 700, false, 20}, 
//     {Step::TURN_RIGHT, 60, Distance::LONG_DISTANCE}, 
//     {Step::BACKWARD, 0.31, 910, false, 22},
//     {Step::TURN_LEFT, 65, Distance::LONG_DISTANCE}, 
//     {Step::BACKWARD, 0.5, 800, false, 35},
//     {Step::STOP, 0},
// };
static vector<Step> regular_routine_1 = {
    {Step::STRAIGHT, 0.80, 3000, false, 60},
    // {Step::TURN_LEFT, 87, Distance::LONG_DISTANCE},
};

// static vector<Step> regular_routine_1 = {
//     {Step::STRAIGHT, 0.98, 1500, false, 60},
//     {Step::TURN_LEFT, 87, Distance::LONG_DISTANCE},
// };
static vector<Step> regular_routine_2 = {
    {Step::STRAIGHT, 1.02, 1950, false, 20},
    {Step::TURN_LEFT, 85, Distance::LONG_DISTANCE}, 
    {Step::TONGUE_PNEUMATICS, 0, 0, true},
    {Step::STRAIGHT, 0.31, 1300, true, 22},
    {Step::BALL_LOADING, 1000}, 
    {Step::BACKWARD, 0.31, 600, false, 15}, 
    {Step::STRAIGHT, 0.31, 850, false, 15}, 
    {Step::BALL_LOADING, 700}, 
    // {Step::BACKWARD, 0.5, 1000, false, 20},
    // {Step::FIX_HEADING, -90},
    {Step::BACKWARD, 0.5, 2000, false, 20},
    {Step::NO_BACKTRACKSCORING, 2000},
    {Step::STRAIGHT, 1.02, 450, false, 20},
    {Step::TURN_RIGHT, 38.75, Distance::LONG_DISTANCE}, 
    {Step::BACKWARD, 1.02, 2100, false, 20},
    {Step::FIX_HEADING, -44},
    {Step::BACKWARD, 1.02, 200, false, 20},
    {Step::MIDDLE_GOAL, 2500}, 
    {Step::STRAIGHT, 1.02, 1400, false, 20},
    {Step::TURN_LEFT, 50, Distance::LONG_DISTANCE}, 
    {Step::BACKWARD, 0.31, 1900, false, 15}, 
    {Step::STOP, 0},
};

// static vector<Step> CPSLO_R_advanced = {
//     {Step::STRAIGHT, 1.02, 1950, false, 20},
//     {Step::TURN_LEFT, 85, Distance::LONG_DISTANCE}, 
//     {Step::TONGUE_PNEUMATICS, 0, 0, true},
//     {Step::STRAIGHT, 0.31, 1300, true, 22},
//     {Step::BALL_LOADING, 800}, 
//     {Step::BACKWARD, 0.31, 600, false, 15}, 
//     {Step::STRAIGHT, 0.31, 850, false, 15}, 
//     {Step::BALL_LOADING, 1250}, 
//     {Step::BACKWARD, 0.5, 1000, false, 20},
//     {Step::FIX_HEADING, -90.5},
//     {Step::BACKWARD, 0.5, 1000, false, 20},
//     {Step::NO_BACKTRACKSCORING, 2000},
//     {Step::STRAIGHT, 1.02, 500, false, 20},
//     {Step::TURN_RIGHT, 60, Distance::LONG_DISTANCE}, 
//     {Step::BACKWARD, 1.02, 700, false, 20},
//     {Step::TURN_LEFT, 68, Distance::LONG_DISTANCE}, 
//     {Step::BACKWARD, 1.02, 1300, false, 20},
//     {Step::STOP, 0},
// };

static vector<Step> skills = {
    {Step::STRAIGHT, 1.02, 1950, false, 20},
    {Step::TURN_LEFT, 85, Distance::LONG_DISTANCE}, 
    {Step::TONGUE_PNEUMATICS, 0, 0, true},
    {Step::STRAIGHT, 0.31, 1300, true, 22},
    {Step::BALL_LOADING, 800}, 
    {Step::BACKWARD, 0.31, 600, false, 15}, 
    {Step::STRAIGHT, 0.31, 850, false, 15}, 
    {Step::BALL_LOADING, 500}, 
    {Step::BACKWARD, 0.5, 1000, false, 20},
    {Step::FIX_HEADING, -90.5},
    {Step::TURN_RIGHT, 90, Distance::LONG_DISTANCE}, 
    {Step::BACKWARD, 0.31, 700, false, 15}, 
    {Step::TURN_LEFT, 90, Distance::LONG_DISTANCE}, 
    {Step::BACKWARD, 0.31, 2100, false, 35},
    {Step::TURN_LEFT, 90, Distance::LONG_DISTANCE}, 
    {Step::BACKWARD, 0.31, 700, false, 15}, 
    {Step::TURN_RIGHT, 90, Distance::LONG_DISTANCE}, 
    {Step::NO_BACKTRACKSCORING, 3500},
    {Step::STOP, 0},
};

static map<Key, Routine> routineId() {
    map<Key, Routine> my_routine;
    my_routine[{RoutineID::R0, RIGHT}] = buildRoutine(regular_routine_1);

    return my_routine;
}

static void runRoutine(const map<Key, Routine>& all, RoutineID id, Side s, AutoDrive& d) {
    Key k{id, s};
    auto it = all.find(k);
    if (it == all.end()) return;

    Odometry odom; 
    
    for (auto& step : it->second) {
        step(d, odom);
        wait(20, msec);
    }
}

#endif