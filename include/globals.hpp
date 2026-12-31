// globals.hpp
#pragma once
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/motors.hpp"
#include <initializer_list>
#include <memory_resource>
#include <unordered_map>
#include <vector>


// ============================================================
// FEATURE FLAGS
// ============================================================
// Set to 0 to fully disable the RCL (distance-sensor wall) localization
// system at compile time. When off, none of the RCL sensors/task get
// built, and odometry falls back to the tracking wheels instead.
#define RCL_ENABLED 0

#if RCL_ENABLED
#include "RclTracking.hpp"
#endif


enum TuneType { ANGULAR, LATERAL };

struct TuneJob {
    TuneType type;
    int target;
};

void tuneAll(std::initializer_list<TuneJob> jobs);
void benchmarkTurns();

// Declare chassis so other files can use it
extern lemlib::Chassis chassis;
extern lemlib::ControllerSettings linearController;
extern lemlib::ControllerSettings angularController;
extern lemlib::ControllerSettings angularControllerU40;
extern lemlib::ControllerSettings angularControllerO100;
extern pros::Controller controller;


extern pros::Motor leftLiftMotor;
extern pros::Motor rightLiftMotor;
extern pros::MotorGroup lift;


extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;
extern pros::Motor clawMotor;
extern pros::Motor toggle;
extern pros::Distance leftDist;
extern pros::Distance rightDist;
extern pros::Distance backDist;
extern pros::Imu imu;

#if RCL_ENABLED
extern RclSensor rightRcl;
extern RclSensor leftRcl;
extern RclSensor backRcl;
extern RclTracking RclMain;
#endif


// helpers.cpp
extern void intake();
extern void moveWithVoltage(int left, int right);
extern void stoptake();
extern void stopDrive();
extern void score(int speed);
extern void stopArm();
extern double distanceResetX(bool right, int wallOffset);
extern double distanceResetX(bool right, double x, double heading);
extern double distanceResetY(int wallOffset);
extern double distanceResetY(int y, double heading);
extern void pidTuneAngular(int target);

// steering gains for moveToPose (turns, swings and moveToPoint use turnGainTable below)
inline float angular_kp = 2.4;
inline float angular_ki = 0.0;
inline float angular_kd = 22;
inline float angular_kpU40 = 4.35;
inline float angular_kiU40 = 0.0;
inline float angular_kdU40 = 21.5;


/* 
Angle	Kp	Ki	Kd	Settle (ms)	Error (°)	Misses (of 3)
10	4.5	0.018	6	540	0.87	1
20	3	0	6	573	0.69	1
30	3	0	11.5	320	0.43	0
40	3	0	14.5	647	0.72	1
45	3	0	14.5	663	0.54	1
60	3	0.006	17	410	0.81	0
75	2.5	0	13.5	450	0.37	0
90	2.4	0.0028	13.5	860	0.89	1
105	2.3	0.0318	13.5	743	1.06	1
120	2.3	0.0198	13.6	760	0.78	1
135	2.3	0.0238	14	810	0.84	1
150	2.3	0.0706	15.3	803	1.08	1
165	3	0.0218	22.4	670	0.37	0
175	3	0.0218	22.4	untested	untested	untested
*/

// Gains LemLib uses for every turnToHeading / turnToPoint, by how far the robot has to turn.
// Between two angles it blends their gains in a straight line. Passing .angularConstants to a turn overrides this.
// kP is from the table above; kD is a bit higher so turns stop overshooting.
// push: extra power that finishes a turn which stopped more than 0.8 degrees off.
inline const std::pmr::unordered_map<float, std::pmr::vector<float>> turnGainTable = {
    // angle, {kP, kI, kD, anti windup, push}
    {10, {4.45, 0.04, 6.5, 3, 20}},
    {20, {3.15, 0.03, 6.5, 3, 20}},
    {30, {3.15, 0.03, 12.6, 3, 20}},
    {40, {3.15, 0.03, 15.8, 5, 20}},
    {45, {3.15, 0.03, 15.8, 5, 20}},
    {60, {3.16, 0.03, 19.2, 5, 20}},
    {75, {2.71, 0.03, 15.4, 5, 20}},
    {90, {2.63, 0.03, 15.4, 5, 20}},
    {105, {2.551, 0.03, 15.4, 5, 20}},
    {120, {2.55, 0.06, 15.6, 5, 20}},
    {135, {2.55, 0.06, 16.8, 5, 20}},
    {150, {2.75, 0.06, 18.8, 5, 20}},
    {165, {3.35, 0.05, 25, 5, 20}},
    {179, {3.35, 0.05, 25.8, 5, 20}},
};

extern void tune_kp(int target, int& oscillation);
extern void tune_ki(int target, int& oscillation);
extern void tune_kd(int target, int& oscillation);

inline int maxRpm(pros::AbstractMotor& m) {
    switch (m.get_gearing()) {
        case pros::MotorGears::red:   return 100;
        case pros::MotorGears::green: return 200;
        case pros::MotorGears::blue:  return 600;
        default: return 200;
    }
}

// percent is 0-100, treated as "percent of this specific motor's max RPM"
inline void moveToPercent(pros::AbstractMotor& m, double position, int percent) {
    m.move_absolute(position, (percent * maxRpm(m)) / 100);
}


double getLiftPosition();

extern bool intaking;
extern bool armMoving;
extern void liftTo(double position, uint32_t timeout = 900);
extern void stopLift();

extern const int PTO_MOTOR_PORT;                // negative means reversed; sign that runs the intake in
extern const char PTO_PISTON_PORT;
extern const bool PTO_COMBINED_WHEN_EXTENDED; // piston extended = both motors on the cascade
extern const int PTO_FOLLOW_SIGN;                // -1 if ptoMotor must spin opposite liftMotor to also push the cascade up
extern const uint32_t PTO_SWITCH_MS;
  

// Starting pose: claw is physically in LOAD, but the cascade string is unwound.
// After the match starts, wind the cascade to the previous STOW motor target.
// !TODO
inline constexpr double CASCADE_MAX_POS = 2000;
inline constexpr double CASCADE_MIN_POS = 0;


// Retained scoring targets from the old SCORE_GRID: SCORE_GRID[1] was 400.
// The higher target preserves the old +30 motor-degree offset. Calibrate on robot.
inline constexpr double CASCADE_PICKUP_POS = 30; 
constexpr double SCORE_LOW_POS = 180-60;
constexpr double SCORE_HIGH_POS = 600;
constexpr double ROT_BUFFER = 275;
constexpr double ROT_STACK_SIZE = 325;

inline constexpr double CASCADE_PICKUP_POS_DIST = 0.314; 
constexpr double SCORE_LOW_POS_DIST = 3;
constexpr double SCORE_HIGH_POS_DIST = 600;
constexpr double DIST_BUFFER = 8;
