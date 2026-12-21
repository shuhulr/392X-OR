// globals.hpp
#pragma once
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "pros/adi.hpp"
#include "pros/distance.hpp"
#include "pros/motors.hpp"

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
extern pros::adi::Pneumatics toggler;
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

inline double angular_kp = 2.1;
inline double angular_ki = 0.05;
inline double angular_kd = 10;
inline double angular_kpU40 = 4.35;
inline double angular_kiU40 = 0.0;
inline double angular_kdU40 = 21.5;
inline double angular_kpO100 = 3.2;
inline double angular_kiO100 = 0.1;
inline double angular_kdO100 = 24;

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
inline constexpr double CASCADE_PICKUP_POS = 0; 
constexpr double SCORE_LOW_POS = 180;
constexpr double SCORE_HIGH_POS = 600;
constexpr double ROT_BUFFER = 200;
constexpr double ROT_STACK_SIZE = 275;

inline constexpr double CASCADE_PICKUP_POS_DIST = 0.314; 
constexpr double SCORE_LOW_POS_DIST = 3;
constexpr double SCORE_HIGH_POS_DIST = 600;
constexpr double DIST_BUFFER = 8;
