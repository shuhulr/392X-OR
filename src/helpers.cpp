#include "globals.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/pose.hpp"
#include "pros/misc.h"
#include "pros/rtos.hpp"
#include <cstdio>
#include <algorithm>
#include <cmath>
#include <cstdio>


bool armMoving = false;





void moveWithVoltage(int left, int right) {
    leftMotors.move_voltage(left * 12000 / 127);
    rightMotors.move_voltage(right * 12000 / 127);
}

void stopDrive() {
    leftMotors.move_voltage(0);
    rightMotors.move_voltage(0);
}

void intake() {
    clawMotor.move(127);
}

void stoptake() {
    clawMotor.move(-128);

    pros::Task([] {
        pros::delay(750);
        clawMotor.move_voltage(0);
    });
}
// outtake/score at a given speed (negative to reverse). Adjust if scoring
// should behave differently than just running the intake backwards.



double distanceResetX(bool right, int wallOffset) {
    double angleDistanceX = (((right ? rightDist.get() : leftDist.get()) + (right ? 3.1 : -3.1) * sin(lemlib::degToRad(chassis.getPose().theta))) / 25.4) + 5.1;
    double finalDistanceX = angleDistanceX * cos(lemlib::degToRad(chassis.getPose().theta - wallOffset));
    return fabs(finalDistanceX);
}

double distanceResetX(bool right, double x, double heading) {
    double angleDistanceX = ((right ? x - 3.1 * sin(lemlib::degToRad(heading)) : x) / 25.4) + 4.1;
    double finalDistanceX = angleDistanceX * cos(lemlib::degToRad(heading));
    return fabs(finalDistanceX);
}

double distanceResetY(int wallOffset) {
    double angleDistanceY = ((backDist.get() + 3.5 * sin(lemlib::degToRad(chassis.getPose().theta))) / 25.4) + 7;
    double finalDistanceY = angleDistanceY * cos(lemlib::degToRad(chassis.getPose().theta - wallOffset));
    double pitchCorrected = finalDistanceY * cos(lemlib::degToRad(imu.get_pitch()));
    return fabs(pitchCorrected);
}

double distanceResetY(int y, double heading) {
    double angleDistanceY = (y / 25.4) + 4.8;
    double finalDistanceY = angleDistanceY * cos(lemlib::degToRad(heading));
    return fabs(finalDistanceY);
}

float tune_angular_kp;
float tune_angular_ki;
float tune_angular_kd;
float startiSmall = 3.0;
float startiBig = 5.0;
float startiLateral = 2.0;

constexpr double DEADBand = 0.5;
constexpr double MIN_STEP = 0.001;

double kpStep = 0.1;
double kdStep = 2;
double kiStep = 0.005;

float lateral_kp;
float lateral_ki;
float lateral_kd;

constexpr double LATERAL_DEADBAND = DEADBand / 2.0;

bool lateralForward = true;


// Detect oscillations using a deadband
void updateOscillation(double currError, double& prevError,
                       int& oscillation, int& prevSide) {

    int currSide = 0;

    if (currError > DEADBand) {
        currSide = 1;
    } else if (currError < -DEADBand) {
        currSide = -1;
    }

    if (currSide != 0) {
        if (prevSide != 0 && currSide != prevSide) {
            oscillation++;
        }

        prevSide = currSide;
    }

    prevError = currError;
}

void updateLateralOscillation(
    double currError,
    double& prevError,
    int& oscillation,
    int& prevSide
) {
    int currSide = 0;

    if (currError > LATERAL_DEADBAND) {
        currSide = 1;
    } else if (currError < -LATERAL_DEADBAND) {
        currSide = -1;
    }

    if (currSide != 0) {
        if (prevSide != 0 && currSide != prevSide) {
            oscillation++;
        }

        prevSide = currSide;
    }

    prevError = currError;
}


// Sample angular PID response
void sampleTurn(int target, int& oscillation, double& currError) {

    chassis.setPose(0, 0, 0);

    oscillation = 0;

    double prevError = lemlib::angleError(
        target, chassis.getPose().theta, false
    );

    int prevSide = 0;

    if (prevError > DEADBand) prevSide = 1;
    else if (prevError < -DEADBand) prevSide = -1;

    chassis.turnToHeading(
        target,
        1000,
        {
            .angularConstants = {
                tune_angular_kp,
                tune_angular_ki,
                tune_angular_kd,
                target <= 30 ? startiSmall : startiBig
            }
        },
        true
    );

    while (chassis.isInMotion()) {

        currError = lemlib::angleError(
            target, chassis.getPose().theta, false
        );

        updateOscillation(
            currError, prevError, oscillation, prevSide
        );

        pros::delay(10);
    }

    currError = lemlib::angleError(
        target, chassis.getPose().theta, false
    );
    pros::delay(100);
}

void sampleLateral(int target, int& oscillation, double& currError) {

    chassis.setPose(0, 0, 0);

    oscillation = 0;

    const bool forwards = lateralForward;
    const double destination = forwards ? target : -target;

    double prevError = destination - chassis.getPose().y;
    int prevSide = 0;

    if (prevError > LATERAL_DEADBAND) prevSide = 1;
    else if (prevError < -LATERAL_DEADBAND) prevSide = -1;

    chassis.moveToPoint(
        0,
        destination,
        1200,
        {
            .forwards = forwards,
            .maxSpeed = 127,
            .earlyExitRange = 0,
            .lateralConstants = {
                lateral_kp,
                lateral_ki,
                lateral_kd,
                2
            }
        },
        true
    );

    while (chassis.isInMotion()) {

        currError = destination - chassis.getPose().y;

        updateLateralOscillation(
            currError, prevError, oscillation, prevSide
        );

        pros::delay(10);
    }

    currError = destination - chassis.getPose().y;

    lateralForward = !lateralForward;
    pros::delay(100);
}

void logPID(int target, double error, int oscillation) {
    printf("\n%d,%.4f,%.4f,%.4f,%.4f,%d\n",
        target,
        tune_angular_kp,
        tune_angular_ki,
        tune_angular_kd,
        error,
        oscillation
    );
}


// Tune Kp
void tune_kp(int target, int& oscillation, int& correct) {

    double currError = 0;

    sampleTurn(target, oscillation, currError);
    logPID(target, currError, oscillation);

    if (oscillation == 0) {

        tune_angular_kp += kpStep;
        correct = 0;

    } else if (oscillation > 1) {

        double adjustment = std::min(
            0.05 * oscillation,
            0.25
        );

        tune_angular_kp -= adjustment;
        correct = 0;

    } else {

        correct++;
    }
}


// Tune Kd
void tune_kd(int target, int& oscillation, int& correct) {

    double currError = 0;

    sampleTurn(target, oscillation, currError);
    logPID(target, currError, oscillation);

    if (tune_angular_kd > 10) {
        kdStep = 0.5;
    } else if (tune_angular_kd > 5) {
        kdStep = 3;
    } else {
        kdStep = 3;
    }

    if (oscillation > 0) {

        tune_angular_kd += kdStep;
        correct = 0;

    } else if (fabs(currError) > 1.5) {

        tune_angular_kd -= kdStep * 0.2;
        correct = 0;

    } else {

        correct++;
    }

}


// Sum of error sizes over the current passing Ki streak
double streakErrorSum = 0;

// Tune Ki
void tune_ki(int target, int& oscillation, int& correct) {

    double currError = 0;

    sampleTurn(target, oscillation, currError);
    logPID(target, currError, oscillation);

    if (fabs(currError) > 1 && tune_angular_ki < 0.3) {

        tune_angular_ki += kiStep;
        correct = 0;

    } else if (oscillation > 0) {

        tune_angular_ki -= kiStep * 0.5;
        correct = 0;

        if (tune_angular_ki < 0) {
            tune_angular_ki = 0;
        }

    } else {

        correct++;
        streakErrorSum += fabs(currError);
    }

    if (correct == 0) {
        kiStep = std::max(kiStep * 0.8, MIN_STEP);
        streakErrorSum = 0;
    }
}



// Main angular PID tuner
void pidTuneAngular(int target) {
    printf("START,%d\n", target);


    int oscillation = 0;
    tune_angular_kp = 3;
    tune_angular_ki = 0;
    tune_angular_kd = 0;

    kpStep = 0.1;
    kdStep = 0.5;
    kiStep = 0.1;

    int correct = 0;

    // Tune Kp
    do {
        tune_kp(target, oscillation, correct);

        printf(
            "\nkp: %.3f, ki: %.3f, kd: %.3f\n",
            tune_angular_kp,
            tune_angular_ki,
            tune_angular_kd
        );

    } while (correct < 3);


    correct = 0;

    // Tune Kd
    do {
        tune_kd(target, oscillation, correct);

        printf(
            "kp: %.3f, ki: %.3f, kd: %.3f\n",
            tune_angular_kp,
            tune_angular_ki,
            tune_angular_kd
        );

    } while (correct < 3);


    correct = 0;
    streakErrorSum = 0;

    // Tune Ki
    do {
        tune_ki(target, oscillation, correct);

        printf(
            "kp: %.3f, ki: %.3f, kd: %.3f\n",
            tune_angular_kp,
            tune_angular_ki,
            tune_angular_kd
        );

    } while (correct < 3);

    printf("\nTarget,Kp,Ki,Kd,AvgError\n");
    printf("%d,%.4f,%.4f,%.4f,%.4f\n",
        target,
        tune_angular_kp,
        tune_angular_ki,
        tune_angular_kd,
        streakErrorSum / correct
    );
    fflush(stdout);
}

void logLateralPID(int target, double error, int oscillation) {
    printf("\nLATERAL,%d,%.4f,%.4f,%.4f,%.4f,%d\n",
        target,
        lateral_kp,
        lateral_ki,
        lateral_kd,
        error,
        oscillation
    );

    fflush(stdout);
}

void tune_lateral_kp(int target, int& oscillation, int& correct) {

    double currError = 0;

    sampleLateral(target, oscillation, currError);
    logLateralPID(target, currError, oscillation);

    if (oscillation == 0) {

        lateral_kp += kpStep;
        correct = 0;

    } else if (oscillation > 1) {

        double adjustment = std::min(
            0.05 * oscillation,
            0.25
        );

        lateral_kp -= adjustment;
        correct = 0;

    } else {

        correct++;
    }
}


void tune_lateral_kd(int target, int& oscillation, int& correct) {

    double currError = 0;

    sampleLateral(target, oscillation, currError);
    logLateralPID(target, currError, oscillation);

    if (lateral_kd > 10) {
        kdStep = 0.5;
    } else if (lateral_kd > 5) {
        kdStep = 1;
    } else {
        kdStep = 2;
    }

    if (oscillation > 0) {

        lateral_kd += kdStep;
        correct = 0;

    } else if (fabs(currError) > 1.5) {

        lateral_kd -= kdStep * 0.2;
        correct = 0;

    } else {

        correct++;
    }
}


void tune_lateral_ki(int target, int& oscillation, int& correct) {

    double currError = 0;

    sampleLateral(target, oscillation, currError);
    logLateralPID(target, currError, oscillation);

    if (fabs(currError) > 1 && lateral_ki < 0.3) {

        lateral_ki += kiStep;
        correct = 0;

    } else if (oscillation > 0) {

        lateral_ki -= kiStep * 0.5;
        correct = 0;

        if (lateral_ki < 0) {
            lateral_ki = 0;
        }

    } else {

        correct++;
    }

    if (correct == 0) {
        kiStep = std::max(kiStep * 0.8, MIN_STEP);
    }
}

void tunePIDLateral(int target) {

    printf("START_LATERAL,%d\n", target);
    fflush(stdout);

    int oscillation = 0;

    lateral_kp = 3;
    lateral_ki = 0;
    lateral_kd = 0;

    kpStep = 0.1;
    kdStep = 0.5;
    kiStep = 0.01;

    lateralForward = true;

    int correct = 0;

    // Tune Kp
    do {
        tune_lateral_kp(target, oscillation, correct);
    } while (correct < 2);

    correct = 0;

    // Tune Kd
    do {
        tune_lateral_kd(target, oscillation, correct);
    } while (correct < 2);

    correct = 0;

    // Tune Ki
    do {
        tune_lateral_ki(target, oscillation, correct);
    } while (correct < 2);


    printf("\nType,Kp,Ki,Kd\n");
    printf("FINAL_LATERAL,%.4f,%.4f,%.4f\n",
        lateral_kp,
        lateral_ki,
        lateral_kd
    );
    fflush(stdout);
}


void tuneAll(std::initializer_list<TuneJob> jobs) {
    int total = jobs.size();
    int i = 0;

    while (i < total) {
        TuneJob job = jobs.begin()[i];

        printf("\n[%d/%d] %s %d. A = run, Y = skip, B = back.\n",
               i + 1, total,
               job.type == ANGULAR ? "ANGULAR" : "LATERAL",
               job.target);
        fflush(stdout);

        // ignore presses made before this prompt
        controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A);
        controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y);
        controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B);

        while (true) {
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
                pros::delay(500); // time to get your hands clear
                if (job.type == ANGULAR) {
                    pidTuneAngular(job.target);
                } else {
                    tunePIDLateral(job.target);
                }
                i++;
                break;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
                i++;
                break;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
                if (i > 0) {
                    i--;
                } else {
                    printf("Already at the first one.\n");
                    fflush(stdout);
                }
                break;
            }
            pros::delay(20);
        }
    }
    printf("\nALL DONE\n");
    fflush(stdout);
}

void benchmarkTurns() {
    struct GainSet { int target; float kp, ki, kd; };
    static const GainSet sets[] = {
        {10,4.5,0,6}, {10,4.5,0.018,6},
        {20,3,0,6},
        {30,3,0,11.5}, {30,3,0.018,13},
        {40,3,0,14.5}, {40,3,0.01,15.5},
        {45,3,0.0018,15.5}, {45,3,0,14.5},
        {60,2.8,0,15}, {60,3,0.006,17},
        {75,2.6,0.0028,14.5}, {75,2.5,0,13.5},
        {90,2.4,0.0295,14.5}, {90,2.2,0.045,13.6}, {90,2.4,0.0028,13.5}, {90,2.3,0.0148,13},
        {105,2.3,0.0577,14.1}, {105,2.4,0.0339,14.4}, {105,2.3,0.0318,13.5},
        {120,2.2,0.0477,13.4}, {120,2.3,0.0198,13.6},
        {135,2.3,0.0238,14}, {135,2.2,0.0747,13.5},
        {150,2.2,0.0544,13.5}, {150,2.3,0.0706,15.3},
        {165,3,0.0218,22.4}, {165,3,0.3362,23.4},
        {175,3,0.2361,18.4}, {175,3,0.1952,18}
    };

    printf("\ntarget,kp,ki,kd,settleMs,error,misses\n");

    for (const GainSet& s : sets) {
        float totalTime = 0, totalError = 0;
        int misses = 0;

        for (int run = 0; run < 3; run++) {
            chassis.setPose(0, 0, 0);
            uint32_t start = pros::millis();
            uint32_t lastOutside = start;
            float error = s.target;

            chassis.turnToHeading(s.target, 1000,
                {.angularConstants = {s.kp, s.ki, s.kd,
                    s.target <= 30 ? startiSmall : startiBig}},
                true);

            // watch a bit past the timeout to catch coasting
            while (pros::millis() - start < 1200) {
                error = lemlib::angleError(s.target, chassis.getPose().theta, false);
                if (fabs(error) > 1.0) lastOutside = pros::millis();
                pros::delay(10);
            }

            totalTime += lastOutside - start;
            totalError += fabs(error);
            if (fabs(error) > 1.0) misses++;
            pros::delay(300);
        }

        printf("%d,%.4f,%.4f,%.4f,%.0f,%.4f,%d\n",
               s.target, s.kp, s.ki, s.kd,
               totalTime / 3, totalError / 3, misses);
        fflush(stdout);
    }
    printf("DONE\n");
    fflush(stdout);
}