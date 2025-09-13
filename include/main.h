/**
 * \file main.h
 *
 * Contains common definitions and header files for Six-Motor PID Distance Controller
 * 
 * This header file is specifically configured for a PROS project using:
 * - Six motor drivetrain with encoders
 * - Full PID distance control
 * - Real-time tuning capabilities
 *
 * Copyright (c) 2017-2023, Purdue University ACM SIGBots.
 */

#ifndef _PROS_MAIN_H_
#define _PROS_MAIN_H_

/**
 * Enable PROS convenience features
 */
#define PROS_USE_SIMPLE_NAMES
#define PROS_USE_LITERALS

/**
 * Core PROS API - provides Motor, Controller, delay, etc.
 */
#include "api.h"

/**
 * Standard C++ libraries needed for PID controller
 */
#include <iostream>     // For printf debugging
#include <memory>       // For smart pointers (if needed later)
#include <string>       // For string operations
#include <vector>       // For storing motor pointers
#include <algorithm>    // For std::max, std::min, std::abs
#include <cmath>        // For mathematical functions

/**
 * ROBOT CONFIGURATION - Modify these for your robot setup
 */

// Motor port definitions - CHANGE THESE TO MATCH YOUR ROBOT
#define LEFT_FRONT_MOTOR_PORT    1
#define LEFT_MID_MOTOR_PORT      2  
#define LEFT_BACK_MOTOR_PORT     3
#define RIGHT_FRONT_MOTOR_PORT   4
#define RIGHT_MID_MOTOR_PORT     5
#define RIGHT_BACK_MOTOR_PORT    6

// Controller port (usually doesn't change)
#define MASTER_CONTROLLER_PORT   CONTROLLER_MASTER

/**
 * PID TUNING CONSTANTS - Starting values (can be changed at runtime)
 * 
 * Tune these based on your robot's characteristics:
 * - Heavier robots: Lower P, higher D
 * - Lighter robots: Higher P, lower D  
 * - More friction: Higher I
 * - Less friction: Lower I
 */
#define DEFAULT_KP              1.0     // Proportional gain
#define DEFAULT_KI              0.05    // Integral gain  
#define DEFAULT_KD              0.3     // Derivative gain
#define DEFAULT_MAX_INTEGRAL    300     // Integral windup limit

/**
 * MOVEMENT SETTINGS - Adjust for your robot's physical setup
 */
#define DEFAULT_TOLERANCE       0.5     // How close to target (inches)
#define DEFAULT_MAX_POWER       100     // Max motor power (0-127)
#define DEFAULT_MIN_MOVE_POWER  15      // Min power to overcome friction
#define DEFAULT_LOOP_DELAY_MS   20      // Control loop timing (ms)
#define DEFAULT_TIMEOUT_LOOPS   150     // Timeout (loops) = 3 sec at 20ms

/**
 * WHEEL AND GEARING CONSTANTS - CRITICAL TO SET CORRECTLY!
 * 
 * Common configurations:
 * - 4" wheels, 36:12 gears (3:1):     TICKS_PER_INCH ≈ 240
 * - 3.25" wheels, direct drive:       TICKS_PER_INCH ≈ 360
 * - 2.75" wheels, 84:12 gears (7:1):  TICKS_PER_INCH ≈ 1260
 * 
 * Calculate yours: (Motor ticks per revolution * Gear ratio) / (Wheel circumference)
 * Standard VEX motor: 1800 ticks per revolution
 * Wheel circumference = π * diameter
 */
#define DEFAULT_TICKS_PER_INCH  132.2   // CHANGE THIS FOR YOUR SETUP!

/**
 * DEBUGGING OPTIONS
 */
#define ENABLE_DEBUG_PRINTS     true    // Set to false to disable debug output
#define DEBUG_PRINT_INTERVAL    25      // Print every N loops (25 = 0.5 sec at 20ms)

/**
 * Competition function prototypes
 * These are the main functions you need to implement
 */
#ifdef __cplusplus
extern "C" {
#endif

void autonomous(void);      // 15-second autonomous period
void initialize(void);      // Robot startup initialization  
void disabled(void);        // Called when robot is disabled
void competition_initialize(void);  // Competition switch connection
void opcontrol(void);       // Driver control period

#ifdef __cplusplus
}
#endif

/**
 * Custom function prototypes for PID system
 * Add your own function declarations here
 */
#ifdef __cplusplus

// Robot setup and configuration
void setupRobot(void);

// Movement functions  
void moveRobotDistance(double inches);

// Utility functions (add more as needed)
// void turnRobotDegrees(double degrees);  // For future turn PID
// void driveToPosition(double x, double y);  // For future position control

#endif

/**
 * Global constants that might be useful
 */
#define PI                      3.14159265359
#define INCHES_TO_MM           25.4
#define MM_TO_INCHES           0.03937

/**
 * Useful macros for debugging
 */
#if ENABLE_DEBUG_PRINTS
    #define DEBUG_PRINT(...)    printf(__VA_ARGS__)
#else
    #define DEBUG_PRINT(...)    // Nothing
#endif

/**
 * Safety macros
 */
#define CLAMP(value, min, max)  ((value) < (min) ? (min) : ((value) > (max) ? (max) : (value)))
#define ABS(x)                  ((x) < 0 ? -(x) : (x))

#endif  // _PROS_MAIN_H_