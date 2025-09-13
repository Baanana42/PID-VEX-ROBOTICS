// Six-Motor Full PID Distance Controller
// Uses all six motor encoders for precise distance tracking

#include "main.h"

// Motor and encoder definitions - using ports from main.h
pros::Motor motor1(LEFT_FRONT_MOTOR_PORT);
pros::Motor motor2(LEFT_MID_MOTOR_PORT);
pros::Motor motor3(LEFT_BACK_MOTOR_PORT);
pros::Motor motor4(RIGHT_FRONT_MOTOR_PORT);
pros::Motor motor5(RIGHT_MID_MOTOR_PORT);
pros::Motor motor6(RIGHT_BACK_MOTOR_PORT);

// PID Controller Class
class PIDController {
private:
    double kP, kI, kD;
    double integral;
    double lastError;
    double maxIntegral;
    
public:
    PIDController(double p, double i, double d, double maxI = 1000) 
        : kP(p), kI(i), kD(d), maxIntegral(maxI), integral(0), lastError(0) {}
    
    double calculate(double error, double deltaTime) {
        // Proportional term
        double proportional = kP * error;
        
        // Integral term with windup protection
        integral += error * deltaTime;
        if (integral > maxIntegral) integral = maxIntegral;
        if (integral < -maxIntegral) integral = -maxIntegral;
        double integralTerm = kI * integral;
        
        // Derivative term
        double derivative = (error - lastError) / deltaTime;
        double derivativeTerm = kD * derivative;
        
        lastError = error;
        
        return proportional + integralTerm + derivativeTerm;
    }
    
    void reset() {
        integral = 0;
        lastError = 0;
    }
    
    void setConstants(double p, double i, double d) {
        kP = p; kI = i; kD = d;
    }
};

// Distance tracking and control class
class SixMotorDistanceController {
private:
    PIDController pidController;
    std::vector<pros::Motor*> motors;
    double targetDistance;
    double currentDistance;
    bool isRunning;
    
    // PID constants - EASILY TWEAKABLE - adjust these for your robot
    double KP = DEFAULT_KP;                    // Proportional gain 
    double KI = DEFAULT_KI;                    // Integral gain 
    double KD = DEFAULT_KD;                    // Derivative gain 
    double MAX_INTEGRAL = DEFAULT_MAX_INTEGRAL; // Prevents integral windup
    
    // Movement settings - EASILY TWEAKABLE
    double TOLERANCE = DEFAULT_TOLERANCE;          // How close to target before stopping (inches)
    double TICKS_PER_INCH = DEFAULT_TICKS_PER_INCH; // Encoder ticks per inch of movement
    double LOOP_DELAY_MS = DEFAULT_LOOP_DELAY_MS;   // Control loop timing (milliseconds)
    int MAX_TIMEOUT_LOOPS = DEFAULT_TIMEOUT_LOOPS;  // Max loops before timeout
    
    // Motor power limits - EASILY TWEAKABLE
    int MAX_POWER = DEFAULT_MAX_POWER;         // Maximum forward power
    int MIN_POWER = -DEFAULT_MAX_POWER;        // Maximum reverse power
    int MIN_MOVE_POWER = DEFAULT_MIN_MOVE_POWER; // Minimum power to overcome friction
    
public:
    SixMotorDistanceController() : pidController(KP, KI, KD, MAX_INTEGRAL), isRunning(false) {
        // Add all motors to the vector
        motors = {&motor1, &motor2, &motor3, &motor4, &motor5, &motor6};
        
        // Initialize motors
        for (auto motor : motors) {
            motor->set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
            motor->tare_position();
        }
    }
    
    // EASY TUNING FUNCTIONS - Change settings without recompiling
    void setPIDConstants(double p, double i, double d, double maxI = 500) {
        KP = p; KI = i; KD = d; MAX_INTEGRAL = maxI;
        pidController.setConstants(p, i, d);
        printf("PID updated: P=%.3f, I=%.3f, D=%.3f\n", p, i, d);
    }
    
    void setMovementSettings(double tolerance, double ticksPerInch, int maxPower = 127) {
        TOLERANCE = tolerance;
        TICKS_PER_INCH = ticksPerInch;
        MAX_POWER = maxPower;
        MIN_POWER = -maxPower;
        printf("Movement settings: Tolerance=%.2f, Ticks/inch=%.1f, MaxPower=%d\n", 
               tolerance, ticksPerInch, maxPower);
    }
    
    void setTimingSettings(double loopDelayMs, int maxTimeoutLoops) {
        LOOP_DELAY_MS = loopDelayMs;
        MAX_TIMEOUT_LOOPS = maxTimeoutLoops;
        printf("Timing: Loop delay=%.1fms, Timeout=%d loops\n", loopDelayMs, maxTimeoutLoops);
    }
    
    // Get average encoder distance from all six motors
    double getAverageDistance() {
        double totalDistance = 0;
        int validMotors = 0;
        
        for (auto motor : motors) {
            double motorDistance = motor->get_position();
            // Only include motors that are responding (not disconnected)
            if (std::abs(motorDistance) < 999999) {  // Arbitrary large number check
                totalDistance += motorDistance;
                validMotors++;
            }
        }
        
        return validMotors > 0 ? totalDistance / validMotors : 0;
    }
    
    // Convert encoder ticks to distance (now easily adjustable)
    double ticksToDistance(double ticks) {
        return ticks / TICKS_PER_INCH;
    }
    
    // Set target distance in inches
    void setTargetDistance(double distance) {
        targetDistance = distance;
        pidController.reset();
        
        // Reset all encoder positions
        for (auto motor : motors) {
            motor->tare_position();
        }
    }
    
    // Main control loop - call this repeatedly
    bool update() {
        if (!isRunning) return true;
        
        // Get current average distance
        double encoderTicks = getAverageDistance();
        currentDistance = ticksToDistance(encoderTicks);
        
        // Calculate error
        double error = targetDistance - currentDistance;
        
        // Check if we've reached the target
        if (std::abs(error) < TOLERANCE) {
            stopMotors();
            isRunning = false;
            return true;  // Target reached
        }
        
        // Calculate PID output
        double deltaTime = LOOP_DELAY_MS / 1000.0;  // Convert ms to seconds
        double pidOutput = pidController.calculate(error, deltaTime);
        
        // Convert PID output to motor power
        int motorPower = static_cast<int>(pidOutput);
        
        // Apply minimum power to overcome static friction
        if (motorPower > 0 && motorPower < MIN_MOVE_POWER) {
            motorPower = MIN_MOVE_POWER;
        } else if (motorPower < 0 && motorPower > -MIN_MOVE_POWER) {
            motorPower = -MIN_MOVE_POWER;
        }
        
        // Clamp motor power to valid range
        if (motorPower > MAX_POWER) motorPower = MAX_POWER;
        if (motorPower < MIN_POWER) motorPower = MIN_POWER;
        
        // Apply power to all motors
        setMotorPower(motorPower);
        
        return false;  // Still running
    }
    
    // Move forward/backward by specified distance
    void moveDistance(double inches) {
        setTargetDistance(inches);
        isRunning = true;
    }
    
    // Set power to all motors
    void setMotorPower(int power) {
        for (auto motor : motors) {
            motor->move(power);
        }
    }
    
    // Stop all motors
    void stopMotors() {
        for (auto motor : motors) {
            motor->move(0);
        }
    }
    
    // Getters for debugging
    double getCurrentDistance() const { return currentDistance; }
    double getTargetDistance() const { return targetDistance; }
    double getError() const { return targetDistance - currentDistance; }
    bool getIsRunning() const { return isRunning; }
    
    // Get current settings for debugging
    void printCurrentSettings() {
        printf("=== CURRENT SETTINGS ===\n");
        printf("PID: P=%.3f, I=%.3f, D=%.3f, MaxI=%.1f\n", KP, KI, KD, MAX_INTEGRAL);
        printf("Movement: Tolerance=%.2f, Ticks/inch=%.1f\n", TOLERANCE, TICKS_PER_INCH);
        printf("Power: Max=%d, Min=%d, MinMove=%d\n", MAX_POWER, MIN_POWER, MIN_MOVE_POWER);
        printf("Timing: Loop=%.1fms, Timeout=%d loops\n", LOOP_DELAY_MS, MAX_TIMEOUT_LOOPS);
        printf("========================\n");
    }
    
    // Emergency stop
    void emergencyStop() {
        isRunning = false;
        stopMotors();
        pidController.reset();
    }
    
    // Make these public so they can be accessed from outside
public:
    double KP, KI, KD;
    double TOLERANCE, TICKS_PER_INCH, LOOP_DELAY_MS;
    int MAX_TIMEOUT_LOOPS, MAX_POWER;
};

// Global controller instance
SixMotorDistanceController distanceController;

// Autonomous movement function
void moveRobotDistance(double inches) {
    distanceController.moveDistance(inches);
    
    // Wait for movement to complete with timeout
    int timeout = 0;
    
    while (!distanceController.update() && timeout < distanceController.MAX_TIMEOUT_LOOPS) {
        pros::delay(static_cast<int>(distanceController.LOOP_DELAY_MS));
        timeout++;
        
        // Optional: Print debug info every few loops
        if (timeout % DEBUG_PRINT_INTERVAL == 0 && ENABLE_DEBUG_PRINTS) {
            DEBUG_PRINT("Distance: %.2f/%.2f, Error: %.2f, Loop: %d\n", 
                       distanceController.getCurrentDistance(),
                       distanceController.getTargetDistance(),
                       distanceController.getError(),
                       timeout);
        }
    }
    
    if (timeout >= distanceController.MAX_TIMEOUT_LOOPS) {
        printf("Movement timeout - emergency stop\n");
        distanceController.emergencyStop();
    }
}

// QUICK SETUP FUNCTION - Call this first to configure your robot
void setupRobot() {
    DEBUG_PRINT("=== ROBOT SETUP ===\n");
    
    // Use the default values from main.h, but you can still override them here
    distanceController.setMovementSettings(
        DEFAULT_TOLERANCE,    // tolerance from main.h
        DEFAULT_TICKS_PER_INCH, // CRITICAL: Set in main.h for your wheels!
        DEFAULT_MAX_POWER     // max power from main.h
    );
    
    // Use default PID values from main.h
    distanceController.setPIDConstants(
        DEFAULT_KP,           // P gain from main.h
        DEFAULT_KI,           // I gain from main.h  
        DEFAULT_KD,           // D gain from main.h
        DEFAULT_MAX_INTEGRAL  // Max integral from main.h
    );
    
    // Use default timing from main.h
    distanceController.setTimingSettings(
        DEFAULT_LOOP_DELAY_MS,   // loop delay from main.h
        DEFAULT_TIMEOUT_LOOPS    // timeout from main.h
    );
    
    distanceController.printCurrentSettings();
}

// Example usage in autonomous
void autonomous() {
    printf("Starting autonomous with 6-motor PID distance control\n");
    
    setupRobot();  // Configure settings first!
    
    // Move forward 24 inches
    moveRobotDistance(24.0);
    pros::delay(500);  // Brief pause
    
    // Move backward 12 inches  
    moveRobotDistance(-12.0);
    pros::delay(500);
    
    // Move forward 36 inches
    moveRobotDistance(36.0);
    
    printf("Autonomous complete\n");
}

// Operator control with EASY TUNING features
void opcontrol() {
    pros::Controller master(pros::E_CONTROLLER_MASTER);
    
    setupRobot();  // Configure settings when starting driver control
    
    while (true) {
        // === MOVEMENT TESTING ===
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            moveRobotDistance(12.0);  // Move forward 12 inches
        }
        
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            moveRobotDistance(-12.0);  // Move backward 12 inches
        }
        
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
            moveRobotDistance(6.0);  // Short test move
        }
        
        // Emergency stop
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            distanceController.emergencyStop();
            DEBUG_PRINT("EMERGENCY STOP\n");
        }
        
        // === EASY TUNING WITH CONTROLLER ===
        // UP/DOWN: Adjust P gain
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            double newP = distanceController.KP + 0.2;
            distanceController.setPIDConstants(newP, distanceController.KI, distanceController.KD);
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            double newP = std::max(0.0, distanceController.KP - 0.2);
            distanceController.setPIDConstants(newP, distanceController.KI, distanceController.KD);
        }
        
        // LEFT/RIGHT: Adjust D gain  
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            double newD = std::max(0.0, distanceController.KD - 0.1);
            distanceController.setPIDConstants(distanceController.KP, distanceController.KI, newD);
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            double newD = distanceController.KD + 0.1;
            distanceController.setPIDConstants(distanceController.KP, distanceController.KI, newD);
        }
        
        // L1/L2: Adjust I gain
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
            double newI = distanceController.KI + 0.01;
            distanceController.setPIDConstants(distanceController.KP, newI, distanceController.KD);
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
            double newI = std::max(0.0, distanceController.KI - 0.01);
            distanceController.setPIDConstants(distanceController.KP, newI, distanceController.KD);
        }
        
        // R1/R2: Adjust max power
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
            int newPower = std::min(127, distanceController.MAX_POWER + 10);
            distanceController.setMovementSettings(distanceController.TOLERANCE, 
                                                 distanceController.TICKS_PER_INCH, newPower);
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
            int newPower = std::max(20, distanceController.MAX_POWER - 10);
            distanceController.setMovementSettings(distanceController.TOLERANCE, 
                                                 distanceController.TICKS_PER_INCH, newPower);
        }
        
        // Manual motor control when not running PID
        if (!distanceController.getIsRunning()) {
            int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
            if (std::abs(leftY) > 10) {  // Deadzone
                distanceController.setMotorPower(leftY);
            } else {
                distanceController.setMotorPower(0);
            }
        }
        
        pros::delay(20);
    }
}

// Required PROS functions
void initialize() {
    // Robot initialization code goes here
    printf("Robot initializing...\n");
}

void disabled() {
    // Code when robot is disabled
}

void competition_initialize() {
    // Code when connected to competition switch
}