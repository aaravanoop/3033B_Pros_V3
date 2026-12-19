#include "robot-config.hpp"

#include <cstdint>

namespace {
// ======================== EDIT PORTS HERE ========================
// No ports are assigned yet. All values below are placeholders.
// Once wired, replace the numbers and letters here before running the robot.
// Use each Smart Port (1-21) only once. A minus sign reverses a motor
// or rotation sensor (e.g. -4 means port 4, reversed). Keep the IMU positive.

// Drive motors: enter three port numbers per side, inside the braces.
constexpr std::int8_t left[]  = {1, 2, 3};
constexpr std::int8_t right[] = {-4, -5, -6};

// Intake motors
constexpr std::int8_t intakePort1 = 9;
constexpr std::int8_t intakePort2 = 10;

// Tracking wheel rotation sensors and inertial sensor
constexpr std::int8_t forwardPort = 7;  // Forward tracking wheel
constexpr std::int8_t sidewaysPort = 8; // Sideways tracking wheel
constexpr std::int8_t imuPort = 11;     // Inertial sensor

// Piston solenoids: use two different Brain three-wire ports ('A' to 'H').
constexpr char pistonPort1 = 'A';
constexpr char pistonPort2 = 'B';
// ======================= END PORT SETTINGS =======================

// Original drivetrain and odometry settings. Measure both offsets in inches.
constexpr auto driveCartridge = pros::MotorGearset::blue;
constexpr float trackWidth = 10.0f;
constexpr float driveDiameter = lemlib::Omniwheel::NEW_275;
constexpr float wheelRPM = 360.0f; // RPM at the wheel, after external gearing.
constexpr float horizontalDrift = 2.0f;
constexpr float trackingDiameter = lemlib::Omniwheel::NEW_275;
constexpr float forwardOffset = 0.0f;  // Left of tracking center: negative.
constexpr float sidewaysOffset = 0.0f; // Behind tracking center: negative.
constexpr float trackingRatio = 1.0f;

constexpr int portNumber(int port) { return port < 0 ? -port : port; }

constexpr bool validWiring() {
    bool used[22] = {};
    for (int port : {left[0], left[1], left[2], right[0], right[1], right[2],
                     intakePort1, intakePort2, forwardPort, sidewaysPort, imuPort}) {
        const int n = portNumber(port);
        if (n < 1 || n > 21 || used[n]) return false;
        used[n] = true;
    }
    return imuPort > 0;
}
static_assert(validWiring(), "Use unique V5 ports 1-21. IMU port must be positive.");
static_assert(pistonPort1 >= 'A' && pistonPort1 <= 'H' && pistonPort2 >= 'A' &&
              pistonPort2 <= 'H' && pistonPort1 != pistonPort2,
              "Choose two different Brain three-wire ports A-H.");

bool plugged(int port, pros::DeviceType type) {
    return pros::Device::get_plugged_type(portNumber(port)) == type;
}
} // namespace

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::MotorGroup left_motor_group({left[0], left[1], left[2]}, driveCartridge);
pros::MotorGroup right_motor_group({right[0], right[1], right[2]}, driveCartridge);
pros::Motor intake1(intakePort1);
pros::Motor intake2(intakePort2);
pros::adi::DigitalOut intake_piston1(pistonPort1, false);
pros::adi::DigitalOut intake_piston2(pistonPort2, false);

pros::Imu imu(imuPort);
pros::Rotation forward_rotation_sensor(forwardPort);
pros::Rotation sideways_rotation_sensor(sidewaysPort);

namespace {
lemlib::Drivetrain drivetrain(&left_motor_group, &right_motor_group, trackWidth,
                              driveDiameter, wheelRPM, horizontalDrift);
lemlib::TrackingWheel forward_tracking_wheel(&forward_rotation_sensor, trackingDiameter,
                                            forwardOffset, trackingRatio);
lemlib::TrackingWheel sideways_tracking_wheel(&sideways_rotation_sensor, trackingDiameter,
                                             sidewaysOffset, trackingRatio);
lemlib::OdomSensors sensors(&forward_tracking_wheel, nullptr, &sideways_tracking_wheel,
                            nullptr, &imu);

// kP, kI, kD, windup, small error/ms, large error/ms, slew. Tune on the robot.
lemlib::ControllerSettings lateral_controller(10, 0, 3, 3, 1, 100, 3, 500, 20);
lemlib::ControllerSettings angular_controller(2, 0, 10, 3, 1, 100, 3, 500, 0);
lemlib::ExpoDriveCurve throttle_curve(3, 10, 1.019f);
lemlib::ExpoDriveCurve steer_curve(3, 10, 1.019f);
} // namespace

lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors,
                        &throttle_curve, &steer_curve);

int missingDrivePort() {
    for (int port : left)
        if (!plugged(port, pros::DeviceType::motor)) return portNumber(port);
    for (int port : right)
        if (!plugged(port, pros::DeviceType::motor)) return portNumber(port);
    return 0;
}

int missingAutonPort() {
    if (int port = missingDrivePort()) return port;
    for (int port : {forwardPort, sidewaysPort})
        if (!plugged(port, pros::DeviceType::rotation)) return portNumber(port);
    if (!plugged(imuPort, pros::DeviceType::imu)) return imuPort;
    return 0;
}

int missingIntakePort() {
    for (int port : {intakePort1, intakePort2})
        if (!plugged(port, pros::DeviceType::motor)) return portNumber(port);
    return 0;
}
