#include "robot-config.hpp"
#include "scoring.hpp"
#include <cmath>

namespace {
bool calibrated = false;

void rollers(int power) {
    intake1.move(power);
    intake2.move(power);
}
void valves(bool high) {
    intake_piston1.set_value(high);
    intake_piston2.set_value(high);
}
void stopDrive() {
    left_motor_group.move(0);
    right_motor_group.move(0);
}
void stopAll() {
    stopDrive();
    rollers(0);
    valves(false);
}
void displayPose() {
    if (!calibrated) return;
    const auto p = chassis.getPose();
    pros::lcd::print(4, "X %.1f  Y %.1f  H %.1f", p.x, p.y, p.theta);
}
bool sensorsOK() {
    return !missingAutonPort() && !imu.is_calibrating() &&
           std::isfinite(imu.get_rotation()) &&
           forward_rotation_sensor.get_position() != PROS_ERR &&
           sideways_rotation_sensor.get_position() != PROS_ERR;
}
bool ready() {
    return calibrated && sensorsOK() && !missingIntakePort();
}
bool waitChecked(int ms) {
    while (ms > 0) {
        if (!ready()) return false;
        const int step = ms > 20 ? 20 : ms;
        pros::delay(step);
        ms -= step;
    }
    return ready();
}
bool driveTo(float y, bool forward, int speed, int timeout) {
    if (!ready()) return false;
    lemlib::MoveToPointParams options{};
    options.forwards = forward;
    options.maxSpeed = speed;
    chassis.moveToPoint(0, y, timeout, options, true);
    const auto start = pros::millis();
    do {
        pros::delay(10);
        if (!ready() || pros::millis() - start > static_cast<unsigned>(timeout + 200)) {
            chassis.cancelAllMotions();
            return false;
        }
    } while (chassis.isInMotion());
    if (!waitChecked(150)) return false;
    const auto p = chassis.getPose();
    return std::hypot(p.x, p.y - y) <= scoring::positionTolerance &&
           std::abs(std::remainder(p.theta, 360.0f)) <= scoring::headingTolerance;
}

const char* scorePreload() {
    using namespace scoring;
    if (!configured) return "Set distance and release";
    if (!ready()) return "Check ports or calibration";
    chassis.setPose(0, 0, 0);
    const float direction = rearExit ? -1.0f : 1.0f;
    pros::lcd::set_text(2, "Feeding preload");
    valves(release == Release::retract);
    rollers(feedPower);
    if (!waitChecked(feedMs)) return "Feed interrupted";
    rollers(0);

    pros::lcd::set_text(2, "Approaching goal");
    if (!driveTo(direction * distanceInches, !rearExit, approachSpeed, 4500))
        return "Approach failed";
    pros::lcd::set_text(2, "Placing pin");
    switch (release) {
        case Release::reverseRollers: rollers(-ejectPower); break;
        case Release::forwardRollers: rollers(ejectPower); break;
        case Release::retract: valves(false); break;
        case Release::extend: valves(true); break;
        default: return "Release unset";
    }
    if (!waitChecked(releaseMs)) return "Release interrupted";
    rollers(0);
    if (!waitChecked(settleMs)) return "Settle interrupted";
    pros::lcd::set_text(2, "Backing clear");
    if (!driveTo(direction * (distanceInches - retreatInches), rearExit, retreatSpeed, 1800))
        return "Check retreat";
    return "Check pin placement";
}
}

void initialize() {
    pros::lcd::initialize();
    pros::lcd::register_btn1_cb(displayPose);
    stopAll();
    if (int port = missingAutonPort()) {
        pros::lcd::print(0, "Odometry off: check port %d", port);
    } else {
        pros::lcd::set_text(0, "Keep still - calibrating");
        chassis.calibrate();
        calibrated = sensorsOK();
        pros::lcd::set_text(0, calibrated ? "Odometry ready" : "Check sensors and restart");
    }
    if (int port = missingIntakePort()) pros::lcd::print(1, "Check intake port %d", port);
    pros::lcd::set_text(2, !scoring::configured ? "Auton off - see scoring.hpp" :
                          ready() ? "Preload auton ready" : "Auton off - devices");
}
void competition_initialize() {}
void disabled() {
    chassis.cancelAllMotions();
    stopAll();
}
void autonomous() {
    chassis.cancelAllMotions();
    stopAll();
    const char* result = scorePreload();
    stopAll();
    pros::lcd::set_text(2, result);
}
void opcontrol() {
    chassis.cancelAllMotions();
    stopAll();
    bool latched = false;
    int ticks = 0;
    bool previousMark = false;
    bool measuring = false;
    float startX = 0, startY = 0;
    while (true) {
        const int y = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        const int x = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        const int in = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        const int out = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        const int extend = controller.get_digital(pros::E_CONTROLLER_DIGITAL_A);
        const int retract = controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y);
        const int hold = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B);
        const int mark = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
        const int slow = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
        if (controller.is_connected() != 1 || y < -127 || y > 127 || x < -127 || x > 127 ||
            (in | out | extend | retract | hold | mark | slow) > 1 || (in | out | extend | retract | hold | mark | slow) < 0) {
            latched = false;
            stopAll();
        } else {
            if (missingDrivePort()) stopDrive();
            else if (slow) chassis.arcade(y / 3, x / 3, true, 0.75f);
            else chassis.arcade(y, x, false, 0.75f);
            if (mark && !previousMark) {
                measuring = calibrated && sensorsOK();
                if (measuring) {
                    auto p = chassis.getPose();
                    startX = p.x;
                    startY = p.y;
                } else pros::lcd::set_text(5, "Check tracking sensors");
            }
            previousMark = mark;
            rollers(missingIntakePort() ? 0 : 127 * (in - out));
            if (retract) latched = false;
            else if (extend) latched = true;
            valves(!retract && (latched || hold));
        }
        if (++ticks == 5) {
            displayPose();
            if (measuring) {
                if (sensorsOK()) {
                    auto p = chassis.getPose();
                    pros::lcd::print(5, "From L1: %.2f in   ", std::hypot(p.x - startX, p.y - startY));
                } else {
                    measuring = false;
                    pros::lcd::set_text(5, "Check tracking sensors");
                }
            }
            ticks = 0;
        }
        pros::delay(20);
    }
}
