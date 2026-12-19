#pragma once

#include "main.h"
#include "lemlib/api.hpp"

// All hardware is defined once in src/robot-config.cpp. Edit the ports there.
extern pros::Controller controller;
extern pros::MotorGroup left_motor_group;
extern pros::MotorGroup right_motor_group;
extern pros::Motor intake1;
extern pros::Motor intake2;
extern pros::adi::DigitalOut intake_piston1;
extern pros::adi::DigitalOut intake_piston2;

extern pros::Imu imu;
extern pros::Rotation forward_rotation_sensor;
extern pros::Rotation sideways_rotation_sensor;
extern lemlib::Chassis chassis;

// Returns the first missing/wrong device's positive smart port, or zero.
int missingDrivePort();
int missingAutonPort();
int missingIntakePort();
