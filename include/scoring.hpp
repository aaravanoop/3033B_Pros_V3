#pragma once

// Tune on a supported robot first. Physical ports live in src/robot-config.cpp.
namespace scoring {
enum class Release { unset, reverseRollers, forwardRollers, retract, extend };

// Measure chassis travel, NOT the distance from the Brain to the Goal.
// Start against the perimeter with the scoring end facing the Goal.
// Enter a positive distance. Set rearExit if the robot backs toward it.
constexpr float distanceInches = 0.0f;
constexpr bool rearExit = false;
constexpr Release release = Release::unset;

// The Pin should be touching the intake at the start. Start with LOW valves.
// For a retract release, both valves go HIGH during acquisition and travel.
// For an extend release, both valves go HIGH at placement and stay HIGH
// until after retreat. Roller releases leave both valves LOW.
constexpr int feedPower = 65;
constexpr int feedMs = 350;
constexpr int ejectPower = 55;
constexpr int releaseMs = 300;
constexpr int settleMs = 350;
constexpr float retreatInches = 6.0f;
constexpr int approachSpeed = 38;
constexpr int retreatSpeed = 32;
constexpr float positionTolerance = 1.0f;
constexpr float headingTolerance = 4.0f;
constexpr bool configured = release != Release::unset && distanceInches > retreatInches;
static_assert(feedPower > 0 && feedPower <= 127 && ejectPower > 0 && ejectPower <= 127);
static_assert(approachSpeed > 0 && approachSpeed <= 127 && retreatSpeed > 0 && retreatSpeed <= 127);
static_assert(feedMs > 0 && releaseMs > 0 && settleMs >= 0 &&
              feedMs + releaseMs + settleMs <= 5000);
static_assert(retreatInches > 0 && positionTolerance > 0 && headingTolerance > 0);
}
