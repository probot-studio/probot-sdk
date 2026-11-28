// Copyright (c) Probot Studio. Hand-written (not ported from upstream); see LICENSE.

// BTS7960Drive: split-stick arcade drive on two BTS7960 (IBT-2) H-bridge modules.
//
// Wiring (GPIO numbers on the Boardoza Pulse S32-S3 headers; R_EN and L_EN tied together on each
// module):
//   left  module: RPWM GPIO 38, LPWM GPIO 37, R_EN+L_EN GPIO 36 (J6)
//   right module: RPWM GPIO 35 (J6), LPWM GPIO 47, R_EN+L_EN GPIO 48 (J8)
// Gamepad 0: left stick Y drives, right stick X turns.
//
// The default wiring (PWM on RPWM/LPWM) takes two of the six digital PWM generators per module, so
// at most three modules fit. Wiring::PWM_ON_ENABLE (PWM on the tied enable, direction on
// RPWM/LPWM) takes one. All digital PWM outputs share one rate; the driver sets 20 kHz.
// While the robot is disabled the HAL holds every duty at 0, and an emergency stop drives the pins
// low.

#define PROBOT_WIFI_AP_PASSWORD "probot-robot"
#define PROBOT_WIFI_AP_CHANNEL 6
#include <prosdk.h>

#include <prosdk/drive/DifferentialDrive.hpp>
#include <prosdk/drivers/motor/BTS7960.hpp>
#include <prosdk/driverstation/Gamepad.hpp>
#include <prosdk/framework/TimedRobot.hpp>

class Robot : public prosdk::TimedRobot {
  prosdk::BTS7960 leftMotor{38, 37, 36};
  prosdk::BTS7960 rightMotor{35, 47, 48};
  prosdk::DifferentialDrive robotDrive{
      [&](double output) { leftMotor.SetThrottle(output); },
      [&](double output) { rightMotor.SetThrottle(output); }};
  prosdk::Gamepad driverController{0};

 public:
  Robot() {
    // Invert one side so that positive throttle moves both sides forward. Depending on how the
    // motors are mounted, the left side may need it instead.
    rightMotor.SetInverted(true);
  }

  void TeleopPeriodic() override {
    // Split arcade: left stick Y moves forward and backward, right stick X turns.
    robotDrive.ArcadeDrive(-driverController.GetLeftY(), -driverController.GetRightX());
  }
};

PROSDK_ROBOT_MAIN(Robot)
