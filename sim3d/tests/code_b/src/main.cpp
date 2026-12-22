// A plain PROS project (no RW-Template) for the test robot in ../make_robot.py: what sim3d/tests/test_any.py runs.
#include "main.h"

#include <cmath>
#include <cstdio>

constexpr int kIntakePort = 5;

pros::MotorGroup left_drive({-1, -2}, pros::MotorGears::green, pros::MotorUnits::degrees);
pros::MotorGroup right_drive({3, 4}, pros::MotorGears::green, pros::MotorUnits::degrees);
pros::MotorGroup arm_motors({8, -9}, pros::MotorGears::red, pros::MotorUnits::degrees);
pros::Motor intake(-kIntakePort);  // 5.5W
pros::Imu imu(10);

const double INCHES_PER_DEG = 3.25 * M_PI * 36 / 60 / 360;  // 36T : 60T, 3.25 in wheels

void initialize() {
  arm_motors.set_brake_mode_all(pros::MotorBrake::hold);
  imu.reset();
  while (imu.is_calibrating()) pros::delay(10);
}
void disabled() {}
void competition_initialize() {}
void opcontrol() {}

void drive(double inches) {
  double start = left_drive.get_position();
  for (int t = 0; t < 3000; t += 10) {
    double left = inches - (left_drive.get_position() - start) * INCHES_PER_DEG;
    if (std::fabs(left) < 0.25) break;
    double mv = std::fmax(-9000, std::fmin(9000, left * 700 + (left > 0 ? 600 : -600)));
    double turn = imu.get_rotation() * 150;
    left_drive.move_voltage(mv - turn);
    right_drive.move_voltage(mv + turn);
    pros::delay(10);
  }
  left_drive.move_voltage(0);
  right_drive.move_voltage(0);
  pros::delay(300);
}

void autonomous() {
  intake.move_voltage(12000);
  drive(24);
  std::printf("CHECK drove %.2f\n", left_drive.get_position() * INCHES_PER_DEG);
  arm_motors.move_absolute(45 * 7, 100);  // 84T : 12T, so 45 deg of arm
  pros::delay(1500);
  std::printf("CHECK arm %.2f\n", arm_motors.get_position() / 7);
  std::printf("CHECK intake %.0f rpm\n", intake.get_actual_velocity());
  arm_motors.move_absolute(0, 100);
  pros::delay(1500);
  std::printf("CHECK arm %.2f\n", arm_motors.get_position() / 7);
}
