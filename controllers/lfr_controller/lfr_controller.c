#include <webots/Robot.h>
#include <webots/Motor.h>
#include <webots/distance_sensor.h>
#include <stdio.h>

#define TIME_STEP 32        // Time step in milliseconds
#define THRESHOLD 500       // Threshold to detect the line
#define MAX_SPEED 10.0      // Maximum speed limit for motors

// Adjusted PID gains
double Kp = 0.2;            // Lower proportional gain to reduce correction spikes
// (kp below 0.015 - 0.02 can cause problem but above 0.2 wont cause any problem as velocities are capped at 10)
double Ki = 0.0;            // Integral gain set to zero to avoid accumulation
double Kd = 0.35;            // Moderate derivative gain for damping oscillations
// (kd above 0.35 can cause problem)

int main() {
  WbDeviceTag left_front_motor, right_front_motor, left_rear_motor, right_rear_motor;
  WbDeviceTag left_sensor, middle_sensor, right_sensor;
  double previous_error = 0.0;
  double integral = 0.0;

  wb_robot_init();

  left_front_motor = wb_robot_get_device("wheel_1");
  right_front_motor = wb_robot_get_device("wheel_2");
  left_rear_motor = wb_robot_get_device("wheel_3");
  right_rear_motor = wb_robot_get_device("wheel_4");

  left_sensor = wb_robot_get_device("lfr_left_ds");
  middle_sensor = wb_robot_get_device("lfr_mid_ds");
  right_sensor = wb_robot_get_device("lfr_right_ds");

  wb_motor_set_position(left_front_motor, INFINITY);
  wb_motor_set_position(right_front_motor, INFINITY);
  wb_motor_set_position(left_rear_motor, INFINITY);
  wb_motor_set_position(right_rear_motor, INFINITY);

  wb_motor_set_velocity(left_front_motor, 0.0);
  wb_motor_set_velocity(right_front_motor, 0.0);
  wb_motor_set_velocity(left_rear_motor, 0.0);
  wb_motor_set_velocity(right_rear_motor, 0.0);

  wb_distance_sensor_enable(left_sensor, TIME_STEP);
  wb_distance_sensor_enable(middle_sensor, TIME_STEP);
  wb_distance_sensor_enable(right_sensor, TIME_STEP);
  
  // MAIN CONTROL LOOP

  while (wb_robot_step(TIME_STEP) != -1) {
    double left_value = wb_distance_sensor_get_value(left_sensor);
    double middle_value = wb_distance_sensor_get_value(middle_sensor);
    double right_value = wb_distance_sensor_get_value(right_sensor);

    double error = left_value - right_value;

    // Use middle sensor to correct error when directly on the line
    if (middle_value > THRESHOLD) {
      error = 0.0;
    }

    integral += error * TIME_STEP;
    double derivative = (error - previous_error) / TIME_STEP;
    double correction = (Kp * error) + (Ki * integral) + (Kd * derivative);

    double left_speed = 1.0 - correction;
    double right_speed = 1.0 + correction;

    // Limit the speed to MAX_SPEED
    if (left_speed > MAX_SPEED) left_speed = MAX_SPEED;
    else if (left_speed < -MAX_SPEED) left_speed = -MAX_SPEED;

    if (right_speed > MAX_SPEED) right_speed = MAX_SPEED;
    else if (right_speed < -MAX_SPEED) right_speed = -MAX_SPEED;

    wb_motor_set_velocity(left_front_motor, left_speed);
    wb_motor_set_velocity(right_front_motor, right_speed);
    wb_motor_set_velocity(left_rear_motor, left_speed);
    wb_motor_set_velocity(right_rear_motor, right_speed);

    previous_error = error;
  }

  wb_robot_cleanup();
  return 0;
}
