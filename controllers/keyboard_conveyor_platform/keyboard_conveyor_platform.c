/*
 * Description:  Keyboard controller for the ConveyorPlatform belt.
 *
 * Controls:
 *   '+'       — Increase belt speed by SPEED_INCREMENT
 *   '-'       — Decrease belt speed by SPEED_INCREMENT
 *   Space bar — Reset belt speed to 0
 *
 * Speed is clamped to [-MAX_SPEED, +MAX_SPEED] m/s.
 */

#include <math.h>
#include <stdio.h>
#include <webots/keyboard.h>
#include <webots/motor.h>
#include <webots/robot.h>

/* Belt speed configuration */
#define SPEED_INCREMENT 0.1   /* Step size per key press (m/s)     */
#define MAX_SPEED       0.6   /* Maximum allowable belt speed (m/s) */

/* -----------------------------------------------------------------------
 * Clamp a value between a minimum and maximum bound.
 * ----------------------------------------------------------------------- */
static double clamp(double value, double min, double max) {
  if (value < min) return min;
  if (value > max) return max;
  return value;
}

/* -----------------------------------------------------------------------
 * Map a keyboard key to a speed adjustment sign.
 *
 * Returns:
 *   +1  — increase speed  ('+' key)
 *   -1  — decrease speed  ('-' key)
 *    0  — reset speed     (Space bar)
 *   -2  — unrecognised key (sentinel, no action)
 * ----------------------------------------------------------------------- */
static int key_to_sign(int key) {
  switch (key) {
    case '+': return  1;
    case '-': return -1;
    case ' ': return  0;
    default:  return -2;  /* Sentinel: unrecognised key */
  }
}

/* -----------------------------------------------------------------------
 * Update the target belt speed based on the sign value:
 *   sign == 0  → reset to 0
 *   otherwise  → increment by sign * SPEED_INCREMENT, then clamp
 * ----------------------------------------------------------------------- */
static double update_speed(double current_speed, int sign) {
  if (sign == 0)
    return 0.0;
  return clamp(current_speed + sign * SPEED_INCREMENT, -MAX_SPEED, MAX_SPEED);
}

/* -----------------------------------------------------------------------
 * Print usage instructions to the console.
 * ----------------------------------------------------------------------- */
static void print_controls(void) {
  printf(
    "To move the ConveyorPlatform with your keyboard,\n"
    "click first inside the simulation window and press:\n"
    "  Belt : +/-\n"
    "  Reset: Space bar\n"
  );
}

/* -----------------------------------------------------------------------
 * Main entry point — initialises the robot, then runs the control loop.
 * ----------------------------------------------------------------------- */
int main(void) {
  /* Initialise the Webots robot API. */
  wb_robot_init();

  const int time_step = (int)wb_robot_get_basic_time_step();

  /* Set up the belt motor in velocity-control mode (position = infinity). */
  WbDeviceTag motor_belt = wb_robot_get_device("belt_motor");
  wb_motor_set_position(motor_belt, INFINITY);
  wb_motor_set_velocity(motor_belt, 0.0);

  /* Enable keyboard input at the simulation timestep rate. */
  wb_keyboard_enable(time_step);

  double target_belt_speed = 0.0;  /* Current target speed in m/s */

  print_controls();

  /* Main simulation loop — processes one keyboard event per timestep. */
  while (wb_robot_step(time_step) != -1) {
    const int key  = wb_keyboard_get_key();
    const int sign = key_to_sign(key);

    /* Skip unrecognised keys (sentinel value -2). */
    if (sign == -2)
      continue;

    target_belt_speed = update_speed(target_belt_speed, sign);

    printf("Belt speed: %.1f [m/s]\n", target_belt_speed);
    wb_motor_set_velocity(motor_belt, target_belt_speed);
  }

  /* Release all Webots API resources before exiting. */
  wb_robot_cleanup();
  return 0;
}