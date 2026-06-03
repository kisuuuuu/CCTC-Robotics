#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <webots/motor.h>
#include <webots/robot.h>

/* -----------------------------------------------------------------------
 * Belt Conveyor Controller
 *
 * Controls a conveyor belt motor in a Webots simulation.
 *
 * Usage: ./controller <speed> <timer>
 *   speed  - Belt velocity in m/s (negative values reverse direction)
 *   timer  - Duration in seconds before stopping (0 = run indefinitely)
 * ----------------------------------------------------------------------- */

/* Parse a double value from a string argument, printing an error on failure. */
static double parse_double_arg(const char *arg, const char *name) {
  double value;
  if (sscanf(arg, "%lf", &value) != 1) {
    fprintf(stderr, "Error: invalid value for '%s': %s\n", name, arg);
    exit(EXIT_FAILURE);
  }
  return value;
}

/* Stop the belt motor and advance the simulation by one timestep. */
static void stop_belt(WbDeviceTag belt_motor, int timestep) {
  wb_motor_set_velocity(belt_motor, 0.0);
  wb_robot_step(timestep);
}

/* Check if the simulation timer has expired (timer > 0 acts as a deadline). */
static int timer_expired(double timer) {
  return timer > 0 && wb_robot_get_time() >= timer;
}

// cppcheck-suppress constParameter
int main(int argc, char *argv[]) {
  /* Initialize the Webots robot API. */
  wb_robot_init();

  /* Validate that exactly two arguments (speed and timer) were provided. */
  assert(argc == 3);

  /* Get the simulation timestep in milliseconds. */
  const int timestep = (int)wb_robot_get_basic_time_step();

  /* Parse speed (m/s) and timer (seconds) from command-line arguments. */
  const double speed = parse_double_arg(argv[1], "speed");
  const double timer = parse_double_arg(argv[2], "timer");

  /* Retrieve the belt motor device and configure it for continuous rotation. */
  WbDeviceTag belt_motor = wb_robot_get_device("belt_motor");
  wb_motor_set_position(belt_motor, INFINITY); /* Velocity control mode */
  wb_motor_set_velocity(belt_motor, speed);

  /* Main simulation loop — runs each timestep until stopped or time expires. */
  while (wb_robot_step(timestep) != -1) {
    if (timer_expired(timer)) {
      stop_belt(belt_motor, timestep);
      break;
    }
  }

  /* Clean up the Webots robot API resources. */
  wb_robot_cleanup();
  return EXIT_SUCCESS;
}