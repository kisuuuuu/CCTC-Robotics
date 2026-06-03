/*
 * Description:  UR arm + gripper controller for pick-and-place of a can.
 *
 * State machine:
 *   WAITING      → Polls distance sensor; grasps when a can is detected (<500)
 *   GRASPING     → Closes fingers, then rotates the arm to the drop position
 *   ROTATING     → Waits until wrist_1 reaches the target angle (< -2.3 rad)
 *   RELEASING    → Opens fingers, then rotates the arm back to home
 *   ROTATING_BACK→ Waits until wrist_1 returns to home angle (> -0.1 rad)
 *
 * Usage: ./controller [speed]
 *   speed — optional arm joint velocity in rad/s (default: 1.0)
 */

#include <stdio.h>
#include <webots/distance_sensor.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>

/* Simulation timestep in milliseconds. */
#define TIME_STEP 32

/* Number of arm joints and finger joints. */
#define NUM_ARM_JOINTS    4
#define NUM_HAND_JOINTS   3

/* Distance sensor threshold: can is detected when reading drops below this. */
#define DETECTION_THRESHOLD  500.0

/* Wrist angle thresholds for state transitions. */
#define WRIST_DROP_ANGLE   -2.3   /* Arm has rotated far enough to drop the can  */
#define WRIST_HOME_ANGLE   -0.1   /* Arm has returned close enough to home       */

/* Finger close position (rad) and a countdown duration (timesteps). */
#define FINGER_CLOSE_POS    0.85
#define SETTLE_COUNTER      8     /* Timesteps to wait after a grasp/release     */

/* Default arm joint speed if none is supplied via argv. */
#define DEFAULT_SPEED       1.0

/* -----------------------------------------------------------------------
 * Robot state machine states.
 * ----------------------------------------------------------------------- */
typedef enum {
  WAITING,        /* Idle — scanning for a can on the conveyor     */
  GRASPING,       /* Fingers closing around the can                */
  ROTATING,       /* Arm moving toward the drop position           */
  RELEASING,      /* Fingers opening to drop the can               */
  ROTATING_BACK   /* Arm returning to the home/waiting position     */
} State;

/* -----------------------------------------------------------------------
 * Device handles — grouped for clarity.
 * ----------------------------------------------------------------------- */
typedef struct {
  WbDeviceTag hand_motors[NUM_HAND_JOINTS];   /* Finger joints          */
  WbDeviceTag ur_motors[NUM_ARM_JOINTS];      /* UR arm joints           */
  WbDeviceTag distance_sensor;               /* Detects incoming can    */
  WbDeviceTag position_sensor;              /* Monitors wrist_1 angle  */
} RobotDevices;

/* -----------------------------------------------------------------------
 * Initialise and return all device handles.
 * Sets arm joint velocities and enables sensors.
 * ----------------------------------------------------------------------- */
static RobotDevices init_devices(double speed) {
  RobotDevices dev;

  /* Finger (gripper) joints. */
  dev.hand_motors[0] = wb_robot_get_device("finger_1_joint_1");
  dev.hand_motors[1] = wb_robot_get_device("finger_2_joint_1");
  dev.hand_motors[2] = wb_robot_get_device("finger_middle_joint_1");

  /* UR arm joints. */
  dev.ur_motors[0] = wb_robot_get_device("shoulder_lift_joint");
  dev.ur_motors[1] = wb_robot_get_device("elbow_joint");
  dev.ur_motors[2] = wb_robot_get_device("wrist_1_joint");
  dev.ur_motors[3] = wb_robot_get_device("wrist_2_joint");

  /* Apply the requested velocity to every arm joint. */
  for (int i = 0; i < NUM_ARM_JOINTS; ++i)
    wb_motor_set_velocity(dev.ur_motors[i], speed);

  /* Distance sensor — detects when a can is close enough to grasp. */
  dev.distance_sensor = wb_robot_get_device("distance sensor");
  wb_distance_sensor_enable(dev.distance_sensor, TIME_STEP);

  /* Position sensor on wrist_1 — used to detect rotation milestones. */
  dev.position_sensor = wb_robot_get_device("wrist_1_joint_sensor");
  wb_position_sensor_enable(dev.position_sensor, TIME_STEP);

  return dev;
}

/* -----------------------------------------------------------------------
 * Close all finger joints to FINGER_CLOSE_POS to grasp the can.
 * ----------------------------------------------------------------------- */
static void close_fingers(const RobotDevices *dev) {
  for (int i = 0; i < NUM_HAND_JOINTS; ++i)
    wb_motor_set_position(dev->hand_motors[i], FINGER_CLOSE_POS);
}

/* -----------------------------------------------------------------------
 * Open all finger joints to their minimum position to release the can.
 * ----------------------------------------------------------------------- */
static void open_fingers(const RobotDevices *dev) {
  for (int i = 0; i < NUM_HAND_JOINTS; ++i)
    wb_motor_set_position(dev->hand_motors[i],
                          wb_motor_get_min_position(dev->hand_motors[i]));
}

/* -----------------------------------------------------------------------
 * Command all UR arm joints to the given target positions.
 * ----------------------------------------------------------------------- */
static void set_arm_positions(const RobotDevices *dev, const double positions[NUM_ARM_JOINTS]) {
  for (int i = 0; i < NUM_ARM_JOINTS; ++i)
    wb_motor_set_position(dev->ur_motors[i], positions[i]);
}

/* -----------------------------------------------------------------------
 * Command all UR arm joints to 0.0 rad (home position).
 * ----------------------------------------------------------------------- */
static void reset_arm_to_home(const RobotDevices *dev) {
  for (int i = 0; i < NUM_ARM_JOINTS; ++i)
    wb_motor_set_position(dev->ur_motors[i], 0.0);
}

/* -----------------------------------------------------------------------
 * State-machine tick — called once per simulation step when the settle
 * counter has reached zero.  Returns the next state and updates *counter.
 * ----------------------------------------------------------------------- */
static State process_state(State state, int *counter,
                            const RobotDevices *dev,
                            const double drop_positions[NUM_ARM_JOINTS]) {
  switch (state) {

    /* Poll until the distance sensor detects a can. */
    case WAITING:
      if (wb_distance_sensor_get_value(dev->distance_sensor) < DETECTION_THRESHOLD) {
        printf("Grasping can\n");
        close_fingers(dev);
        *counter = SETTLE_COUNTER;   /* Wait for fingers to settle */
        return GRASPING;
      }
      break;

    /* Fingers have settled — begin rotating the arm to the drop position. */
    case GRASPING:
      printf("Rotating arm\n");
      set_arm_positions(dev, drop_positions);
      return ROTATING;

    /* Wait until wrist_1 reaches the drop angle. */
    case ROTATING:
      if (wb_position_sensor_get_value(dev->position_sensor) < WRIST_DROP_ANGLE) {
        printf("Releasing can\n");
        open_fingers(dev);
        *counter = SETTLE_COUNTER;   /* Wait for fingers to settle */
        return RELEASING;
      }
      break;

    /* Fingers have opened — rotate the arm back to home. */
    case RELEASING:
      printf("Rotating arm back\n");
      reset_arm_to_home(dev);
      return ROTATING_BACK;

    /* Wait until wrist_1 returns to the home angle. */
    case ROTATING_BACK:
      if (wb_position_sensor_get_value(dev->position_sensor) > WRIST_HOME_ANGLE) {
        printf("Waiting for can\n");
        return WAITING;
      }
      break;
  }

  return state;   /* No transition yet — stay in current state */
}

/* -----------------------------------------------------------------------
 * Main entry point.
 * ----------------------------------------------------------------------- */
int main(int argc, char **argv) {
  wb_robot_init();

  /* Parse optional speed argument; fall back to the default if absent. */
  double speed = DEFAULT_SPEED;
  if (argc == 2)
    sscanf(argv[1], "%lf", &speed);

  /* Target joint angles for the drop position [shoulder, elbow, wrist1, wrist2]. */
  const double drop_positions[NUM_ARM_JOINTS] = {-1.88, -2.14, -2.38, -1.51};

  /* Initialise all motors and sensors. */
  RobotDevices dev = init_devices(speed);

  State state   = WAITING;
  int   counter = 0;

  /* Main simulation loop — one tick per TIME_STEP milliseconds. */
  while (wb_robot_step(TIME_STEP) != -1) {
    /* Only evaluate state transitions once the settle counter expires. */
    if (counter <= 0)
      state = process_state(state, &counter, &dev, drop_positions);

    counter--;
  }

  wb_robot_cleanup();
  return 0;
}