/*
 * What the robot program assumes about its own hardware.
 * The simulator has its own "true" values in sim/hardware.py; keep them in
 * sync, or change one on purpose to see how the algorithm copes with a
 * badly calibrated robot.
 */
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#define ROBOT_WHEEL_DIAMETER_MM 65
/* Rear wheels: 180 mm over the outer faces, minus one 26 mm tyre. */
#define ROBOT_TRACK_MM 154            /* distance between wheel centers */

/* Real housing. The sonar sits on the centerline, so a side reading must
   stay above half of this width or the body hits the wall. */
#define ROBOT_BODY_WIDTH_MM 180
#define ROBOT_BODY_LENGTH_MM 220
/* Rear axle: 200 mm of body in front of the axle, 20 mm behind it.
   Front corner then swings on a 219 mm radius (diameter 440 mm), so a
   centered spin does not fit in a 400 mm corridor. */
#define ROBOT_AXLE_FROM_FRONT_MM 200
/* Servo shaft behind the front edge, HC-SR04 transducers in front of the shaft. */
#define ROBOT_SERVO_FROM_FRONT_MM 20
#define ROBOT_SONAR_ARM_MM 15

/* DC 1:48 motor: 200 rpm @ 6 V, about 4.2 V after the L293D drop. */
#define ROBOT_MOTOR_RPM_FULL_PWM 140

/* SG90: 0.1 s / 60 deg @ 4.8 V. */
#define SERVO_DEG_PER_S 600
#define SERVO_SETTLE_MS 20
#define SERVO_CENTER_DEG 90

/* HC-SR04 recommended measurement cycle. */
#define SONAR_MIN_CYCLE_MS 60

#endif
