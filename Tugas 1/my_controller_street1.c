/*
 * Controller : my_controller_street1
 * Robot      : e-puck (Webots R2025a)
 * Tugas 1    : robot bergerak bebas di arena tanpa menabrak
 *              dinding / kotak (termasuk saat di pojok).
 *
 * Sensor     : 3 distance sensor tipe "generic", masing-masing 3 rays
 *              ds_left, ds_center, ds_right
 *              Nilai 0..1000, makin besar = halangan makin dekat.
 *
 * Mode       : FORWARD -> jalan bebas / belok halus
 *              BACK    -> mundur sedikit kalau terlalu dekat
 *              TURN    -> putar di tempat sampai jalur depan bersih
 */

#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>
#include <stdio.h>
#include <stdlib.h>

#define TIME_STEP   32
#define MAX_SPEED   6.28
#define CRUISE      4.0      /* kecepatan jalan lurus */
#define TURN_SPEED  3.5      /* kecepatan putar di tempat */
#define BACK_SPEED  3.0      /* kecepatan mundur */
#define K_STEER     0.006    /* gain belok halus */
#define DETECT      60.0     /* halangan terdeteksi */
#define DANGER      450.0    /* halangan dekat -> putar di tempat */
#define CLOSE       700.0    /* halangan sangat dekat -> mundur dulu */
#define BACK_STEPS  10       /* lama mundur */
#define EXTRA_STEPS 6        /* putar tambahan setelah jalur bersih */
#define MAX_TURN    70       /* batas putar sebelum ganti arah */

enum { FORWARD, BACK, TURN };

static int pick_dir(double l, double r) {
  /* +1 = belok kiri, -1 = belok kanan; pilih sisi yang lebih lega */
  if (r > l) return 1;
  if (l > r) return -1;
  return (rand() % 2) ? 1 : -1;
}

int main(int argc, char **argv) {
  wb_robot_init();
  srand(1234);

  WbDeviceTag left_motor  = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor,  INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor,  0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  WbDeviceTag ds_left   = wb_robot_get_device("ds_left");
  WbDeviceTag ds_center = wb_robot_get_device("ds_center");
  WbDeviceTag ds_right  = wb_robot_get_device("ds_right");
  wb_distance_sensor_enable(ds_left,   TIME_STEP);
  wb_distance_sensor_enable(ds_center, TIME_STEP);
  wb_distance_sensor_enable(ds_right,  TIME_STEP);

  int mode = FORWARD;
  int timer = 0;          /* hitung langkah di mode BACK / TURN */
  int clear_count = 0;    /* berapa langkah jalur sudah bersih */
  int turn_dir = 1;
  int wander_steps = 0;
  double wander = 0.0;
  int counter = 0;

  while (wb_robot_step(TIME_STEP) != -1) {
    double l = wb_distance_sensor_get_value(ds_left);
    double c = wb_distance_sensor_get_value(ds_center);
    double r = wb_distance_sensor_get_value(ds_right);
    int clear = (l < DETECT && c < DETECT && r < DETECT);

    double left_speed = 0.0, right_speed = 0.0;

    if (mode == BACK) {
      left_speed  = -BACK_SPEED;
      right_speed = -BACK_SPEED;
      if (--timer <= 0) {
        mode = TURN;
        timer = 0;
        clear_count = 0;
      }
    } else if (mode == TURN) {
      /* putar terus ke arah yang sama sampai jalur bersih */
      left_speed  = -turn_dir * TURN_SPEED;
      right_speed =  turn_dir * TURN_SPEED;
      timer++;
      clear_count = clear ? clear_count + 1 : 0;
      if (clear_count >= EXTRA_STEPS) {
        mode = FORWARD;
      } else if (timer > MAX_TURN) {
        /* masih buntu: mundur, lalu coba arah sebaliknya */
        turn_dir = -turn_dir;
        mode = BACK;
        timer = BACK_STEPS;
      }
    } else { /* FORWARD */
      if (c > CLOSE || l > CLOSE || r > CLOSE) {
        turn_dir = pick_dir(l, r);
        mode = BACK;
        timer = BACK_STEPS;
      } else if (c > DANGER || l > DANGER || r > DANGER) {
        turn_dir = pick_dir(l, r);
        mode = TURN;
        timer = 0;
        clear_count = 0;
      } else if (c > DETECT || l > DETECT || r > DETECT) {
        /* belok halus menjauh dari sisi yang lebih dekat */
        double diff = r - l;
        left_speed  = CRUISE - K_STEER * diff * MAX_SPEED - c * 0.003;
        right_speed = CRUISE + K_STEER * diff * MAX_SPEED - c * 0.003;
      } else {
        if (wander_steps <= 0) {
          wander = ((rand() % 100) - 50) / 50.0;
          wander_steps = 20 + rand() % 40;
        }
        wander_steps--;
        left_speed  = CRUISE - wander * 1.2;
        right_speed = CRUISE + wander * 1.2;
      }
    }

    if (left_speed  >  MAX_SPEED) left_speed  =  MAX_SPEED;
    if (left_speed  < -MAX_SPEED) left_speed  = -MAX_SPEED;
    if (right_speed >  MAX_SPEED) right_speed =  MAX_SPEED;
    if (right_speed < -MAX_SPEED) right_speed = -MAX_SPEED;

    wb_motor_set_velocity(left_motor,  left_speed);
    wb_motor_set_velocity(right_motor, right_speed);

    if (++counter % 10 == 0)
      printf("ds_left=%.0f  ds_center=%.0f  ds_right=%.0f | mode=%s L=%.2f R=%.2f\n",
             l, c, r, mode == FORWARD ? "MAJU" : (mode == BACK ? "MUNDUR" : "PUTAR"),
             left_speed, right_speed);
  }

  wb_robot_cleanup();
  return 0;
}