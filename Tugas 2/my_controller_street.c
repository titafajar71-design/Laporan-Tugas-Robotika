/* ============================================================
 * IDENTITAS PROGRAM
 * Nama file : my_controller_street.c
 * Project   : 2 - Line Follower Non-PID
 * Robot     : e-puck + 3 ground sensor (Webots R2025a)
 * World     : Robotika1.wbt
 * Nama/NIM  : [ISI]
 * Catatan   : disusun ulang dari my_controller_street.exe
 * ============================================================ */

/* ---------- 1. LIBRARY ---------- */
#include <math.h>
#include <stdio.h>
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>

/* ---------- 2. PARAMETER KENDALI ---------- */
#define THRESHOLD     550.0  /* di bawah nilai ini = garis hitam */
#define SPEED_FORWARD 1.8    /* rad/s, kedua roda saat lurus */
#define SPEED_OUTER   2.0    /* rad/s, roda luar saat belok */
#define SPEED_INNER   0.7    /* rad/s, roda dalam saat belok */
#define PRINT_PERIOD  0.5    /* detik */

int main(void) {
  /* ---------- 3. INISIALISASI PERANGKAT ---------- */
  wb_robot_init();
  int time_step = (int)wb_robot_get_basic_time_step();

  WbDeviceTag gs0 = wb_robot_get_device("gs0");  /* kiri */
  WbDeviceTag gs1 = wb_robot_get_device("gs1");  /* tengah */
  WbDeviceTag gs2 = wb_robot_get_device("gs2");  /* kanan */
  WbDeviceTag left_motor = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");

  if (!gs0 || !gs1 || !gs2 || !left_motor || !right_motor) {
    fprintf(stderr, "Missing sensor or motor\n");
    wb_robot_cleanup();
    return 1;
  }

  wb_distance_sensor_enable(gs0, time_step);
  wb_distance_sensor_enable(gs1, time_step);
  wb_distance_sensor_enable(gs2, time_step);

  /* mode kendali kecepatan */
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  double next_print = 0.0;

  while (wb_robot_step(time_step) != -1) {
    /* ---------- 4. PEMBACAAN SENSOR ---------- */
    double t = wb_robot_get_time();
    double v0 = wb_distance_sensor_get_value(gs0);
    double v1 = wb_distance_sensor_get_value(gs1);
    double v2 = wb_distance_sensor_get_value(gs2);
    int left_black = v0 < THRESHOLD;
    int center_black = v1 < THRESHOLD;
    int right_black = v2 < THRESHOLD;

    /* ---------- 5. KEPUTUSAN GERAK ---------- */
    double left, right;
    const char *state;
    if (left_black && !right_black) {
      left = SPEED_INNER;  right = SPEED_OUTER;      /* belok kiri */
      state = "FOLLOW_LEFT";
    } else if (right_black && !left_black) {
      left = SPEED_OUTER;  right = SPEED_INNER;      /* belok kanan */
      state = "FOLLOW_RIGHT";
    } else if (center_black) {
      left = SPEED_FORWARD;  right = SPEED_FORWARD;  /* lurus */
      state = "FOLLOW_STRAIGHT";
    } else {
      left = 0.0;  right = 0.0;                      /* garis hilang: berhenti */
      state = "STOP_LINE_LOST";
    }

    /* ---------- 6. KENDALI MOTOR ---------- */
    wb_motor_set_velocity(left_motor, left);
    wb_motor_set_velocity(right_motor, right);

    /* ---------- 7. MONITORING ---------- */
    if (t >= next_print) {
      printf("t=%.2f | gs0=%.1f gs1=%.1f gs2=%.1f | L=%.2f R=%.2f | %s\n",
             t, v0, v1, v2, left, right, state);
      fflush(stdout);
      next_print = t + PRINT_PERIOD;
    }
  }

  wb_robot_cleanup();
  return 0;
}
