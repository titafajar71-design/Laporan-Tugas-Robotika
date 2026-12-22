/*
 * Controller : my_controller_pid
 * Robot      : e-puck (Webots R2025a)
 * Tugas 3    : Line follower dengan kendali PID
 *
 * Fitur
 *  1. 2 motor penggerak, 5 sensor garis (gs0..gs4) berjajar di depan bawah robot
 *  2. Kendali PID dari posisi garis -> koreksi kecepatan roda kiri/kanan
 *  3. Persimpangan: arah ditentukan oleh URUTAN NAVIGASI (nav_sequence)
 *  4. Gerak mundur (recovery):
 *       - jalur buntu (spur)  : masuk, mentok, mundur keluar, belok lagi
 *       - kehilangan garis    : mundur sampai garis ditemukan lagi
 *  5. Dua set parameter PID untuk perbandingan sebelum / sesudah tuning
 *     (ubah TUNING_MODE di bawah, lalu Build dan Reload)
 *
 * Skenario pengujian yang dicatat di Console:
 *   A lurus | B belokan kiri | C belokan kanan | D persimpangan sesuai perintah
 *   E kehilangan garis + recovery | F mundur (jalur buntu / pemulihan posisi)
 *
 * Sensor: gs0 paling kiri ... gs4 paling kanan.
 * Nilai sensor dinormalisasi otomatis menjadi "kegelapan" d = 0 (putih) .. 1 (hitam).
 */

#include <math.h>
#include <stdio.h>
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>

/* ====================================================================
 *  PILIH MODE:  0 = SEBELUM tuning (asal-asalan)
 *               1 = SESUDAH tuning (hasil tuning)
 * ==================================================================== */
#define TUNING_MODE 1

#if TUNING_MODE == 0
  #define KP 8.0       /* tebakan awal: Kp terlalu besar, tanpa Ki dan Kd -> robot bergoyang */
  #define KI 0.0
  #define KD 0.0
  #define MODE_NAME "SEBELUM tuning"
#else
  #define KP 2.0       /* hasil tuning (lihat panduan tuning) */
  #define KI 0.02
  #define KD 0.10
  #define MODE_NAME "SESUDAH tuning"
#endif

/* ---------- parameter robot dan gerak ---------- */
#define NS            5          /* jumlah sensor garis */
#define R_WHEEL       0.0205     /* jari-jari roda (m) */
#define MAX_SPEED     6.28       /* kecepatan roda maksimum (rad/s) */
#define BASE_SPEED    5.0        /* kecepatan dasar jalur lurus (rad/s) */
#define SLOW_FACTOR   0.45       /* pengurangan kecepatan saat error besar */
#define I_MAX         3.0        /* batas integral (anti-windup) */
#define E_FILTER      0.25       /* filter low-pass error sebelum diturunkan (suku D) */

#define ADV_SPEED     3.0        /* kecepatan maju di persimpangan */
#define ADV_DIST      0.040      /* jarak maju agar poros roda di tengah persimpangan (m) */
#define STRAIGHT_DIST 0.030      /* jarak maju lurus melewati persimpangan (m) */
#define PIVOT_SPEED   2.0        /* kecepatan putar di tempat */
#define REV_SPEED     2.5        /* kecepatan mundur */
#define COOLDOWN      0.45       /* waktu (s) abaikan persimpangan setelah lewat */
#define GAP_TIME      0.8        /* garis hilang > ini (di luar spur) -> mundur */
#define DEADEND_TIME  0.15       /* garis hilang > ini (di dalam spur) -> mundur keluar */
#define CAL_START     0.5        /* detik: abaikan sebelum ini (robot masih menempel ke lantai) */
#define CAL_END       1.0        /* detik: robot diam dan kalibrasi hitam/putih sampai sini */
#define PIVOT_TIMEOUT 4.0        /* putar di tempat > ini -> dibatalkan (cegah muter terus) */

/* ---------- urutan navigasi di persimpangan ---------- */
typedef enum {
  NAV_STRAIGHT,     /* terus lurus */
  NAV_LEFT,         /* belok kiri */
  NAV_RIGHT,        /* belok kanan */
  NAV_SPUR_RIGHT,   /* masuk jalur buntu di kanan -> mundur keluar -> kembali ke arah semula */
  NAV_SPUR_LEFT     /* idem, jalur buntu di kiri */
} NavCmd;

/* Satu putaran penuh melewati 6 persimpangan / percabangan, lalu diulang */
static const NavCmd nav_sequence[] = {
  NAV_STRAIGHT,     /* 1: persimpangan, dari barat menuju timur   */
  NAV_RIGHT,        /* 2: persimpangan, dari utara menuju selatan  */
  NAV_STRAIGHT,     /* 3: percabangan bawah, lewati saja */
  NAV_STRAIGHT,     /* 4: persimpangan, dari selatan menuju utara  */
  NAV_LEFT,         /* 5: persimpangan, dari timur menuju barat    */
  NAV_STRAIGHT      /* 6: percabangan bawah, lewati saja           */
};
/* Jenis persimpangan yang diharapkan untuk tiap perintah di atas (urutannya harus sama).
 * Persimpangan yang jenisnya tidak cocok diabaikan, sehingga urutan navigasi tidak bergeser. */
typedef enum { JT_CROSS, JT_RIGHT, JT_LEFT } JType;
static const JType nav_type[] = {
  JT_CROSS,         /* 1 */
  JT_CROSS,         /* 2 */
  JT_RIGHT,         /* 3: cabang di sisi kanan (jalur buntu) */
  JT_CROSS,         /* 4 */
  JT_CROSS,         /* 5 */
  JT_LEFT           /* 6: cabang di sisi kiri (jalur buntu, dilewati) */
};
static const char *JT_NAME[] = {"PEREMPATAN", "CABANG-KANAN", "CABANG-KIRI"};
#define NAV_LEN ((int)(sizeof(nav_sequence) / sizeof(nav_sequence[0])))
static const char *NAV_NAME[] = {"LURUS", "KIRI", "KANAN", "SPUR-KANAN", "SPUR-KIRI"};

typedef enum {
  ST_FOLLOW,        /* ikuti garis dengan PID */
  ST_ADVANCE,       /* maju sedikit di persimpangan */
  ST_PIVOT_LEAVE,   /* putar di tempat sampai meninggalkan garis lama */
  ST_PIVOT_FIND,    /* putar sampai menemukan garis baru */
  ST_REVERSE_OUT,   /* mundur keluar dari jalur buntu */
  ST_REVERSE_FIND   /* mundur karena kehilangan garis */
} State;
static const char *ST_NAME[] = {"PID", "MAJU", "PUTAR-1", "PUTAR-2", "MUNDUR-KELUAR", "MUNDUR-CARI"};

static double clampd(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

/* Cetak skenario A/B/C hanya saat berganti (dengan jeda minimal 0.5 s) */
static void scenario_ab(char c, const char *msg, double t) {
  static char cur = 0;
  static double last = -10.0;
  if (c != cur && t - last > 0.5) {
    printf("[%.2f] >>> SKENARIO %c: %s\n", t, c, msg);
    cur = c;
    last = t;
  }
}

int main(void) {
  wb_robot_init();
  const double dt = wb_robot_get_basic_time_step() / 1000.0;
  const int step = (int)wb_robot_get_basic_time_step();

  /* ---------- perangkat ---------- */
  WbDeviceTag gs[NS];
  char name[8];
  for (int i = 0; i < NS; i++) {
    sprintf(name, "gs%d", i);
    gs[i] = wb_robot_get_device(name);
    wb_distance_sensor_enable(gs[i], step);
  }
  WbDeviceTag lm = wb_robot_get_device("left wheel motor");
  WbDeviceTag rm = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(lm, INFINITY);
  wb_motor_set_position(rm, INFINITY);
  wb_motor_set_velocity(lm, 0.0);
  wb_motor_set_velocity(rm, 0.0);

  /* bobot posisi: negatif = kiri, positif = kanan */
  const double Wt[NS] = {-2.0, -1.0, 0.0, 1.0, 2.0};

  /* ---------- variabel keadaan ---------- */
  State state = ST_FOLLOW;
  double vmin = 1e9, vmax = -1e9;          /* kalibrasi otomatis */
  double d[NS], raw[NS];
  int black[NS];
  double e = 0, e_f = 0, e_f_prev = 0, integ = 0, deriv_f = 0, u = 0;
  double last_e = 0;
  double lost_time = 0;
  int jcount = 0;
  double cooldown_until = 0;
  double st_t0 = 0, st_dur = 0;
  NavCmd pending = NAV_STRAIGHT;           /* perintah yang sedang dieksekusi */
  int nav_idx = 0;
  int in_spur = 0;
  NavCmd spur_exit = NAV_LEFT;
  int rev_ok = 0;

  /* ---------- statistik untuk perbandingan tuning ---------- */
  double lap_t0 = 0, sum_abs_e = 0, sum_t = 0, max_abs_e = 0;
  double sum_du = 0;
  int n_steps = 0, n_recovery = 0, lap = 0;
  double next_log = 0;
  int calib_checked = 0;
  double u_f = 0, piv_t0 = 0;
  double odo = 0, spur_odo0 = 0, last_vl = 0, last_vr = 0;   /* odometri: jarak tempuh (m) */

  printf("=== PID line follower | %s | Kp=%.2f Ki=%.2f Kd=%.2f ===\n", MODE_NAME, KP, KI, KD);

  while (wb_robot_step(step) != -1) {
    const double t = wb_robot_get_time();

    /* ===== 1. BACA SENSOR + NORMALISASI ===== */
    odo += R_WHEEL * (last_vl + last_vr) / 2.0 * dt;     /* jarak yang ditempuh sejak langkah lalu */
    int valid = 1;
    for (int i = 0; i < NS; i++) {
      raw[i] = wb_distance_sensor_get_value(gs[i]);
      if (raw[i] != raw[i]) valid = 0;                 /* NaN: sensor belum siap */
    }
    if (!valid) continue;

    /* Kalibrasi hitam/putih: hanya pada jendela CAL_START..CAL_END (robot diam).
     * Nilai sesaat di awal simulasi diabaikan supaya putih tidak terbaca "abu-abu".
     * Jika selisihnya masih terlalu kecil, kalibrasi diteruskan. */
    if (t >= CAL_START && (t < CAL_END || vmax - vmin < 100.0)) {
      for (int i = 0; i < NS; i++) {
        if (raw[i] < vmin) vmin = raw[i];
        if (raw[i] > vmax) vmax = raw[i];
      }
    }
    double range = vmax - vmin;
    double sum_d = 0, wsum = 0;
    for (int i = 0; i < NS; i++) {
      d[i] = (range > 50.0) ? clampd((vmax - raw[i]) / range, 0.0, 1.0) : 0.0;
      black[i] = d[i] > 0.5;
      sum_d += d[i];
      wsum += Wt[i] * d[i];
    }
    int lost = (sum_d < 0.25);
    double pos = lost ? 0.0 : wsum / sum_d;      /* posisi garis, -2 .. +2 */

    /* pola persimpangan: tiga sensor hitam berurutan dari tengah ke tepi */
    int jpat = (black[2] && black[3] && black[4]) || (black[0] && black[1] && black[2]);
    jcount = jpat ? jcount + 1 : 0;

    double vl = 0, vr = 0;

    /* debug: 2 detik pertama, tampilkan nilai mentah sensor tiap 0.2 s */
    {
      static double next_dbg = 0;
      if (t < 2.0 && t >= next_dbg) {
        printf("[DEBUG t=%.2f] raw=[%.0f %.0f %.0f %.0f %.0f]\n", t, raw[0], raw[1], raw[2], raw[3], raw[4]);
        next_dbg = t + 0.2;
      }
    }

    /* diagnosis sensor: cek sekali pada detik ke-1 */
    if (!calib_checked && t > 1.0) {
      calib_checked = 1;
      printf("[Kalibrasi] nilai sensor min=%.0f maks=%.0f (selisih %.0f)\n", vmin, vmax, range);
      if (range < 50.0)
        printf("[PERINGATAN] Sensor garis tidak membedakan hitam/putih! Cek world: nama gs0..gs4, "
               "tinggi sensor, dan tekstur track3.png.\n");
    }

    if (t < CAL_END) {                                    /* diam dulu selama kalibrasi */
      wb_motor_set_velocity(lm, 0.0);
      wb_motor_set_velocity(rm, 0.0);
      continue;
    }

    /* ===== 2. MESIN KEADAAN ===== */
    switch (state) {

    /* ---------------- IKUTI GARIS (PID) ---------------- */
    case ST_FOLLOW: {
      lost_time = lost ? lost_time + dt : 0.0;

      if (in_spur && lost_time > DEADEND_TIME) {          /* mentok di ujung jalur buntu */
        state = ST_REVERSE_OUT;
        printf("[%.2f] >>> SKENARIO F: ujung jalur buntu -> MUNDUR keluar\n", t);
        n_recovery++;
        break;
      }
      if (!in_spur && lost_time > GAP_TIME) {             /* kehilangan garis */
        state = ST_REVERSE_FIND; rev_ok = 0;
        printf("[%.2f] >>> SKENARIO E: garis hilang -> recovery, MUNDUR (skenario F)\n", t);
        n_recovery++;
        break;
      }
      if (lost) {                                         /* celah pendek: lurus pelan */
        vl = vr = BASE_SPEED * 0.5;
        break;
      }

      int jt_ok = 0;
      JType jt = JT_CROSS;
      if (jcount >= 2 && t > cooldown_until) {            /* ada pola persimpangan */
        int lb = black[0] && black[1] && black[2];
        int rb = black[2] && black[3] && black[4];
        jt = (lb && rb) ? JT_CROSS : (rb ? JT_RIGHT : JT_LEFT);

        if (fabs(u_f) > 0.5) {
          /* sedang di tikungan: persimpangan di lintasan ini hanya ada di jalur lurus -> abaikan */
          printf("[%.2f] [POLA] d=[%.1f %.1f %.1f %.1f %.1f] %s saat berbelok (|u|=%.2f) -> diabaikan\n",
                 t, d[0], d[1], d[2], d[3], d[4], JT_NAME[jt], fabs(u_f));
          cooldown_until = t + 0.2;
        } else {
          /* cari posisi perintah yang cocok dengan jenis persimpangan ini */
          int k = -1;
          if (jt == nav_type[nav_idx]) {
            k = nav_idx;
          } else if (jt == JT_CROSS) {                    /* perempatan, padahal diharapkan cabang: cabang terlewat */
            for (int j = 1; j < NAV_LEN; j++) {
              int q = (nav_idx + j) % NAV_LEN;
              if (nav_type[q] == JT_CROSS) { k = q; break; }
            }
          } else {                                        /* cabang kanan/kiri: posisinya unik di urutan */
            for (int q = 0; q < NAV_LEN; q++)
              if (nav_type[q] == jt) { k = q; break; }
          }
          if (k >= 0) {
            if (k != nav_idx)
              printf("[%.2f] [SINKRON] terdeteksi %s -> urutan navigasi disesuaikan dari #%d ke #%d\n",
                     t, JT_NAME[jt], nav_idx + 1, k + 1);
            nav_idx = k;
            jt_ok = 1;
          } else {
            printf("[%.2f] [POLA] d=[%.1f %.1f %.1f %.1f %.1f] %s tidak dikenali -> diabaikan\n",
                   t, d[0], d[1], d[2], d[3], d[4], JT_NAME[jt]);
            cooldown_until = t + COOLDOWN;
          }
        }
      }
      if (jt_ok) {                                        /* persimpangan sesuai harapan */
        pending = nav_sequence[nav_idx];
        printf("[%.2f] >>> SKENARIO D: persimpangan #%d (%s) -> perintah: %s\n", t, nav_idx + 1, JT_NAME[jt], NAV_NAME[pending]);
        nav_idx++;
        if (nav_idx >= NAV_LEN) {                         /* satu putaran selesai */
          nav_idx = 0;
          lap++;
          double lt = t - lap_t0;
          printf("---- PUTARAN %d | waktu %.1f s | rata2|e|=%.3f | maks|e|=%.2f | "
                 "getaran kemudi=%.3f | recovery=%d ----\n",
                 lap, lt, sum_t > 0 ? sum_abs_e / sum_t : 0.0, max_abs_e,
                 n_steps > 0 ? sum_du / n_steps : 0.0, n_recovery);
          lap_t0 = t; sum_abs_e = sum_t = max_abs_e = 0; sum_du = 0; n_steps = 0; n_recovery = 0;
        }
        state = ST_ADVANCE;
        vl = vr = ADV_SPEED;
        st_t0 = t;
        st_dur = ((pending == NAV_STRAIGHT) ? STRAIGHT_DIST : ADV_DIST) / (ADV_SPEED * R_WHEEL);
        break;
      }

      /* ---- PID ---- */
      e = pos;
      integ = clampd(integ + e * dt, -I_MAX, I_MAX);
      e_f += E_FILTER * (e - e_f);                        /* error yang sudah dihaluskan */
      deriv_f = (e_f - e_f_prev) / dt;                    /* suku derivatif */
      e_f_prev = e_f;
      u = KP * e + KI * integ + KD * deriv_f;
      double v = BASE_SPEED * (1.0 - SLOW_FACTOR * fmin(fabs(e), 2.0) / 2.0);
      vl = v + u;                                         /* e>0: garis di kanan -> belok kanan */
      vr = v - u;
      last_e = e;
      u_f += 0.1 * (u - u_f);                             /* penanda belokan */
      if (u_f < -0.6)      scenario_ab('B', "mengikuti belokan kiri", t);
      else if (u_f > 0.6)  scenario_ab('C', "mengikuti belokan kanan", t);
      else if (fabs(u_f) < 0.3) scenario_ab('A', "bergerak lurus", t);

      /* statistik */
      sum_abs_e += fabs(e) * dt; sum_t += dt; n_steps++;
      if (fabs(e) > max_abs_e) max_abs_e = fabs(e);
      static double u_old = 0;                            /* getaran kemudi = rata2 |perubahan u| */
      sum_du += fabs(u - u_old);
      u_old = u;
      break;
    }

    /* ---------------- MAJU DI PERSIMPANGAN ---------------- */
    case ST_ADVANCE:
      vl = vr = ADV_SPEED;
      if (t - st_t0 >= st_dur) {
        if (pending == NAV_STRAIGHT) {
          state = ST_FOLLOW; cooldown_until = t + COOLDOWN;
          integ = 0; e_f = e_f_prev = 0; deriv_f = 0;
        } else {
          state = ST_PIVOT_LEAVE;
          piv_t0 = t;
        }
      }
      break;

    /* ---------------- PUTAR DI TEMPAT ---------------- */
    case ST_PIVOT_LEAVE:
    case ST_PIVOT_FIND: {
      int dir = (pending == NAV_LEFT || pending == NAV_SPUR_LEFT) ? +1 : -1;  /* +1 kiri */
      vl = -dir * PIVOT_SPEED;
      vr =  dir * PIVOT_SPEED;
      if (t - piv_t0 > PIVOT_TIMEOUT) {                   /* terlalu lama berputar: batalkan */
        printf("[%.2f] [PERINGATAN] Putar > %.0f s tanpa menemukan garis -> dibatalkan\n", t, PIVOT_TIMEOUT);
        state = ST_FOLLOW;
        cooldown_until = t + COOLDOWN;
        integ = 0; e_f = e_f_prev = 0; deriv_f = 0; lost_time = 0; in_spur = 0;
      } else if (state == ST_PIVOT_LEAVE) {
        if (d[2] < 0.35) state = ST_PIVOT_FIND;           /* sudah lepas dari garis lama */
      } else if (d[2] > 0.6) {                            /* garis baru ditemukan */
        state = ST_FOLLOW;
        cooldown_until = t + COOLDOWN;
        integ = 0; e_f = e_f_prev = 0; deriv_f = 0; lost_time = 0;
        if (pending == NAV_SPUR_RIGHT) { in_spur = 1; spur_odo0 = odo; spur_exit = NAV_LEFT;  printf("[%.2f] Masuk jalur buntu (kanan)\n", t); }
        if (pending == NAV_SPUR_LEFT)  { in_spur = 1; spur_odo0 = odo; spur_exit = NAV_RIGHT; printf("[%.2f] Masuk jalur buntu (kiri)\n", t); }
      }
      break;
    }

    /* ---------------- MUNDUR KELUAR DARI JALUR BUNTU ---------------- */
    case ST_REVERSE_OUT:
      vl = vr = -REV_SPEED;
      if (odo - spur_odo0 <= 0.0) {                       /* sudah mundur sejauh saat masuk: tepat di percabangan */
        pending = spur_exit;                              /* belok balik ke arah semula */
        in_spur = 0;
        state = ST_PIVOT_LEAVE;
        piv_t0 = t;
        printf("[%.2f] Kembali ke percabangan (jarak mundur sesuai odometri) -> belok %s\n", t, NAV_NAME[pending]);
      } else if (jcount >= 2) {                           /* cadangan: sensor sudah menyentuh jalur utama */
        pending = spur_exit;
        in_spur = 0;
        state = ST_ADVANCE;
        st_t0 = t;
        st_dur = ADV_DIST / (ADV_SPEED * R_WHEEL);
        printf("[%.2f] Kembali ke jalur utama (deteksi sensor) -> belok %s\n", t, NAV_NAME[pending]);
      }
      break;

    /* ---------------- MUNDUR CARI GARIS (PEMULIHAN) ---------------- */
    case ST_REVERSE_FIND:
      vl = vr = -REV_SPEED;
      rev_ok = (!lost && d[2] > 0.5) ? rev_ok + 1 : 0;
      if (rev_ok >= 2) {
        state = ST_FOLLOW;
        integ = 0; e_f = e_f_prev = 0; deriv_f = 0; lost_time = 0;
        cooldown_until = t + COOLDOWN;
        printf("[%.2f] Garis ditemukan lagi -> lanjut PID\n", t);
      }
      break;
    }

    /* ===== 3. KIRIM KE MOTOR ===== */
    vl = clampd(vl, -MAX_SPEED, MAX_SPEED);
    vr = clampd(vr, -MAX_SPEED, MAX_SPEED);
    wb_motor_set_velocity(lm, vl);
    wb_motor_set_velocity(rm, vr);
    last_vl = vl; last_vr = vr;

    /* ===== 4. LOG TIAP 0.5 DETIK ===== */
    if (t >= next_log) {
      printf("t=%6.2f | %-13s | d=[%.1f %.1f %.1f %.1f %.1f] e=%+.2f | I=%+.2f D=%+.2f u=%+.2f | L=%+.2f R=%+.2f\n",
             t, ST_NAME[state], d[0], d[1], d[2], d[3], d[4], pos, integ, deriv_f, u, vl, vr);
      fflush(stdout);
      next_log = t + 0.5;
    }
    (void)last_e;
  }

  wb_robot_cleanup();
  return 0;
}
