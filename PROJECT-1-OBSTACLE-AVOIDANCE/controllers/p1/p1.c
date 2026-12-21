
/*
=========================================================
NAMA    : MISKY ANJANA LUBIS
NIM     : 24080960009
PROJECT : 1
JUDUL   : OBSTACLE AVOIDANCE
=========================================================

DESKRIPSI PROGRAM:
Program ini digunakan untuk mengendalikan robot E-Puck
agar dapat menghindari rintangan menggunakan 8 sensor
jarak (Distance Sensor) dan sistem kendali State Machine.

=========================================================
*/

// =======================================================
// 1. DEKLARASI LIBRARY
// =======================================================

// Library utama untuk menjalankan robot Webots.
#include <webots/robot.h>

// Library untuk mengendalikan motor roda.
#include <webots/motor.h>

// Library untuk membaca sensor jarak.
#include <webots/distance_sensor.h>

// Library untuk menampilkan informasi pada terminal.
#include <stdio.h>

// Library untuk operasi matematika.
#include <math.h>


// =======================================================
// 2. KONFIGURASI DASAR ROBOT
// =======================================================

// Menentukan waktu setiap langkah simulasi.
#define TIME_STEP 32

// Menentukan kecepatan maksimum motor E-Puck.
#define MAX_SPEED 6.28

// Nilai dasar sensor ketika tidak mendeteksi objek.
#define BASE_NOISE 70.0

// Batas maksimum nilai sensor yang dianggap valid.
#define SENSOR_MAX 4095.0


// =======================================================
// 3. PENGATURAN KECEPATAN MOTOR
// =======================================================

// Kecepatan robot ketika bergerak maju normal.
#define CRUISE 5.0

// Kecepatan robot ketika mendekati rintangan.
#define SLOW_SPEED 2.0

// Kecepatan putaran robot ketika menghindari rintangan.
#define TURN_SPEED 2.5

// Kecepatan robot ketika bergerak mundur.
#define REVERSE_SPEED 3.0


// =======================================================
// 4. PENGATURAN THRESHOLD SENSOR
// =======================================================

// Batas sensor untuk mengurangi kecepatan robot.
#define SLOW_TH 40.0

// Batas sensor untuk memulai gerakan berbelok.
#define TURN_TH 100.0

// Batas sensor ketika rintangan terlalu dekat.
#define STOP_TH 300.0

// Batas untuk mendeteksi kondisi kiri dan kanan buntu.
#define BLOCKED_TH 150.0

// Batas selisih sensor kiri dan kanan.
#define TIE_TH 15.0

// Nilai koreksi kemudi saat robot bergerak maju.
#define K_STEER 0.01


// =======================================================
// 5. PENGATURAN WAKTU GERAK ROBOT
// =======================================================

// Lama robot berhenti sementara.
#define STOP_STEPS 8

// Minimal langkah putaran sebelum robot boleh maju.
#define MIN_TURN_STEPS 6

// Jumlah langkah jalur harus bebas dari rintangan.
#define CLEAR_STEPS 5

// Batas maksimal langkah ketika robot berputar.
#define MAX_TURN_STEPS 150

// Lama waktu robot bergerak mundur.
#define REVERSE_STEPS 25


// =======================================================
// 6. DEKLARASI STATE DAN ARAH GERAK
// =======================================================

// Mendefinisikan empat kondisi utama gerakan robot.
typedef enum {
  ST_FORWARD,
  ST_STOP,
  ST_TURN,
  ST_REVERSE
} State;

// Mendefinisikan arah putaran robot.
typedef enum {
  DIR_LEFT = 1,
  DIR_RIGHT = -1
} Dir;


// =======================================================
// 7. FUNGSI PENGOLAHAN DATA DAN PEMBATAS KECEPATAN
// =======================================================

// Mengambil nilai terbesar dari dua bilangan.
static double max2(double a, double b) {
  return a > b ? a : b;
}

// Membatasi kecepatan motor agar tidak melebihi batas.
static double clamp(double x) {
  if (x > MAX_SPEED) return MAX_SPEED;
  if (x < -MAX_SPEED) return -MAX_SPEED;
  return x;
}


// =======================================================
// 8. FUNGSI VALIDASI SENSOR
// =======================================================

// Memeriksa apakah nilai sensor berada dalam rentang valid.
static int sensor_valid(double v) {
  return !isnan(v) && v >= 0.0 && v <= SENSOR_MAX * 1.05;
}


// =======================================================
// 9. FUNGSI MENENTUKAN ARAH BELOK
// =======================================================

// Memilih arah belok berdasarkan kondisi sensor kiri
// dan kanan agar robot memilih sisi yang lebih lega.
static Dir choose_dir(double leftAct, double rightAct, Dir last) {

  double diff = leftAct - rightAct;

  // Jika sisi kiri lebih dekat dengan rintangan,
  // robot memilih berbelok ke kanan.
  if (diff > TIE_TH) return DIR_RIGHT;

  // Jika sisi kanan lebih dekat dengan rintangan,
  // robot memilih berbelok ke kiri.
  if (diff < -TIE_TH) return DIR_LEFT;

  // Jika kedua sisi relatif seimbang,
  // robot mempertahankan arah belok sebelumnya.
  return last;
}


// =======================================================
// 10. FUNGSI MENAMPILKAN NAMA KONDISI ROBOT
// =======================================================

// Mengubah kode state menjadi teks agar mudah dibaca.
static const char *state_name(State s) {

  switch (s) {

    case ST_FORWARD:
      return "MAJU";

    case ST_STOP:
      return "BERHENTI";

    case ST_TURN:
      return "BELOK";

    default:
      return "MUNDUR";
  }
}


// =======================================================
// 11. PROGRAM UTAMA
// =======================================================

int main() {

  // -----------------------------------------------------
  // 11.1 INISIALISASI ROBOT
  // -----------------------------------------------------

  // Mengaktifkan sistem robot Webots.
  wb_robot_init();


  // -----------------------------------------------------
  // 11.2 INISIALISASI MOTOR
  // -----------------------------------------------------

  // Menghubungkan motor roda kiri dengan program.
  WbDeviceTag left_motor =
    wb_robot_get_device("left wheel motor");

  // Menghubungkan motor roda kanan dengan program.
  WbDeviceTag right_motor =
    wb_robot_get_device("right wheel motor");

  // Mengatur motor ke mode kecepatan.
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);

  // Menghentikan motor sebelum simulasi dimulai.
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);


  // -----------------------------------------------------
  // 11.3 INISIALISASI DELAPAN SENSOR JARAK
  // -----------------------------------------------------

  // Menyediakan tempat penyimpanan delapan sensor.
  WbDeviceTag ps[8];

  // Variabel untuk menyusun nama perangkat sensor.
  char name[4];

  // Menghubungkan dan mengaktifkan sensor satu per satu.
  for (int i = 0; i < 8; i++) {

    // Membentuk nama sensor, mulai dari ps0 sampai ps7.
    sprintf(name, "ps%d", i);

    // Menghubungkan sensor dengan perangkat Webots.
    ps[i] = wb_robot_get_device(name);

    // Mengaktifkan pembacaan sensor.
    wb_distance_sensor_enable(ps[i], TIME_STEP);
  }


  // -----------------------------------------------------
  // 11.4 INISIALISASI VARIABEL KENDALI
  // -----------------------------------------------------

  // Menentukan kondisi awal robot adalah bergerak maju.
  State state = ST_FORWARD;

  // Menentukan arah belok awal ke kiri.
  Dir turn_dir = DIR_LEFT;

  // Variabel penghitung waktu dan proses gerakan.
  int timer = 0;
  int turn_steps = 0;
  int clear_count = 0;
  int tick = 0;

  // Menyimpan pembacaan sensor terakhir yang valid.
  double prev_raw[8] = {0};


  // -----------------------------------------------------
  // 11.5 LOOP UTAMA SIMULASI
  // -----------------------------------------------------

  // Perulangan berlangsung selama simulasi Webots aktif.
  while (wb_robot_step(TIME_STEP) != -1) {

    // Menghitung jumlah langkah simulasi.
    tick++;


    // ===================================================
    // 12. PEMBACAAN DAN VALIDASI DATA SENSOR
    // ===================================================

    // Menyediakan array untuk menyimpan nilai sensor.
    double s[8];

    // Menghitung jumlah sensor yang tidak valid.
    int invalid = 0;

    // Membaca seluruh sensor jarak.
    for (int i = 0; i < 8; i++) {

      // Mengambil nilai pembacaan sensor.
      double raw = wb_distance_sensor_get_value(ps[i]);

      // Jika sensor tidak valid, gunakan nilai terakhir.
      if (!sensor_valid(raw)) {

        raw = prev_raw[i];
        invalid++;

      } else {

        // Menyimpan nilai sensor yang masih valid.
        prev_raw[i] = raw;
      }

      // Mengurangi nilai dasar noise sensor.
      s[i] = raw - BASE_NOISE;

      // Memastikan nilai sensor tidak negatif.
      if (s[i] < 0) s[i] = 0;
    }


    // ---------------------------------------------------
    // 12.1 PENANGANAN SENSOR TIDAK VALID
    // ---------------------------------------------------

    // Jika minimal empat sensor tidak valid,
    // robot dihentikan untuk menjaga keamanan.
    if (invalid >= 4) {

      wb_motor_set_velocity(left_motor, 0.0);
      wb_motor_set_velocity(right_motor, 0.0);

      printf(
        "PERINGATAN: sensor tidak valid (%d), robot berhenti\n",
        invalid
      );

      fflush(stdout);

      continue;
    }


    // ===================================================
    // 13. PENGOLAHAN DATA SENSOR
    // ===================================================

    // Menghitung aktivitas sensor bagian kanan.
    double rightAct =
      1.0 * s[0] +
      0.7 * s[1] +
      0.3 * s[2];

    // Menghitung aktivitas sensor bagian kiri.
    double leftAct =
      1.0 * s[7] +
      0.7 * s[6] +
      0.3 * s[5];

    // Mengambil nilai sensor terbesar pada bagian depan.
    double front =
      max2(
        max2(s[0], s[7]),
        max2(s[1], s[6])
      );

    // Mengambil nilai sensor terbesar pada bagian belakang.
    double rear = max2(s[3], s[4]);

    // Variabel untuk menentukan kecepatan roda kiri dan kanan.
    double l = 0.0;
    double r = 0.0;


    // ===================================================
    // 14. SISTEM KENDALI STATE MACHINE
    // ===================================================

    // Memilih tindakan robot berdasarkan kondisi saat ini.
    switch (state) {


      // -------------------------------------------------
      // 14.1 STATE FORWARD (BERGERAK MAJU)
      // -------------------------------------------------

      case ST_FORWARD:

        // Jika rintangan terlalu dekat, robot berhenti.
        if (front > STOP_TH) {

          state = ST_STOP;
          timer = STOP_STEPS;

          l = 0.0;
          r = 0.0;

        }

        // Jika terdapat rintangan di depan,
        // robot mulai melakukan gerakan berbelok.
        else if (front > TURN_TH) {

          turn_dir =
            choose_dir(leftAct, rightAct, turn_dir);

          state = ST_TURN;

          turn_steps = 0;
          clear_count = 0;

          l = -TURN_SPEED * turn_dir;
          r = TURN_SPEED * turn_dir;

        }

        // Jika jalur masih aman, robot bergerak maju.
        else {

          double fwd = CRUISE;

          // Mengurangi kecepatan ketika mulai mendekati objek.
          if (front > SLOW_TH) {

            double ratio =
              (front - SLOW_TH) / (TURN_TH - SLOW_TH);

            fwd =
              CRUISE -
              (CRUISE - SLOW_SPEED) * ratio;
          }

          // Menghitung koreksi kemudi berdasarkan sensor.
          double steer =
            (rightAct - leftAct) * K_STEER;

          // Mengatur kecepatan roda kiri.
          l = clamp(fwd - steer);

          // Mengatur kecepatan roda kanan.
          r = clamp(fwd + steer);
        }

        break;


      // -------------------------------------------------
      // 14.2 STATE STOP (BERHENTI SEMENTARA)
      // -------------------------------------------------

      case ST_STOP:

        // Menghentikan kedua roda untuk sementara.
        l = 0.0;
        r = 0.0;

        // Mengurangi penghitung waktu berhenti.
        timer--;

        // Jika waktu berhenti selesai.
        if (timer <= 0) {

          // Memilih arah belok berdasarkan kondisi sensor.
          turn_dir =
            choose_dir(leftAct, rightAct, turn_dir);

          // Jika kiri dan kanan sama-sama buntu,
          // robot berpindah ke kondisi mundur.
          if (
            leftAct > BLOCKED_TH &&
            rightAct > BLOCKED_TH &&
            front > STOP_TH
          ) {

            state = ST_REVERSE;
            timer = REVERSE_STEPS;

          }

          // Jika masih ada ruang, robot mulai berbelok.
          else {

            state = ST_TURN;

            turn_steps = 0;
            clear_count = 0;
          }
        }

        break;


      // -------------------------------------------------
      // 14.3 STATE TURN (MENGHINDARI RINTANGAN)
      // -------------------------------------------------

      case ST_TURN:

        // Memutar robot sesuai arah yang telah dipilih.
        l = -TURN_SPEED * turn_dir;
        r = TURN_SPEED * turn_dir;

        // Menghitung jumlah langkah ketika berbelok.
        turn_steps++;

        // Memastikan bagian depan sudah bebas rintangan.
        if (front < SLOW_TH) {

          clear_count++;

        } else {

          clear_count = 0;
        }

        // Jika jalur bebas dan waktu minimal terpenuhi,
        // robot kembali bergerak maju.
        if (
          turn_steps >= MIN_TURN_STEPS &&
          clear_count >= CLEAR_STEPS
        ) {

          state = ST_FORWARD;

        }

        // Jika terlalu lama berputar, robot dianggap terjebak.
        else if (turn_steps > MAX_TURN_STEPS) {

          // Mengubah arah putaran menjadi berlawanan.
          turn_dir =
            (turn_dir == DIR_LEFT) ?
            DIR_RIGHT : DIR_LEFT;

          // Robot mundur untuk mencari ruang.
          state = ST_REVERSE;

          timer = REVERSE_STEPS;
        }

        break;


      // -------------------------------------------------
      // 14.4 STATE REVERSE (BERGERAK MUNDUR)
      // -------------------------------------------------

      case ST_REVERSE:

        // Menggerakkan kedua roda ke arah mundur.
        l = -REVERSE_SPEED;
        r = -REVERSE_SPEED;

        // Mengurangi waktu gerakan mundur.
        timer--;

        // Jika waktu mundur selesai atau belakang terhalang,
        // robot kembali melakukan proses berbelok.
        if (
          timer <= 0 ||
          rear > TURN_TH
        ) {

          state = ST_TURN;

          turn_steps = 0;
          clear_count = 0;
        }

        break;
    }


    // ===================================================
    // 15. PENGIRIMAN PERINTAH KE MOTOR
    // ===================================================

    // Membatasi kecepatan roda kiri.
    wb_motor_set_velocity(left_motor, clamp(l));

    // Membatasi kecepatan roda kanan.
    wb_motor_set_velocity(right_motor, clamp(r));


    // ===================================================
    // 16. MONITORING DAN OUTPUT DATA
    // ===================================================

    // Menampilkan informasi setiap delapan langkah simulasi.
    if (tick % 8 == 0) {

      printf(
        "%-8s front=%.0f L=%.0f R=%.0f | vl=%.2f vr=%.2f\n",
        state_name(state),
        front,
        leftAct,
        rightAct,
        l,
        r
      );

      // Memastikan data langsung ditampilkan di terminal.
      fflush(stdout);
    }

  }


  // =====================================================
  // 17. MENGAKHIRI PROGRAM
  // =====================================================

  // Menutup dan membersihkan sistem robot Webots.
  wb_robot_cleanup();

  // Mengembalikan nilai nol jika program selesai.
  return 0;
}
