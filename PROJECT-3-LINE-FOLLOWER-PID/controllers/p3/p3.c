// NAMA: MISKY ANJANA LUBIS
// NIM: 24080960009
// PROJECT 3

//=========INCLUDE KONFIG===================
#include <stdio.h> // Library untuk fungsi printf() dan sprintf().
#include <math.h> // Library matematika dan konstanta INFINITY.
#include <webots/robot.h> // Library utama Webots.
#include <webots/motor.h> // Library untuk mengendalikan motor.
#include <webots/distance_sensor.h> // Library untuk membaca sensor.

// =====================================================
// 1. KONFIGURASI DAN PARAMETER PROGRAM
// =====================================================

#define TIME_STEP 32 // Interval waktu simulasi sebesar 32 ms.
#define SENSOR_COUNT 5 // Jumlah sensor garis yang digunakan.
#define MAX_SPEED 6.28 // Kecepatan maksimum motor.
#define BASE_SPEED 2.0 // Kecepatan dasar robot.
#define THRESHOLD 500 // Batas pembacaan sensor hitam dan putih.
#define KP 1.0 // Konstanta proportional pada PID.
#define KI 0.0 // Konstanta integral pada PID.
#define KD 0.12 // Konstanta derivative pada PID.
#define MAX_CORRECTION 2.4 // Batas maksimal koreksi PID.
#define LOST_LIMIT 10 // Batas pembacaan ketika garis dianggap berakhir.
#define TURN_SPEED 1.5 // Kecepatan motor saat robot berputar.
#define TURN_MIN_STEPS 55 // Langkah minimum sebelum pengecekan garis.
#define TURN_MAX_STEPS 150 // Batas maksimum langkah putaran.
#define LINE_CONFIRM 3 // Jumlah konfirmasi garis ditemukan.

// =====================================================
// 2. DEKLARASI VARIABEL DAN PERANGKAT ROBOT
// =====================================================

WbDeviceTag sensors[SENSOR_COUNT]; // Array untuk menyimpan lima sensor.
WbDeviceTag left_motor; // Perangkat motor roda kiri.
WbDeviceTag right_motor; // Perangkat motor roda kanan.

const double weights[5] = {-2, -1, 0, 1, 2}; // Bobot posisi sensor dari kiri ke kanan.

double previous_error = 0.0; // Menyimpan error sebelumnya.
double integral = 0.0; // Menyimpan akumulasi error integral.
double last_error = 0.0; // Menyimpan posisi garis terakhir.
double filtered_error = 0.0; // Menyimpan error yang sudah difilter.

int lost_count = 0; // Menghitung jumlah pembacaan ketika garis hilang.
int returning = 0; // Status robot ketika melakukan putar balik.

// =====================================================
// 3. FUNGSI PEMBATAS NILAI (CLAMP)
// =====================================================

double clamp(double value, double minimum, double maximum) {
  if (value > maximum) return maximum; // Membatasi nilai jika melebihi maksimum.
  if (value < minimum) return minimum; // Membatasi nilai jika kurang dari minimum.
  return value; // Mengembalikan nilai jika masih dalam batas.
}

// =====================================================
// 4. FUNGSI PENGATURAN KECEPATAN MOTOR
// =====================================================

void set_motor(double left, double right) {
  left = clamp(left, -MAX_SPEED, MAX_SPEED); // Membatasi kecepatan motor kiri.
  right = clamp(right, -MAX_SPEED, MAX_SPEED); // Membatasi kecepatan motor kanan.
  wb_motor_set_velocity(left_motor, left); // Mengatur kecepatan motor kiri.
  wb_motor_set_velocity(right_motor, right); // Mengatur kecepatan motor kanan.
}

// =====================================================
// 5. FUNGSI PEMBACAAN SENSOR GARIS
// =====================================================

void read_sensors(double value[]) {
  for (int i = 0; i < SENSOR_COUNT; i++) { // Mengulangi pembacaan lima sensor.
    value[i] = wb_distance_sensor_get_value(sensors[i]); // Mengambil nilai sensor.
  }
}

// =====================================================
// 6. FUNGSI MENGHITUNG JUMLAH SENSOR HITAM
// =====================================================

int count_black(double value[]) {
  int count = 0; // Menginisialisasi jumlah sensor hitam.
  for (int i = 0; i < SENSOR_COUNT; i++) { // Memeriksa seluruh sensor.
    if (value[i] < THRESHOLD) count++; // Menghitung sensor yang membaca hitam.
  }
  return count; // Mengembalikan jumlah sensor hitam.
}

// =====================================================
// 7. FUNGSI MENGHITUNG POSISI GARIS (ERROR)
// =====================================================

double calculate_error(double value[]) {
  double total = 0.0; // Menyimpan jumlah sensor yang aktif.
  double weighted = 0.0; // Menyimpan total posisi sensor berbobot.

  for (int i = 0; i < SENSOR_COUNT; i++) { // Memeriksa seluruh sensor.
    if (value[i] < THRESHOLD) { // Memeriksa apakah sensor mendeteksi hitam.
      total += 1.0; // Menambahkan jumlah sensor aktif.
      weighted += weights[i]; // Menambahkan bobot posisi sensor.
    }
  }

  if (total == 0.0) return 999.0; // Menandai jika garis tidak ditemukan.
  return weighted / total; // Menghitung rata-rata posisi garis.
}

// =====================================================
// 8. FUNGSI MENGATUR ULANG PID
// =====================================================

void reset_pid(void) {
  previous_error = 0.0; // Mengatur ulang error sebelumnya.
  integral = 0.0; // Menghapus akumulasi integral.
  last_error = 0.0; // Mengatur ulang posisi garis terakhir.
  filtered_error = 0.0; // Mengatur ulang error hasil filter.
}

// =====================================================
// 9. FUNGSI PUTAR BALIK ROBOT 180 DERAJAT
// =====================================================

void turn_around(void) {
  double value[SENSOR_COUNT]; // Array untuk menyimpan pembacaan sensor.
  int steps = 0; // Menghitung langkah putaran robot.
  int confirm = 0; // Menghitung konfirmasi garis ditemukan.
  int found = 0; // Menandai keberhasilan menemukan garis.

  returning = 1; // Mengaktifkan status putar balik.

  printf("\n====================================\n"); // Menampilkan pembatas.
  printf("GARIS BERAKHIR - ROBOT PUTAR BALIK\n"); // Menampilkan informasi.
  printf("MEMULAI PUTARAN 180 DERAJAT\n"); // Menampilkan proses putaran.
  printf("====================================\n"); // Menampilkan pembatas.
  fflush(stdout); // Memastikan informasi langsung ditampilkan.

  set_motor(0.0, 0.0); // Menghentikan motor sebelum berputar.

  for (int i = 0; i < 5; i++) { // Memberikan jeda selama lima langkah.
    if (wb_robot_step(TIME_STEP) == -1) return; // Menghentikan fungsi jika simulasi selesai.
  }

  while (steps < TURN_MAX_STEPS) { // Mengulang proses putaran sampai batas maksimum.
    set_motor(TURN_SPEED, -TURN_SPEED); // Memutar robot ke kanan.
    if (wb_robot_step(TIME_STEP) == -1) return; // Memeriksa kondisi simulasi.
    steps++; // Menambah jumlah langkah putaran.

    read_sensors(value); // Membaca kembali seluruh sensor.

    if (steps >= TURN_MIN_STEPS && value[2] < THRESHOLD) { // Memeriksa sensor tengah setelah putaran minimum.
      confirm++; // Menambah jumlah konfirmasi garis.
    } else {
      confirm = 0; // Mengatur ulang konfirmasi jika garis tidak terdeteksi.
    }

    if (confirm >= LINE_CONFIRM) { // Memeriksa apakah garis terdeteksi tiga kali berturut-turut.
      found = 1; // Menandai garis berhasil ditemukan.
      break; // Menghentikan proses putaran.
    }
  }

  set_motor(0.0, 0.0); // Menghentikan motor setelah putaran.
  reset_pid(); // Mengatur ulang parameter PID.
  lost_count = 0; // Mengatur ulang hitungan garis hilang.
  returning = 0; // Menonaktifkan status putar balik.

  if (found) { // Memeriksa keberhasilan menemukan garis.
    printf("GARIS DITEMUKAN - KEMBALI MENGIKUTI GARIS\n"); // Menampilkan status berhasil.
  } else {
    printf("PERINGATAN: GARIS BELUM DITEMUKAN!\n"); // Menampilkan peringatan.
  }

  fflush(stdout); // Memastikan hasil proses ditampilkan.
}

// =====================================================
// 10. FUNGSI PID UNTUK MENGIKUTI GARIS
// =====================================================

void follow_line(double value[]) {
  double error = calculate_error(value); // Menghitung posisi garis berdasarkan sensor.

  if (error == 999.0) { // Memeriksa apakah seluruh sensor kehilangan garis.
    if (last_error >= 0.0) { // Memeriksa posisi garis terakhir di sebelah kanan.
      set_motor(1.5, 0.7); // Mengarahkan robot untuk mencari garis ke kanan.
    } else {
      set_motor(0.7, 1.5); // Mengarahkan robot untuk mencari garis ke kiri.
    }
    return; // Mengakhiri fungsi sementara.
  }

  last_error = error; // Menyimpan posisi garis terakhir.

  filtered_error = 0.55 * filtered_error + 0.45 * error; // Memperhalus perubahan error.
  integral += filtered_error; // Mengakumulasi nilai error.
  integral = clamp(integral, -10.0, 10.0); // Membatasi nilai integral.

  double derivative = filtered_error - previous_error; // Menghitung perubahan error.

  double correction = KP * filtered_error + KI * integral + KD * derivative; // Menghitung koreksi PID.
  correction = clamp(correction, -MAX_CORRECTION, MAX_CORRECTION); // Membatasi koreksi PID.

  previous_error = filtered_error; // Menyimpan error untuk perhitungan selanjutnya.

  set_motor(BASE_SPEED + correction, BASE_SPEED - correction); // Mengatur motor berdasarkan hasil PID.
}

// =====================================================
// 11. PROGRAM UTAMA (MAIN PROGRAM)
// =====================================================

int main(void) {
  wb_robot_init(); // Menginisialisasi perangkat robot Webots.

  // ---------------------------------------------------
  // 11.1 Menghubungkan perangkat motor
  // ---------------------------------------------------

  left_motor = wb_robot_get_device("left wheel motor"); // Menghubungkan motor kiri.
  right_motor = wb_robot_get_device("right wheel motor"); // Menghubungkan motor kanan.

  wb_motor_set_position(left_motor, INFINITY); // Mengatur motor kiri agar berputar bebas.
  wb_motor_set_position(right_motor, INFINITY); // Mengatur motor kanan agar berputar bebas.
  set_motor(0.0, 0.0); // Menghentikan motor pada awal program.

  // ---------------------------------------------------
  // 11.2 Menghubungkan dan mengaktifkan sensor
  // ---------------------------------------------------

  char name[10]; // Menyiapkan variabel nama sensor.

  for (int i = 0; i < SENSOR_COUNT; i++) { // Mengulangi proses untuk lima sensor.
    sprintf(name, "gs%d", i); // Membentuk nama sensor gs0 sampai gs4.
    sensors[i] = wb_robot_get_device(name); // Menghubungkan sensor ke robot.
    wb_distance_sensor_enable(sensors[i], TIME_STEP); // Mengaktifkan sensor.
  }

  // ---------------------------------------------------
  // 11.3 Menampilkan informasi awal program
  // ---------------------------------------------------

  printf("\n====================================\n"); // Menampilkan pembatas.
  printf("PID LINE FOLLOWER AKTIF\n"); // Menampilkan status program.
  printf("MODE: PUTAR BALIK SAAT GARIS BERAKHIR\n"); // Menampilkan mode navigasi.
  printf("====================================\n"); // Menampilkan pembatas.
  fflush(stdout); // Memastikan informasi ditampilkan.

  // ---------------------------------------------------
  // 11.4 Perulangan utama pembacaan sensor dan navigasi
  // ---------------------------------------------------

  while (wb_robot_step(TIME_STEP) != -1) { // Menjalankan program selama simulasi aktif.

    double value[SENSOR_COUNT]; // Menyiapkan array pembacaan sensor.
    read_sensors(value); // Membaca seluruh sensor.

    int black_count = count_black(value); // Menghitung sensor yang mendeteksi garis hitam.
    double error = calculate_error(value); // Menghitung posisi garis.

    // -------------------------------------------------
    // 11.5 Menampilkan data pembacaan sensor
    // -------------------------------------------------

    printf("GS0: %.0f | GS1: %.0f | GS2: %.0f | GS3: %.0f | GS4: %.0f | HITAM: %d | ",
      value[0], value[1], value[2], value[3], value[4], black_count); // Menampilkan nilai lima sensor dan jumlah sensor hitam.

    // -------------------------------------------------
    // 11.6 Memeriksa kondisi garis
    // -------------------------------------------------

    if (black_count == 0) { // Memeriksa apakah semua sensor membaca putih.
      lost_count++; // Menambah jumlah pembacaan ketika garis hilang.
      printf("ERROR: GARIS TIDAK TERDETEKSI | HITUNG: %d\n", lost_count); // Menampilkan status garis hilang.
    } else {
      lost_count = 0; // Mengatur ulang hitungan garis hilang.
      printf("ERROR PID: %.2f | STATUS: MENGIKUTI GARIS\n", error); // Menampilkan error dan status robot.
    }

    fflush(stdout); // Memastikan data ditampilkan secara langsung.

    // -------------------------------------------------
    // 11.7 Menjalankan proses putar balik
    // -------------------------------------------------

    if (lost_count >= LOST_LIMIT && !returning) { // Memeriksa apakah garis hilang selama batas pembacaan.
      turn_around(); // Memanggil fungsi putar balik 180 derajat.
      continue; // Melanjutkan perulangan setelah proses putar balik.
    }

    // -------------------------------------------------
    // 11.8 Menjalankan PID line follower
    // -------------------------------------------------

    follow_line(value); // Mengatur gerakan robot agar mengikuti garis.
  }

  // ---------------------------------------------------
  // 11.9 Mengakhiri program
  // ---------------------------------------------------

  wb_robot_cleanup(); // Membersihkan perangkat setelah simulasi selesai.
  return 0; // Mengakhiri program dengan status normal.
}