
/*
=========================================================
NAMA    : MISKY ANJANA LUBIS
NIM     : 24080960009
PROJECT : 2
JUDUL   : LINE FOLLOWER DASAR (NON-PID)
=========================================================

DESKRIPSI:
Program ini mengendalikan robot E-Puck agar dapat
mengikuti garis hitam di atas permukaan putih.

Robot menggunakan tiga sensor lantai:
- gs0 = sensor kiri
- gs1 = sensor tengah
- gs2 = sensor kanan

Pengendalian dilakukan berdasarkan posisi garis yang
dibaca sensor analog, kemudian digunakan untuk mengatur
kecepatan motor kiri dan kanan.

=========================================================
*/


// =======================================================
// 1. DEKLARASI LIBRARY
// =======================================================

// Memanggil library utama untuk menjalankan robot Webots.
#include <webots/robot.h>

// Memanggil library untuk mengendalikan motor robot.
#include <webots/motor.h>

// Memanggil library untuk membaca sensor lantai.
#include <webots/distance_sensor.h>

// Memanggil library untuk menampilkan data ke terminal.
#include <stdio.h>

// Memanggil library untuk operasi matematika.
#include <math.h>


// =======================================================
// 2. KONFIGURASI DASAR ROBOT
// =======================================================

// Menentukan waktu setiap langkah simulasi sebesar 32 ms.
#define TIME_STEP 32

// Menentukan batas kecepatan maksimum motor robot.
#define MAX_SPEED 6.28


// =======================================================
// 3. KALIBRASI SENSOR LANTAI
// =======================================================

// Menentukan nilai pembacaan sensor ketika berada di garis hitam.
#define BLACK_VAL 300.0

// Menentukan nilai pembacaan sensor ketika berada di lantai putih.
#define WHITE_VAL 765.0

// Menentukan batas nilai untuk menyatakan sensor membaca garis.
#define LINE_THRESHOLD 530.0


// =======================================================
// 4. PENGATURAN PARAMETER GERAK ROBOT
// =======================================================

// Menentukan kecepatan dasar robot ketika bergerak lurus.
#define BASE_SPEED 3.0

// Menentukan kekuatan koreksi arah berdasarkan posisi garis.
#define KP 2.2

// Menentukan tingkat penghalusan perubahan error.
#define SMOOTH 0.5

// Menentukan pengurangan kecepatan saat robot melewati tikungan.
#define SLOW_FACTOR 0.5

// Menentukan batas total pembacaan sensor ketika garis dianggap hilang.
#define LOST_SUM 0.15


// =======================================================
// 5. PENGATURAN PENCARIAN GARIS
// =======================================================

// Menentukan jumlah langkah robot melanjutkan gerakan terakhir.
#define LOST_GRACE_STEPS 8

// Menentukan kecepatan putaran ketika robot mencari garis.
#define SEARCH_SPEED 1.5

// Menentukan batas maksimal langkah pencarian garis.
#define SEARCH_MAX_STEPS 200


// =======================================================
// 6. DEKLARASI ARAH GERAK
// =======================================================

// Membuat tipe data arah untuk menentukan arah pencarian garis.
typedef enum {
  DIR_LEFT = -1,   // Nilai -1 menunjukkan arah kiri.
  DIR_RIGHT = 1    // Nilai 1 menunjukkan arah kanan.
} Dir;


// =======================================================
// 7. FUNGSI PEMBATAS NILAI
// =======================================================

// Membuat fungsi untuk membatasi nilai agar tidak melewati batas.
static double clamp(double x, double lo, double hi) {

  // Memeriksa apakah nilai lebih besar dari batas maksimum.
  if (x > hi) return hi;

  // Memeriksa apakah nilai lebih kecil dari batas minimum.
  if (x < lo) return lo;

  // Mengembalikan nilai jika masih berada dalam batas.
  return x;
}


// =======================================================
// 8. FUNGSI NORMALISASI PEMBACAAN SENSOR
// =======================================================

// Membuat fungsi untuk mengubah nilai sensor menjadi tingkat kegelapan.
static double darkness(double v) {

  // Menghitung tingkat kegelapan berdasarkan kalibrasi sensor.
  return clamp(
    (WHITE_VAL - v) / (WHITE_VAL - BLACK_VAL), // Menghitung nilai kegelapan.
    0.0,                                       // Menentukan batas minimum.
    1.0                                        // Menentukan batas maksimum.
  );

}


// =======================================================
// 9. PROGRAM UTAMA
// =======================================================

// Menjalankan fungsi utama program robot.
int main() {

  // -----------------------------------------------------
  // 9.1 INISIALISASI ROBOT
  // -----------------------------------------------------

  // Mengaktifkan sistem robot pada Webots.
  wb_robot_init();


  // -----------------------------------------------------
  // 9.2 INISIALISASI MOTOR
  // -----------------------------------------------------

  // Menghubungkan perangkat motor roda kiri.
  WbDeviceTag left_motor =
    wb_robot_get_device("left wheel motor");

  // Menghubungkan perangkat motor roda kanan.
  WbDeviceTag right_motor =
    wb_robot_get_device("right wheel motor");

  // Mengatur motor kiri ke mode pengendalian kecepatan.
  wb_motor_set_position(left_motor, INFINITY);

  // Mengatur motor kanan ke mode pengendalian kecepatan.
  wb_motor_set_position(right_motor, INFINITY);

  // Mengatur kecepatan awal motor kiri menjadi nol.
  wb_motor_set_velocity(left_motor, 0.0);

  // Mengatur kecepatan awal motor kanan menjadi nol.
  wb_motor_set_velocity(right_motor, 0.0);


  // -----------------------------------------------------
  // 9.3 INISIALISASI TIGA SENSOR LANTAI
  // -----------------------------------------------------

  // Membuat array untuk menyimpan tiga perangkat sensor.
  WbDeviceTag gs[3];

  // Membuat variabel untuk menyimpan nama sensor.
  char name[4];

  // Melakukan perulangan untuk menghubungkan ketiga sensor.
  for (int i = 0; i < 3; i++) {

    // Membentuk nama sensor berdasarkan nomor indeks.
    sprintf(name, "gs%d", i);

    // Menghubungkan sensor dengan perangkat Webots.
    gs[i] = wb_robot_get_device(name);

    // Mengaktifkan pembacaan sensor sesuai waktu simulasi.
    wb_distance_sensor_enable(gs[i], TIME_STEP);

  }


  // -----------------------------------------------------
  // 9.4 INISIALISASI VARIABEL KENDALI
  // -----------------------------------------------------

  // Menyimpan nilai kesalahan posisi garis.
  double err = 0.0;

  // Menentukan arah terakhir garis terdeteksi.
  Dir last_dir = DIR_LEFT;

  // Menyimpan kecepatan terakhir motor kiri.
  double last_l = BASE_SPEED;

  // Menyimpan kecepatan terakhir motor kanan.
  double last_r = BASE_SPEED;

  // Menghitung jumlah langkah ketika garis hilang.
  int search_steps = 0;

  // Menghitung jumlah langkah simulasi yang telah berjalan.
  int tick = 0;


  // =====================================================
  // 10. MENAMPILKAN HEADER DATA SENSOR
  // =====================================================

  // Menampilkan nama kolom data dalam format CSV.
  printf("tick,gs0,gs1,gs2,L,C,R,kondisi,err,vl,vr\n");


  // =====================================================
  // 11. LOOP UTAMA SIMULASI
  // =====================================================

  // Menjalankan perulangan selama simulasi Webots masih aktif.
  while (wb_robot_step(TIME_STEP) != -1) {

    // Menambah penghitung setiap kali simulasi melangkah.
    tick++;


    // ---------------------------------------------------
    // 11.1 PEMBACAAN SENSOR LANTAI
    // ---------------------------------------------------

    // Membuat array untuk menyimpan nilai analog sensor.
    double v[3];

    // Membuat array untuk menyimpan nilai kegelapan sensor.
    double d[3];

    // Melakukan pembacaan terhadap ketiga sensor lantai.
    for (int i = 0; i < 3; i++) {

      // Mengambil nilai pembacaan sensor dari Webots.
      v[i] = wb_distance_sensor_get_value(gs[i]);

      // Mengubah nilai sensor menjadi tingkat kegelapan.
      d[i] = darkness(v[i]);

    }


    // ---------------------------------------------------
    // 11.2 IDENTIFIKASI POSISI GARIS
    // ---------------------------------------------------

    // Memeriksa apakah sensor kiri mendeteksi garis hitam.
    int L = v[0] < LINE_THRESHOLD;

    // Memeriksa apakah sensor tengah mendeteksi garis hitam.
    int C = v[1] < LINE_THRESHOLD;

    // Memeriksa apakah sensor kanan mendeteksi garis hitam.
    int R = v[2] < LINE_THRESHOLD;

    // Menjumlahkan tingkat kegelapan dari ketiga sensor.
    double sum = d[0] + d[1] + d[2];


    // ---------------------------------------------------
    // 11.3 INISIALISASI KECEPATAN DAN KONDISI
    // ---------------------------------------------------

    // Menyiapkan variabel kecepatan motor kiri.
    double l;

    // Menyiapkan variabel kecepatan motor kanan.
    double r;

    // Menyiapkan variabel untuk menyimpan kondisi robot.
    const char *kondisi;


    // ===================================================
    // 12. PENGENDALIAN KETIKA GARIS TERDETEKSI
    // ===================================================

    // Memeriksa apakah total tingkat kegelapan masih di atas batas.
    if (sum > LOST_SUM) {


      // -------------------------------------------------
      // 12.1 MENGHITUNG POSISI GARIS
      // -------------------------------------------------

      // Menghitung posisi garis berdasarkan perbedaan sensor kanan dan kiri.
      // Nilai positif menunjukkan garis cenderung berada di sebelah kanan.
      double raw_err = (d[2] - d[0]) / sum;


      // -------------------------------------------------
      // 12.2 MENGHALUSKAN NILAI ERROR
      // -------------------------------------------------

      // Menggabungkan error sebelumnya dengan error terbaru.
      // Tujuannya agar perubahan gerakan robot lebih halus.
      err = SMOOTH * err + (1.0 - SMOOTH) * raw_err;


      // -------------------------------------------------
      // 12.3 MENYIMPAN ARAH GARIS TERAKHIR
      // -------------------------------------------------

      // Memeriksa apakah error cukup besar untuk menentukan arah.
      if (fabs(err) > 0.2) {

        // Menentukan arah berdasarkan tanda nilai error.
        last_dir = (err > 0) ? DIR_RIGHT : DIR_LEFT;

      }

      // Mengatur ulang penghitung ketika garis kembali terdeteksi.
      search_steps = 0;


      // -------------------------------------------------
      // 12.4 MENGATUR KECEPATAN ROBOT
      // -------------------------------------------------

      // Mengurangi kecepatan berdasarkan besar kesalahan posisi garis.
      // Semakin besar error, semakin rendah kecepatan robot.
      double speed =
        BASE_SPEED * (1.0 - SLOW_FACTOR * fabs(err));


      // -------------------------------------------------
      // 12.5 MENGHITUNG KOREKSI ARAH
      // -------------------------------------------------

      // Menghitung koreksi kemudi menggunakan nilai KP dan error.
      double steer = KP * err;


      // -------------------------------------------------
      // 12.6 MENENTUKAN KECEPATAN MOTOR
      // -------------------------------------------------

      // Menghitung kecepatan roda kiri dengan menambahkan koreksi.
      // Nilai kecepatan dibatasi agar tidak melebihi MAX_SPEED.
      l = clamp(
        speed + steer,
        -MAX_SPEED,
        MAX_SPEED
      );

      // Menghitung kecepatan roda kanan dengan mengurangi koreksi.
      // Nilai kecepatan dibatasi agar tidak melebihi MAX_SPEED.
      r = clamp(
        speed - steer,
        -MAX_SPEED,
        MAX_SPEED
      );


      // -------------------------------------------------
      // 12.7 MENYIMPAN KECEPATAN TERAKHIR
      // -------------------------------------------------

      // Menyimpan kecepatan roda kiri untuk kondisi garis hilang.
      last_l = l;

      // Menyimpan kecepatan roda kanan untuk kondisi garis hilang.
      last_r = r;


      // =================================================
      // 13. IDENTIFIKASI KONDISI GERAKAN ROBOT
      // =================================================

      // Memeriksa apakah hanya sensor tengah yang mendeteksi garis.
      if (C && !L && !R) {

        // Menetapkan kondisi robot bergerak lurus.
        kondisi = "LURUS";

      }

      // Memeriksa apakah sensor kiri dan tengah mendeteksi garis.
      else if (L && C && !R) {

        // Menetapkan kondisi robot melakukan belokan kiri.
        kondisi = "BELOK_KIRI";

      }

      // Memeriksa apakah sensor kanan dan tengah mendeteksi garis.
      else if (R && C && !L) {

        // Menetapkan kondisi robot melakukan belokan kanan.
        kondisi = "BELOK_KANAN";

      }

      // Memeriksa apakah hanya sensor kiri mendeteksi garis.
      else if (L && !C && !R) {

        // Menetapkan kondisi robot melakukan koreksi kiri.
        kondisi = "KOREKSI_KIRI";

      }

      // Memeriksa apakah hanya sensor kanan mendeteksi garis.
      else if (R && !C && !L) {

        // Menetapkan kondisi robot melakukan koreksi kanan.
        kondisi = "KOREKSI_KANAN";

      }

      // Menetapkan kondisi jika kombinasi sensor lainnya terdeteksi.
      else {

        // Menganggap kondisi sebagai garis lebar atau kombinasi sensor.
        kondisi = "LURUS_LEBAR";

      }

    }


    // ===================================================
    // 14. PENGENDALIAN KETIKA GARIS HILANG
    // ===================================================

    else {

      // Menambah penghitung setiap kali garis tidak terdeteksi.
      search_steps++;


      // -------------------------------------------------
      // 14.1 MENUNGGU GARIS MUNCUL KEMBALI
      // -------------------------------------------------

      // Memeriksa apakah jumlah langkah masih dalam waktu toleransi.
      if (search_steps <= LOST_GRACE_STEPS) {

        // Memberikan label bahwa robot sedang menunggu garis.
        kondisi = "TUNGGU";

        // Mempertahankan kecepatan motor kiri sebelumnya.
        l = last_l;

        // Mempertahankan kecepatan motor kanan sebelumnya.
        r = last_r;

      }


      // -------------------------------------------------
      // 14.2 MELAKUKAN PENCARIAN GARIS
      // -------------------------------------------------

      // Memeriksa apakah jumlah langkah belum melewati batas pencarian.
      else if (search_steps <= SEARCH_MAX_STEPS) {

        // Memberikan label bahwa robot sedang mencari garis.
        kondisi = "CARI_GARIS";

        // Mengatur roda kiri untuk berputar mencari garis.
        l = SEARCH_SPEED * last_dir;

        // Mengatur roda kanan berlawanan arah dengan roda kiri.
        r = -SEARCH_SPEED * last_dir;

      }


      // -------------------------------------------------
      // 14.3 MENGHENTIKAN ROBOT SECARA AMAN
      // -------------------------------------------------

      // Jika batas pencarian terlampaui, robot dihentikan.
      else {

        // Memberikan label kondisi berhenti aman.
        kondisi = "BERHENTI_AMAN";

        // Menghentikan roda kiri.
        l = 0.0;

        // Menghentikan roda kanan.
        r = 0.0;

      }

    }


    // ===================================================
    // 15. PENGIRIMAN PERINTAH KE MOTOR
    // ===================================================

    // Mengirim nilai kecepatan ke motor roda kiri.
    wb_motor_set_velocity(left_motor, l);

    // Mengirim nilai kecepatan ke motor roda kanan.
    wb_motor_set_velocity(right_motor, r);


    // ===================================================
    // 16. MONITORING DAN OUTPUT DATA SENSOR
    // ===================================================

    // Memeriksa apakah jumlah langkah merupakan kelipatan empat.
    if (tick % 4 == 0) {

      // Menampilkan nomor langkah simulasi.
      // Menampilkan nilai sensor kiri, tengah, dan kanan.
      // Menampilkan status pembacaan masing-masing sensor.
      // Menampilkan kondisi robot, error, dan kecepatan motor.
      printf(
        "%d,%.0f,%.0f,%.0f,%d,%d,%d,%s,%.2f,%.2f,%.2f\n",
        tick,
        v[0],
        v[1],
        v[2],
        L,
        C,
        R,
        kondisi,
        err,
        l,
        r
      );

      // Memastikan data langsung ditampilkan pada terminal.
      fflush(stdout);

    }

  }


  // =====================================================
  // 17. MENGAKHIRI PROGRAM
  // =====================================================

  // Membersihkan seluruh perangkat dan sistem robot Webots.
  wb_robot_cleanup();

  // Mengembalikan nilai nol sebagai tanda program selesai.
  return 0;

}
