  #include <OneWire.h>
  #include <DallasTemperature.h>
  DeviceAddress alamatSensorSuhu;
  #include <virtuabotixRTC.h>
  #include <SD.h>
  #include <SPI.h>

  // ===================== PIN DEFINITIONS =====================
  #define ONE_WIRE_BUS   22
  #define PIN_KELEMBAPAN A3
  #define PIN_PH         A2
  #define DMS_PIN        9
  #define RELAY_POMPA    26
  #define RELAY_BUZZER   27
  #define PILOT_KUNING   25
  #define PILOT_HIJAU    23
  #define TCS_S0   45
  #define TCS_S1   46
  #define TCS_S2   47
  #define TCS_S3   48
  #define TCS_OUT  49
  #define RTC_CLK  19
  #define RTC_DAT  17
  #define RTC_RST  18
  #define SD_CS_PIN 53
  #define MOTOR_RPWM 12
  #define MOTOR_LPWM 13
  #define MOTOR_R_EN  7
  #define MOTOR_L_EN  8
  #define BTN_START  3
  #define BTN_RESET  11
  #define NEXTION_SERIAL Serial3
  #define NEXTION_BAUD   115200

  // ===================== PARAMETER PROSES (sesuai diagram) =====================
  #define INTERVAL_SENSOR_DETIK    2
  #define INTERVAL_LOG_DETIK       15

  #define DURASI_ADUK_AWAL_MENIT           1   // MOTOR PENGADUK 1 MENIT (awal)
  #define DURASI_ADUK_SETELAH_SIRAM_MENIT  1   // MOTOR AKTIF 1 MENIT (setelah pompa)
  #define DURASI_ADUK_TERJADWAL_MENIT      1   // MOTOR 1 MENIT (RTC)

  #define RH_MIN_MATANG      40.0   // batas keputusan "RH < 40% ?"
  #define DURASI_POMPA_DETIK    26 // POMPA AKTIF 15 DETIK
  #define DURASI_BUZZER_DETIK   10  // AKTIFKAN BUZZER 10 DETIK (saat matang)

  // ============================================================
  // KALIBRASI pH DMS
  // ============================================================
  #define PH_MIN_MATANG      6.8    // syarat B: pH 6.8 - 8.0
  #define PH_MAX_MATANG      8.0
  #define PH_SLOPE           -0.00702
  #define PH_INTERCEPT       7.965
  #define PH_TUNGGU_STABIL_MS 5000UL
  #define PH_JUMLAH_SAMPEL   10
  #define PH_SAMPLE_DELAY_MS 20

  // ============================================================
  // KALIBRASI MOISTURE
  // ============================================================
  #define ADC_KERING 515
  #define ADC_BASAH  300
  #define MOISTURE_JUMLAH_SAMPEL  10
  #define MOISTURE_SAMPLE_DELAY_MS 10

  #define MOTOR_PWM        255
  #define DEBOUNCE_MS      50UL

  // ============================================================
  // KALIBRASI SENSOR WARNA TCS3200
  // ============================================================
  #define TCS_SAMPLE_COUNT     10
  #define TCS_SAMPLE_DELAY_MS   5
  #define TCS_PULSE_TIMEOUT_US  100000UL

  #define PULSE_PUTIH_R  38UL
  #define PULSE_PUTIH_G  36UL
  #define PULSE_PUTIH_B  33UL
  #define PULSE_HITAM_R  115UL
  #define PULSE_HITAM_G  116UL
  #define PULSE_HITAM_B  102UL

  // [BARU] Parameter retry & health-check SD card
  #define SD_INIT_MAX_RETRY        5
  #define SD_INIT_RETRY_DELAY_MS   500UL
  #define SD_HEALTHCHECK_MS        10000UL
  #define SD_WRITE_MAX_RETRY       3

  // Jadwal pengadukan harian sesuai diagram: 00.00, 04.00, 08.00, 12.00, 16.00, 20.00
  const int JADWAL_ADUK_JAM[] = {0, 4, 8, 12, 16, 20};
  const int JUMLAH_JADWAL_ADUK = sizeof(JADWAL_ADUK_JAM) / sizeof(int);

  // ===================== OBJEK LIBRARY =====================
  OneWire oneWire(ONE_WIRE_BUS);
  DallasTemperature sensorSuhu(&oneWire);
  virtuabotixRTC myrtc(RTC_CLK, RTC_DAT, RTC_RST);

  // ===================== ENUM =====================
  enum SystemStatus  { STANDBY, RUNNING, FINISHED };
  enum WarnaKompos   { WARNA_HIJAU, WARNA_HIJAU_KEKUNINGAN, WARNA_KUNING,
                      WARNA_PUTIH,
                      WARNA_COKLAT_MUDA, WARNA_COKLAT, WARNA_COKLAT_GELAP };
  enum MotorPurpose  { MOTOR_NONE, MOTOR_STIR_AWAL, MOTOR_JADWAL, MOTOR_SETELAH_SIRAM };

  // Tahap "Proses Awal" sesuai diagram (sebelum masuk label A)
  enum TahapAwal {
    TAHAP_STIR_AWAL,             // MOTOR PENGADUK 1 MENIT
    TAHAP_BACA_SENSOR_AWAL,      // BACA SENSOR DS18B20/MOISTURE/PH/TCS3200
    TAHAP_CEK_KELEMBAPAN,        // CEK KELEMBAPAN -> RH<40%?
    TAHAP_POMPA_AKTIF,           // POMPA AKTIF 15 DETIK
    TAHAP_STIR_SETELAH_SIRAM,    // MOTOR AKTIF 1 MENIT
    TAHAP_SELESAI_AWAL           // -> lanjut ke label A
  };

  // ===================== VARIABEL GLOBAL =====================
  SystemStatus statusSistem = STANDBY;
  WarnaKompos  warnaKompos  = WARNA_COKLAT_MUDA;
  MotorPurpose motorPurpose = MOTOR_NONE;

  bool prosesAktif      = false;
  bool komposMatang     = false;
  bool prosesAwalSelesai = false;   // sudah sampai label A?

  TahapAwal tahapAwal = TAHAP_STIR_AWAL;
  bool aksiTahapDimulai = false;

  int tahunMulai = 0, bulanMulai = 0, tanggalMulai = 0;
  int jamMulai   = 0, menitMulai = 0, detikMulai   = 0;

  int hariPengomposan = 0, jamSisaDurasi = 0, menitSisaDurasi = 0;

  float suhu        = -127.0;
  float kelembapan  = 0.0;
  int   adcKelembapanTerakhir = 0;
  float pH          = 0.0;
  int   adcPhTerakhir = 0;
  bool  suhuSensorError      = false;  
  bool  suhuSensorTerdeteksi = false;

  unsigned long pulseR = 0, pulseG = 0, pulseB = 0;
  int nilaiR = 0, nilaiG = 0, nilaiB = 0;
  bool sensorWarnaError = false;

  int hariIni = 0, bulanIni = 0, tahunIni = 0;
  int jamIni  = 0, menitIni = 0, detikIni = 0, hariMinggu = 0;

  bool sdTersedia  = false;
  bool motorAktif  = false;
  bool pompaAktif  = false;
  bool buzzerAktif = false;

  bool buzzerMatangSudahBunyi = false;
  bool buzzerErrorSensorWarnaSudahBunyi = false;

  unsigned long prevRtcMillis    = 0;
  unsigned long prevSensorMillis = 0;
  unsigned long prevLogMillis    = 0;
  unsigned long motorStartMillis = 0, motorDurationMs = 0;
  unsigned long pompaStartMillis = 0, pompaDurationMs = 0;
  unsigned long buzzerStartMillis= 0, buzzerDurationMs= 0;

  unsigned long motorStopMillis = 0;   // untuk cooldown noise motor

  long tanggalAdukTerakhir = -1;
  int jamAdukTerakhir = -1;

  char namaFileLogAktif[20] = "";
  bool fileLogSiap = false;

  // [BARU] status & statistik SD card untuk diagnosa
  unsigned long prevSdHealthCheckMillis = 0;
  unsigned long jumlahGagalTulisSD      = 0;
  unsigned long jumlahSukesTulisSD      = 0;
  bool sdErrorSudahDilaporkan           = false;

  double akumSuhu = 0.0, akumKelembapan = 0.0, akumPh = 0.0;
  unsigned long jumlahSampelAkumulasi = 0;

  bool startStable = false, resetStable = false;
  bool startLastRaw= false, resetLastRaw= false;
  unsigned long startDebounceMillis = 0, resetDebounceMillis = 0;

  // ===================== BUFFER RAM PAGE LOGDATA (7 baris) =====================
  #define LOG_BUFFER_SIZE 7
  struct LogEntry {
    char tanggal[9];
    char jam[6];
    float suhu;
    float kelembapan;
    float ph;
    char warna[20];
  };
  LogEntry logBuffer[LOG_BUFFER_SIZE];
  int logBufferCount = 0;

  // ===================== WAVEFORM BUFFER =====================
  #define WAVEFORM_SUHU_ID        1
  #define WAVEFORM_KELEMBAPAN_ID  12
  #define WAVEFORM_PH_ID          13

  // ============================================================
  // MEDIAN FILTER untuk sensor analog (meredam noise motor BTS7960)
  // ============================================================
  #define FILTER_SIZE 5

  float bufferSuhu[FILTER_SIZE]       = {25, 25, 25, 25, 25};
  float bufferKelembapan[FILTER_SIZE] = {50, 50, 50, 50, 50};
  float bufferPH[FILTER_SIZE]         = {7,  7,  7,  7,  7 };
  int   filterIdx = 0;

  float medianFilter(float arr[], int size) {
    float temp[FILTER_SIZE];
    memcpy(temp, arr, size * sizeof(float));
    for (int i = 0; i < size - 1; i++) {
      for (int j = 0; j < size - i - 1; j++) {
        if (temp[j] > temp[j + 1]) {
          float swap  = temp[j];
          temp[j]     = temp[j + 1];
          temp[j + 1] = swap;
        }
      }
    }
    return temp[size / 2];
  }

  // ===================== PROTOTYPE =====================
  void initPins();
  void initMotorPWM();
  void initSensors();
  void initSDCard();
  bool cekKesehatanSD();
  bool buatFileLogBaru();
  void tulisHeaderCSV();
  void bacaRTC();
  void updateRTC();
  void hitungDurasiPengomposan();
  void bacaSensor();
  float bacaKelembapanPersen();
  float hitungPH();
  int bacaAnalogRata(byte pin, byte jumlahSampel, unsigned int jedaMs);
  void bacaWarna();
  unsigned long bacaPulseWarna(byte s2State, byte s3State);
  int normalisasiPulse(unsigned long pulse, unsigned long pulseMin, unsigned long pulseMax);
  void klasifikasiWarna();
  bool simpanDataSD();
  void aktifkanPompa();
  void pompaOFF();
  void aktifkanMotor(unsigned long durasiMs, MotorPurpose purpose);
  void motorOFF();
  bool cekWaktuJadwalAduk();
  bool belumDiadukJamIni();
  void catatWaktuAdukTerakhir();
  void cekKematanganKompos();
  void masukFinished();
  void aktifkanBuzzer(unsigned long durasiMs);
  void bunyikanBuzzerMatang();
  void bunyikanBuzzerErrorSensorWarna();
  void buzzerOFF();
  void updateAktuator();
  void updateBuzzer();
  void updatePilotLamp();
  void handleTombol();
  bool tombolPressed(byte pin, bool aktifHigh, bool &stableState, bool &lastRawState, unsigned long &lastDebounceMillis);
  void tundaResponsif(unsigned long totalMs);
  void mulaiProsesBaru();
  void alurProsesAwal();
  void alurMonitoringA();
  void resetSistem();
  void tampilkanSerial();
  void tampilkanRingkasanAkhir();
  const char *statusSistemText();
  const char *warnaText();
  const char *statusKomposText();
  const char *statusOnOff(bool aktif);
  const char *statusSDText();
  void print2Digits(Print &out, int value);
  void printTanggal(Print &out);
  void printJam(Print &out);
  bool isLeapYear(int year);
  int jumlahHariBulan(int month, int year);
  long tanggalKeNomorHari(int day, int month, int year);
  long waktuKeDetikAbsolut(int day, int month, int year, int hour, int minute, int second);
  bool elapsed(unsigned long nowMs, unsigned long previousMs, unsigned long intervalMs);

  void nextionInit();
  void nextionEndCmd();
  void nextionSetText(const char *objName, const String &value);
  void nextionUpdatePageMain();
  void tambahKeBufferLog();
  void nextionUpdatePageLogData();
  void nextionUpdatePageSuhu();
  void nextionUpdatePageKelembapan();
  void nextionUpdatePagePH();
  void nextionUpdatePageEnd();
  void nextionCommand(const char *cmd);
  void nextionGoPage(const char *pageName);
  void nextionPaksaIconEnd();

  // ============================================================
  // SETUP  ->  kotak "INISIALISASI SISTEM ARDUINO SENSOR RTC SD CARD HMI AKTUATOR"
  // ============================================================
  void setup() {
    Serial.begin(115200);
    Serial.println(F("=== SISTEM OTOMASI PENGOMPOSAN - ARDUINO MEGA 2560 ==="));
    Serial.println(F("=== (Alur sesuai diagram: MULAI -> masukkan sampah -> inisialisasi -> TEKAN START) ==="));
    delay(2000);

    initPins();
    initMotorPWM();
    initSensors();
    delay(1000);

      bacaRTC();
    Serial.print(F("RTC Saat Startup : "));
    printTanggal(Serial); Serial.print(' '); printJam(Serial); Serial.println();

    // ============================================================
    // SET RTC — AKTIFKAN SEKALI SAJA UNTUK KALIBRASI WAKTU
    // Format: myrtc.setDS1302Time(detik, menit, jam, hariMinggu(1-7), tanggal, bulan, tahun)
    // hariMinggu: 1=Minggu, 2=Senin, 3=Selasa, 4=Rabu, 5=Kamis, 6=Jumat, 7=Sabtu
    //
    // LANGKAH:
    // 1. Isi baris di bawah dengan tanggal/jam SAAT INI (perkirakan jamnya
    //    beberapa detik lebih maju karena proses compile+upload butuh waktu)
    // 2. Uncomment baris myrtc.setDS1302Time(...) di bawah
    // 3. Upload sketch ini ke Arduino
    // 4. Biarkan Arduino menyala beberapa detik agar RTC tersimpan
    // 5. COMMENT KEMBALI baris tersebut, lalu upload ULANG
    //    (supaya waktu tidak ke-reset terus setiap kali board restart/reset)
    // ============================================================


    initSDCard();
    nextionInit();

    bacaSensor();

    char tanggal[9];
    char jam[6];
    snprintf(tanggal, sizeof(tanggal), "%02d/%02d", hariIni, bulanIni);
    snprintf(jam,     sizeof(jam),     "%02d:%02d", jamIni, menitIni);

    strcpy(logBuffer[0].tanggal, tanggal);
    strcpy(logBuffer[0].jam, jam);
    logBuffer[0].suhu       = suhu;
    logBuffer[0].kelembapan = kelembapan;
    logBuffer[0].ph         = pH;
    strcpy(logBuffer[0].warna, warnaText());
    logBufferCount = 1;

    statusSistem = STANDBY;
    motorOFF();
    pompaOFF();
    buzzerOFF();

    nextionUpdatePageMain();
    nextionUpdatePageLogData();
    nextionUpdatePageEnd();

    Serial.println(F("Status awal: STANDBY. Masukkan sampah organik lalu tekan START."));
  }

  // ============================================================
  // LOOP UTAMA
  // Struktur mengikuti diagram:
  //   STANDBY  -> menunggu TEKAN START
  //   RUNNING  -> alurProsesAwal() (sampai label A) lalu alurMonitoringA() (loop A/B)
  //   FINISHED -> menunggu RESET (di luar diagram, ditambahkan agar alat bisa dipakai ulang)
  // ============================================================
  void loop() {
    unsigned long nowMs = millis();

    updateRTC();
    handleTombol();
    updateAktuator();
    updateBuzzer();
    updatePilotLamp();

    // [BARU] Health-check SD card berkala, TIDAK PEDULI status sistem,
    // supaya kartu yang lepas kontak / gagal init bisa terdeteksi dan
    // dicoba disambung ulang secara otomatis, bukan hanya sekali di setup().
    if (prevSdHealthCheckMillis == 0 ||
        elapsed(nowMs, prevSdHealthCheckMillis, SD_HEALTHCHECK_MS)) {
      prevSdHealthCheckMillis = nowMs;
      cekKesehatanSD();
    }

    // ============================================================
    // [DIUBAH] PEMBACAAN SENSOR NORMAL/TERUS-MENERUS
    // Berjalan berkala setiap INTERVAL_SENSOR_DETIK, TIDAK peduli
    // status sistem (STANDBY/RUNNING/FINISHED) maupun apakah motor
    // atau pompa sedang aktif. Ini menggantikan pembacaan sensor yang
    // sebelumnya hanya terjadi saat RUNNING dan digating oleh cooldown
    // motor.
    // ============================================================
    if (prevSensorMillis == 0 ||
        elapsed(nowMs, prevSensorMillis, (unsigned long)INTERVAL_SENSOR_DETIK * 1000UL)) {
      prevSensorMillis = nowMs;
      bacaSensor();
      tampilkanSerial();

      if (statusSistem == RUNNING) {
        nextionAddWaveformData(WAVEFORM_SUHU_ID,       1, suhuKeWaveform(suhu));
        nextionAddWaveformData(WAVEFORM_KELEMBAPAN_ID, 1, kelembapanKeWaveform(kelembapan));
        nextionAddWaveformData(WAVEFORM_PH_ID,         1, phKeWaveform(pH));
      }
    }

    // [DIAGRAM] "UPDATE KE HMI" bagian tampilan real-time (t0/t1/t2 dsb)
    static unsigned long prevNextionMain = 0;
    if (prevNextionMain == 0 || elapsed(nowMs, prevNextionMain, 250UL)) {
      prevNextionMain = nowMs;
      nextionUpdatePageMain();
      nextionUpdatePageSuhu();
      nextionUpdatePageKelembapan();
      nextionUpdatePagePH();
    }
  static unsigned long prevNextionEnd = 0;
  if (prevNextionEnd == 0 || elapsed(nowMs, prevNextionEnd, 1000UL)) {
    prevNextionEnd = nowMs;
    nextionUpdatePageEnd();
  }
    if (statusSistem == RUNNING) {
      // [DIUBAH] Logging SD sekarang berjalan terus selama RUNNING,
      // baik masih di fase awal (sebelum label A) maupun sudah di
      // loop monitoring (A). Sebelumnya logging hanya terjadi di
      // alurMonitoringA(), jadi ~2 menit pertama (stir awal + cek RH +
      // pompa + stir setelah siram) tidak ada data yang tersimpan sama
      // sekali.
      if (prevLogMillis == 0 || elapsed(nowMs, prevLogMillis, (unsigned long)INTERVAL_LOG_DETIK * 1000UL)) {
        prevLogMillis = nowMs;
        simpanDataSD();
        tambahKeBufferLog();
        nextionUpdatePageLogData();

        // Cek kematangan kompos hanya relevan setelah proses awal selesai
        // (label A), sesuai diagram asli.
        if (prosesAwalSelesai) {
          cekKematanganKompos();
        }
      }

      if (!prosesAwalSelesai) {
        alurProsesAwal();   // bagian sebelum label A
      } else {
        alurMonitoringA();  // loop A -> B -> (matang? selesai : ulangi A)
      }
    }
  }

  // ============================================================
  // PILOT LAMP
  // ============================================================
  void updatePilotLamp() {
    switch (statusSistem) {
      case STANDBY:
        digitalWrite(PILOT_KUNING, HIGH);
        digitalWrite(PILOT_HIJAU,  LOW);
        break;
      case RUNNING:
      case FINISHED:
        digitalWrite(PILOT_KUNING, LOW);
        digitalWrite(PILOT_HIJAU,  HIGH);
        break;
    }
  }

  // ============================================================
  // INISIALISASI PIN
  // ============================================================
  void initPins() {
    pinMode(BTN_START, INPUT_PULLUP);
    pinMode(BTN_RESET, INPUT_PULLUP);

    pinMode(RELAY_POMPA,  OUTPUT); digitalWrite(RELAY_POMPA,  HIGH);
    pinMode(RELAY_BUZZER, OUTPUT); digitalWrite(RELAY_BUZZER, HIGH);

    pinMode(PILOT_KUNING, OUTPUT); digitalWrite(PILOT_KUNING, HIGH);
    pinMode(PILOT_HIJAU,  OUTPUT); digitalWrite(PILOT_HIJAU,  LOW);

    pinMode(MOTOR_RPWM, OUTPUT);
    pinMode(MOTOR_LPWM, OUTPUT);
    pinMode(MOTOR_R_EN, OUTPUT);
    pinMode(MOTOR_L_EN, OUTPUT);

    pinMode(TCS_S0,  OUTPUT); digitalWrite(TCS_S0, HIGH);
    pinMode(TCS_S1,  OUTPUT); digitalWrite(TCS_S1, LOW);
    pinMode(TCS_S2,  OUTPUT);
    pinMode(TCS_S3,  OUTPUT);
    pinMode(TCS_OUT, INPUT);

    pinMode(DMS_PIN, OUTPUT); digitalWrite(DMS_PIN, HIGH);
  }

  // ============================================================
  // PWM TIMER1 -> ~62.5 kHz supaya noise BTS7960 lebih mudah diredam
  // ============================================================
  void initMotorPWM() {
    TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM10);
    TCCR1B = _BV(WGM12)  | _BV(CS10);
    Serial.println(F("[MOTOR] Timer1 PWM diset ke ~62.5 kHz (prescaler=1, Fast PWM 8-bit)."));
  }

  void initSensors() {
    sensorSuhu.begin();
    Serial.println(F("Sensor suhu DS18B20 siap."));
  }

  // ============================================================
  // SD CARD
  // [DIPERBAIKI] Retry lebih banyak (SD_INIT_MAX_RETRY) dengan jeda,
  // dan SPI.begin() dipanggil eksplisit dulu supaya bus SPI benar-benar
  // siap sebelum SD.begin() dicoba (mencegah gagal init karena race
  // dengan modul SPI lain / Nextion di boot awal).
  // ============================================================
  // ===================== KONSTANTA FILE LOG (dipakai konsisten) =====================
  const char LOG_FILE_PREFIX[] = "LOG";   // 3 karakter, aman untuk format 8.3
  const char LOG_FILE_SUFFIX[] = ".CSV";
  #define LOG_FILE_MAX_INDEX 999
  // Catatan format 8.3 (dari kodingan 1): library SD standar Arduino tidak
  // mendukung nama file panjang (LFN). "LOG"(3) + "001"(3) = 6 karakter
  // sebelum titik -> aman (maks 8). Jika prefix diganti, pastikan
  // panjang prefix + 3 digit index tetap <= 8 karakter.

  void initSDCard() {
    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(SD_CS_PIN, HIGH);
    SPI.begin();

    sdTersedia = false;
    for (int i = 1; i <= SD_INIT_MAX_RETRY; i++) {
      Serial.print(F("Mencoba inisialisasi SD Card... percobaan "));
      Serial.print(i); Serial.print('/'); Serial.println(SD_INIT_MAX_RETRY);

      if (SD.begin(SD_CS_PIN)) {
        sdTersedia = true;
        Serial.println(F("SD Card OK."));
        return;
      }
      delay(SD_INIT_RETRY_DELAY_MS);
    }

    sdTersedia = false;
    Serial.println(F("PERINGATAN: SD Card TIDAK terdeteksi setelah beberapa percobaan."));
  }

  bool cekKesehatanSD() {
    if (sdTersedia) return true;

    Serial.println(F("[SD] Kartu tidak tersedia, mencoba reconnect..."));
    if (SD.begin(SD_CS_PIN)) {
      sdTersedia = true;
      sdErrorSudahDilaporkan = false;
      Serial.println(F("[SD] Reconnect BERHASIL."));

      if (statusSistem == RUNNING && !fileLogSiap) {
        buatFileLogBaru();
      }
      return true;
    }

    if (!sdErrorSudahDilaporkan) {
      Serial.println(F("[SD] Reconnect GAGAL. Data sensor tetap jalan, tidak tersimpan ke SD."));
      sdErrorSudahDilaporkan = true;
    }
    return false;
  }

  // [DIPERBAIKI] sekarang benar-benar memakai LOG_FILE_PREFIX & LOG_FILE_SUFFIX,
  // bukan hardcode "LOG%03d.CSV" seperti sebelumnya -> konstanta jadi berguna,
  // bukan sekadar deklarasi mati.
  bool buatFileLogBaru() {
    fileLogSiap = false;

    if (!sdTersedia) {
      if (!cekKesehatanSD()) {
        Serial.println(F("[SD] Gagal membuat file log: SD Card tidak tersedia."));
        return false;
      }
    }

    for (int idx = 1; idx <= LOG_FILE_MAX_INDEX; idx++) {
      char namaFile[13];
      snprintf(namaFile, sizeof(namaFile), "%s%03d%s", LOG_FILE_PREFIX, idx, LOG_FILE_SUFFIX);

      if (!SD.exists(namaFile)) {
        strncpy(namaFileLogAktif, namaFile, sizeof(namaFileLogAktif));

        File f = SD.open(namaFileLogAktif, FILE_WRITE);
        if (!f) {
          Serial.print(F("[SD] Gagal membuat file: "));
          Serial.println(namaFileLogAktif);
          sdTersedia = false;
          return false;
        }
        f.close();
        fileLogSiap = true;
        Serial.print(F("[SD] File dibuat: "));
        Serial.println(namaFileLogAktif);
        tulisHeaderCSV();
        return true;
      }
    }

    Serial.println(F("[SD] Nomor file penuh (index 1-999 sudah terpakai semua)."));
    return false;
  }

  void tulisHeaderCSV() {
    if (!sdTersedia || !fileLogSiap) return;
    File dataFile = SD.open(namaFileLogAktif, FILE_WRITE);
    if (!dataFile) {
      Serial.println(F("[SD] GAGAL: tidak bisa membuka file CSV untuk header."));
      sdTersedia = false;
      return;
    }
    if (dataFile.size() == 0) {
      dataFile.println(F("Hari,Tanggal,Jam,StatusSistem,Suhu,Kelembapan,pH,"
                          "PulseR,PulseG,PulseB,R,G,B,Warna,"
                          "StatusMotor,StatusPompa,StatusBuzzer,StatusKompos,"
                          "ADC_Kelembapan,ADC_pH"));
    }
    dataFile.close();
  }

  bool simpanDataSD() {
    if (!sdTersedia) {
      if (!cekKesehatanSD()) {
        jumlahGagalTulisSD++;
        Serial.println(F("[SD] GAGAL simpan data: SD Card tidak tersedia."));
        return false;
      }
    }
    if (!fileLogSiap) {
      Serial.println(F("[SD] File log belum siap, mencoba membuat file baru..."));
      if (!buatFileLogBaru()) {
        jumlahGagalTulisSD++;
        Serial.println(F("[SD] GAGAL simpan data: file log tidak bisa dibuat."));
        return false;
      }
    }

    bool berhasil = false;
    for (int percobaan = 1; percobaan <= SD_WRITE_MAX_RETRY && !berhasil; percobaan++) {
      File dataFile = SD.open(namaFileLogAktif, FILE_WRITE);
      if (!dataFile) {
        Serial.print(F("[SD] GAGAL buka file CSV (percobaan ")); Serial.print(percobaan); Serial.println(F(")."));
        sdTersedia = false;
        if (cekKesehatanSD()) buatFileLogBaru();
        continue;
      }

      dataFile.print(hariPengomposan);          dataFile.print(',');
      printTanggal(dataFile);                   dataFile.print(',');
      printJam(dataFile);                       dataFile.print(',');
      dataFile.print(statusSistemText());       dataFile.print(',');
      dataFile.print(suhu, 2);                  dataFile.print(',');
      dataFile.print(kelembapan, 2);            dataFile.print(',');
      dataFile.print(pH, 2);                    dataFile.print(',');
      dataFile.print(pulseR);                   dataFile.print(',');
      dataFile.print(pulseG);                   dataFile.print(',');
      dataFile.print(pulseB);                   dataFile.print(',');
      dataFile.print(nilaiR);                   dataFile.print(',');
      dataFile.print(nilaiG);                   dataFile.print(',');
      dataFile.print(nilaiB);                   dataFile.print(',');
      dataFile.print(warnaText());              dataFile.print(',');
      dataFile.print(statusOnOff(motorAktif));  dataFile.print(',');
      dataFile.print(statusOnOff(pompaAktif));  dataFile.print(',');
      dataFile.print(statusOnOff(buzzerAktif)); dataFile.print(',');
      dataFile.print(statusKomposText());       dataFile.print(',');
      dataFile.print(adcKelembapanTerakhir);    dataFile.print(',');
      dataFile.println(adcPhTerakhir);

      dataFile.close();
      berhasil = true;
    }

    if (berhasil) {
      jumlahSukesTulisSD++;
      Serial.print(F("[SD] Data tersimpan ke ")); Serial.println(namaFileLogAktif);
    } else {
      jumlahGagalTulisSD++;
      Serial.println(F("[SD] GAGAL total menyimpan data setelah beberapa percobaan."));
    }
    return berhasil;
  }
  // ============================================================
  // RTC DAN PERHITUNGAN DURASI
  // ============================================================
  void bacaRTC() {
    myrtc.updateTime();
    detikIni   = myrtc.seconds;
    menitIni   = myrtc.minutes;
    jamIni     = myrtc.hours;
    hariMinggu = myrtc.dayofweek;
    hariIni    = myrtc.dayofmonth;
    bulanIni   = myrtc.month;
    tahunIni   = myrtc.year;
  }

  void updateRTC() {
    unsigned long nowMs = millis();
    if (prevRtcMillis == 0 || elapsed(nowMs, prevRtcMillis, 200UL)) {
      prevRtcMillis = nowMs;
      bacaRTC();
      hitungDurasiPengomposan();
    }
  }

  long waktuKeDetikAbsolut(int day, int month, int year, int hour, int minute, int second) {
    long nomorHari = tanggalKeNomorHari(day, month, year);
    if (nomorHari <= 0) return -1;
    return (nomorHari * 86400L) + ((long)hour * 3600L) + ((long)minute * 60L) + (long)second;
  }

  void hitungDurasiPengomposan() {
    if (!prosesAktif) {
      hariPengomposan = jamSisaDurasi = menitSisaDurasi = 0;
      return;
    }

    long detikMulaiAbs    = waktuKeDetikAbsolut(tanggalMulai, bulanMulai, tahunMulai, jamMulai, menitMulai, detikMulai);
    long detikSekarangAbs = waktuKeDetikAbsolut(hariIni, bulanIni, tahunIni, jamIni, menitIni, detikIni);

    if (detikMulaiAbs < 0 || detikSekarangAbs < 0 || detikSekarangAbs < detikMulaiAbs) {
      hariPengomposan = jamSisaDurasi = menitSisaDurasi = 0;
      return;
    }

    long selisihDetik    = detikSekarangAbs - detikMulaiAbs;
    hariPengomposan      = (int)(selisihDetik / 86400L);
    long sisaSetelahHari = selisihDetik % 86400L;
    jamSisaDurasi        = (int)(sisaSetelahHari / 3600L);
    menitSisaDurasi      = (int)((sisaSetelahHari % 3600L) / 60L);
  }

  bool isLeapYear(int year) {
    if (year % 400 == 0) return true;
    if (year % 100 == 0) return false;
    return (year % 4 == 0);
  }

  int jumlahHariBulan(int month, int year) {
    static const int hariPerBulan[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    if (month < 1 || month > 12) return 0;
    if (month == 2) return isLeapYear(year) ? 29 : 28;
    return hariPerBulan[month - 1];
  }

  long tanggalKeNomorHari(int day, int month, int year) {
    if (year < 2000 || month < 1 || month > 12 || day < 1) return 0;
    if (day > jumlahHariBulan(month, year)) return 0;
    long totalHari = 0;
    for (int y = 2000; y < year; y++) totalHari += isLeapYear(y) ? 366 : 365;
    for (int m = 1; m < month; m++) totalHari += jumlahHariBulan(m, year);
    totalHari += day;
    return totalHari;
  }

  // ============================================================
  // PEMBACAAN SENSOR  ->  kotak "BACA SENSOR DS18B20 MOISTURE PH TCS3200"
  // [DIUBAH] Pembacaan sensor dibuat NORMAL/terus-menerus: tidak lagi
  // diblokir saat motor/pompa aktif maupun saat status sistem STANDBY.
  // Sensor dibaca berkala oleh loop() apa pun kondisi sistem/aktuatornya.
  // ============================================================
void bacaSensor() {
  sensorSuhu.requestTemperatures();
  float suhuBaca = sensorSuhu.getTempCByIndex(0);

  // [DIPERBAIKI] retry sampai 3x kalau gagal/di luar rentang wajar DS18B20,
  // karena kegagalan baca kadang cuma sesaat (noise motor, jalur kabel panjang)
  byte percobaanSuhu = 0;
  while ((suhuBaca == DEVICE_DISCONNECTED_C || suhuBaca < -55.0 || suhuBaca > 125.0)
         && percobaanSuhu < 3) {
    percobaanSuhu++;
    delay(50);
    sensorSuhu.requestTemperatures();
    suhuBaca = sensorSuhu.getTempCByIndex(0);
  }

  if (suhuBaca == DEVICE_DISCONNECTED_C || suhuBaca < -55.0 || suhuBaca > 125.0) {
    suhuSensorError = true;
    Serial.println(F("PERINGATAN: DS18B20 tidak terbaca setelah 3x percobaan."));
    // suhu TIDAK diupdate -> tetap pakai nilai valid terakhir, bukan ikut rusak
  } else {
    suhuSensorError = false;
    bufferSuhu[filterIdx] = suhuBaca;
    suhu = medianFilter(bufferSuhu, FILTER_SIZE);
  }

    float rhBaca = bacaKelembapanPersen();
    bufferKelembapan[filterIdx] = rhBaca;
    kelembapan = medianFilter(bufferKelembapan, FILTER_SIZE);

    float phBaca = hitungPH();
    bufferPH[filterIdx] = phBaca;
    pH = medianFilter(bufferPH, FILTER_SIZE);

    filterIdx = (filterIdx + 1) % FILTER_SIZE;

    bacaWarna();
    if (statusSistem == RUNNING && !komposMatang) {
    if (suhu > -100.0) {
      akumSuhu       += suhu;
      akumKelembapan += kelembapan;
      akumPh         += pH;
      jumlahSampelAkumulasi++;
    }
  }
  }

  float bacaKelembapanPersen() {
    int adc = bacaAnalogRata(PIN_KELEMBAPAN, MOISTURE_JUMLAH_SAMPEL, MOISTURE_SAMPLE_DELAY_MS);
    adcKelembapanTerakhir = adc;
    float persen = ((float)(ADC_KERING - adc) * 85.0) / (float)(ADC_KERING - ADC_BASAH);
    return constrain(persen, 15.0, 100.0);
  }

  float hitungPH() {
    digitalWrite(DMS_PIN, LOW);
    // [DIUBAH] gunakan tundaResponsif() bukan delay() polos, supaya
    // tombol START/RESET tetap dicek selama 5 detik stabilisasi pH.
    tundaResponsif(PH_TUNGGU_STABIL_MS);

    int adc = bacaAnalogRata(PIN_PH, PH_JUMLAH_SAMPEL, PH_SAMPLE_DELAY_MS);

    digitalWrite(DMS_PIN, HIGH);

    adcPhTerakhir = adc;

    static int adcTerakhirValid = 110;

    if (adc > 5) {
      adcTerakhirValid = adc;
    } else {
      adc = adcTerakhirValid;
      adcPhTerakhir = adc;
    }

    float phValue = (PH_SLOPE * adc) + PH_INTERCEPT;

    return constrain(phValue, 0.0, 14.0);
  }

  int bacaAnalogRata(byte pin, byte jumlahSampel, unsigned int jedaMs) {
    long total = 0;
    for (byte i = 0; i < jumlahSampel; i++) {
      total += analogRead(pin);
      delay(jedaMs);
    }
    return (int)(total / jumlahSampel);
  }

  // ============================================================
  // SENSOR WARNA TCS3200
  // ============================================================
  void bacaWarna() {
    sensorWarnaError = false;

    pulseR = bacaPulseWarna(LOW,  LOW);
    pulseG = bacaPulseWarna(HIGH, HIGH);
    pulseB = bacaPulseWarna(LOW,  HIGH);

    if (pulseR == 0 || pulseG == 0 || pulseB == 0) {
      sensorWarnaError = true;
      Serial.println(F("ERROR SENSOR WARNA (TCS3200 tidak terbaca)."));
      // [DIUBAH] Jangan bunyikan buzzer error saat motor SEDANG berputar.
      // Getaran/noise motor pengaduk secara wajar bisa mengganggu sensor
      // warna sesaat (mis. saat tahap "MOTOR PENGADUK 1 MENIT" di awal
      // proses) - ini BUKAN indikasi kematangan/kegagalan, jadi jangan
      // dianggap error nyata. Buzzer error hanya untuk kegagalan sensor
      // saat motor benar-benar diam.
      if (statusSistem == RUNNING && !motorAktif) {
        bunyikanBuzzerErrorSensorWarna();
      }
      return;
    }

    buzzerErrorSensorWarnaSudahBunyi = false;

    nilaiR = (int)pulseR;
  nilaiG = (int)pulseG;
  nilaiB = (int)pulseB;

  klasifikasiWarna();
  }

  unsigned long bacaPulseWarna(byte s2State, byte s3State) {
    unsigned long total = 0;
    byte validSamples   = 0;
    digitalWrite(TCS_S2, s2State);
    digitalWrite(TCS_S3, s3State);
    delay(5);

    for (byte i = 0; i < TCS_SAMPLE_COUNT; i++) {
      unsigned long pulse = pulseIn(TCS_OUT, LOW, TCS_PULSE_TIMEOUT_US);
      if (pulse > 0) { total += pulse; validSamples++; }
      delay(TCS_SAMPLE_DELAY_MS);
    }

    return validSamples == 0 ? 0 : total / validSamples;
  }

  int normalisasiPulse(unsigned long pulse, unsigned long pulseMin, unsigned long pulseMax) {
    if (pulseMin >= pulseMax) return 0;
    if (pulse <= pulseMin) return 255;
    if (pulse >= pulseMax) return 0;
    return (int)map((long)pulse, (long)pulseMin, (long)pulseMax, 255, 0);
  }

  struct WarnaRef {
    WarnaKompos kategori;
    unsigned long r;
    unsigned long g;
    unsigned long b;
  };

  WarnaRef referensiWarna[] = {
    { WARNA_PUTIH,            53, 51, 47 },
    { WARNA_HIJAU,            54, 45, 55 },
    { WARNA_HIJAU_KEKUNINGAN, 54, 45, 55 }, // sementara disamakan jika belum ada data khusus
    { WARNA_KUNING,           29, 34, 46 },
    { WARNA_COKLAT_MUDA,      56, 62, 59 },
    { WARNA_COKLAT,           60, 66, 62 },
    { WARNA_COKLAT_GELAP,     73, 70, 63 }
  };

  const int JUMLAH_REFERENSI_WARNA = sizeof(referensiWarna) / sizeof(WarnaRef);

  void klasifikasiWarna() {
    float jarakTerkecil = 1e12;
    WarnaKompos kategoriTerdekat = WARNA_COKLAT_MUDA;

    for (int i = 0; i < JUMLAH_REFERENSI_WARNA; i++) {
      float dR = (float)pulseR - (float)referensiWarna[i].r;
      float dG = (float)pulseG - (float)referensiWarna[i].g;
      float dB = (float)pulseB - (float)referensiWarna[i].b;

      float jarakKuadrat = (dR * dR) + (dG * dG) + (dB * dB);

      if (jarakKuadrat < jarakTerkecil) {
        jarakTerkecil    = jarakKuadrat;
        kategoriTerdekat = referensiWarna[i].kategori;
      }
    }

    warnaKompos = kategoriTerdekat;
  }

  // ============================================================
  // POMPA
  // ============================================================
  void aktifkanPompa() {
    digitalWrite(RELAY_POMPA, LOW);
    pompaAktif       = true;
    pompaStartMillis = millis();
    pompaDurationMs  = (unsigned long)DURASI_POMPA_DETIK * 1000UL;
    Serial.print(F("[DIAGRAM] POMPA AKTIF selama "));
    Serial.print(DURASI_POMPA_DETIK);
    Serial.println(F(" detik."));
  }

  void pompaOFF() {
    digitalWrite(RELAY_POMPA, HIGH);
    pompaAktif = false;
  }

  // ============================================================
  // MOTOR
  // ============================================================
  void aktifkanMotor(unsigned long durasiMs, MotorPurpose purpose) {
    digitalWrite(MOTOR_R_EN, HIGH);
    digitalWrite(MOTOR_L_EN, HIGH);
    analogWrite(MOTOR_LPWM, MOTOR_PWM);
    analogWrite(MOTOR_RPWM, 0);
    motorAktif       = true;
    motorStartMillis = millis();
    motorDurationMs  = durasiMs;
    motorPurpose     = purpose;
    motorStopMillis  = 0;

    Serial.print(F("[MOTOR] ON - durasi: "));
    Serial.print(durasiMs / 1000UL);
    Serial.println(F(" detik."));
  }

  void motorOFF() {
    analogWrite(MOTOR_RPWM, 0);
    analogWrite(MOTOR_LPWM, 0);
    digitalWrite(MOTOR_R_EN, LOW);
    digitalWrite(MOTOR_L_EN, LOW);
    motorAktif   = false;
    motorPurpose = MOTOR_NONE;
    motorStopMillis = millis();

    Serial.println(F("[MOTOR] OFF - cooldown sensor dimulai."));
  }

  // ============================================================
  // UPDATE AKTUATOR (non-blocking timer utk motor & pompa)
  // ============================================================
  void updateAktuator() {
    unsigned long nowMs = millis();

    if (pompaAktif && elapsed(nowMs, pompaStartMillis, pompaDurationMs)) {
      pompaOFF();
      Serial.println(F("Pompa OFF."));
    }

    if (motorAktif && elapsed(nowMs, motorStartMillis, motorDurationMs)) {
      motorOFF();
      Serial.println(F("Motor pengaduk selesai."));
    }
  }

  // ============================================================
  // JADWAL PENGADUKAN HARIAN  ->  kotak "SET JADWAL PENGADUKAN HARIAN"
  // dan diamond "APAKAH WAKTU TERCAPAI? 00/04/08/12/16/20"
  // ============================================================
  bool cekWaktuJadwalAduk() {
    for (int i = 0; i < JUMLAH_JADWAL_ADUK; i++) {
      if (jamIni == JADWAL_ADUK_JAM[i]) return true;
    }
    return false;
  }

  bool belumDiadukJamIni() {
    long tanggalSekarang = tanggalKeNomorHari(hariIni, bulanIni, tahunIni);
    if (tanggalSekarang <= 0) return false;
    return !(tanggalAdukTerakhir == tanggalSekarang && jamAdukTerakhir == jamIni);
  }

  void catatWaktuAdukTerakhir() {
    tanggalAdukTerakhir = tanggalKeNomorHari(hariIni, bulanIni, tahunIni);
    jamAdukTerakhir     = jamIni;
  }

  // ============================================================
  // KEMATANGAN KOMPOS (label B)
  // Syarat sesuai diagram: pH 6.8 - 8.0 DAN warna coklat gelap
  // ============================================================
  void cekKematanganKompos() {
    bool phOK    = (pH >= PH_MIN_MATANG && pH <= PH_MAX_MATANG);
    bool warnaOK = (warnaKompos == WARNA_COKLAT_GELAP);

    if (phOK && warnaOK) {
      komposMatang = true;
      masukFinished();   // KOMPOS MATANG -> BUZZER 10 DETIK -> SELESAI
      return;
    }

    komposMatang = false;   // tidak matang -> tetap pada loop A (tidak ada aksi tambahan)
  }

  void masukFinished() {
    if (statusSistem == FINISHED) return;

    motorOFF();
    pompaOFF();
    statusSistem = FINISHED;
    bunyikanBuzzerMatang();   // AKTIFKAN BUZZER 10 DETIK

    Serial.println(F("=== KOMPOS MATANG - STATUS FINISHED (SELESAI) ==="));
    simpanDataSD();
    tambahKeBufferLog();
  nextionUpdatePageMain();
  nextionUpdatePageLogData();

  nextionGoPage("End");
  delay(150);
  nextionUpdatePageEnd();
  delay(100);
  nextionUpdatePageEnd();

  tampilkanRingkasanAkhir();
  }

  // ============================================================
  // BUZZER
  // ============================================================
  void aktifkanBuzzer(unsigned long durasiMs) {
    if (durasiMs == 0) return;

    digitalWrite(RELAY_BUZZER, LOW);
    buzzerAktif       = true;
    buzzerStartMillis = millis();
    buzzerDurationMs  = durasiMs;
  }

  void bunyikanBuzzerMatang() {
    if (buzzerMatangSudahBunyi) return;

    buzzerMatangSudahBunyi = true;
    aktifkanBuzzer((unsigned long)DURASI_BUZZER_DETIK * 1000UL);
    Serial.println(F("Buzzer MATANG aktif sekali (10 detik)."));
  }

  void bunyikanBuzzerErrorSensorWarna() {
    if (buzzerErrorSensorWarnaSudahBunyi) return;

    buzzerErrorSensorWarnaSudahBunyi = true;
    aktifkanBuzzer(1000UL);
    Serial.println(F("Buzzer ERROR sensor warna aktif sekali."));
  }

  void buzzerOFF() {
    digitalWrite(RELAY_BUZZER, HIGH);
    buzzerAktif = false;
  }

  void updateBuzzer() {
    if (buzzerAktif && elapsed(millis(), buzzerStartMillis, buzzerDurationMs)) {
      buzzerOFF();
      Serial.println(F("Buzzer OFF."));
    }
  }

  // ============================================================
  // TOMBOL DAN STATE MACHINE
  // Hanya START dan RESET yang digunakan (sesuai diagram: tidak ada
  // tombol STOP/PAUSE). RESET ditambahkan agar alat dapat dipakai
  // ulang setelah SELESAI, karena diagram tidak menggambarkan jalan
  // kembali dari SELESAI ke MULAI.
  // ============================================================
  void handleTombol() {
    bool startPressed = tombolPressed(BTN_START, false, startStable, startLastRaw, startDebounceMillis);
    bool resetPressed = tombolPressed(BTN_RESET, true,  resetStable, resetLastRaw, resetDebounceMillis);

    switch (statusSistem) {
      case STANDBY:
        if (startPressed) mulaiProsesBaru();
        break;
      case RUNNING:
      case FINISHED:
        if (resetPressed) resetSistem();
        break;
    }
  }

  bool tombolPressed(byte pin, bool aktifHigh, bool &stableState, bool &lastRawState, unsigned long &lastDebounceMillis) {
    bool rawState = aktifHigh ? (digitalRead(pin) == HIGH) : (digitalRead(pin) == LOW);

    if (rawState != lastRawState) {
      lastDebounceMillis = millis();
      lastRawState       = rawState;
    }

    if (elapsed(millis(), lastDebounceMillis, DEBOUNCE_MS)) {
      if (rawState != stableState) {
        stableState = rawState;
        if (stableState) return true;
      }
    }
    return false;
  }

  // ============================================================
  // [BARU] TUNDA RESPONSIF
  // Pengganti delay() blocking biasa. Dipakai khususnya untuk menunggu
  // PH_TUNGGU_STABIL_MS (5 detik) di hitungPH(), yang sebelumnya membuat
  // loop() macet total sehingga tombol START/RESET terasa lambat/delay.
  // Selama menunggu, tombol tetap dicek per 20ms sehingga START/RESET
  // tetap responsif walau sedang di tengah pembacaan sensor.
  // ============================================================
  void tundaResponsif(unsigned long totalMs) {
    unsigned long mulai = millis();
    while ((unsigned long)(millis() - mulai) < totalMs) {
      handleTombol();
      updateAktuator();
      updateBuzzer();
      updatePilotLamp();
      delay(20);
    }
  }

  // ============================================================
  // TEKAN START  ->  memulai seluruh alur diagram dari "MASUKKAN SAMPAH ORGANIK"
  // (asumsi: sampah sudah dimasukkan operator sebelum menekan START)
  // [DIPERBAIKI] buatFileLogBaru() sekarang mencoba reconnect SD dulu
  // lewat cekKesehatanSD(), jadi kalau kartu sempat lepas kontak lalu
  // dipasang lagi tepat sebelum START ditekan, file tetap bisa dibuat.
  // ============================================================
  void mulaiProsesBaru() {
    bacaRTC();

    if (!buatFileLogBaru()) {
      Serial.println(F("[SD] PERINGATAN: Proses tetap dimulai walau file log SD "
                        "GAGAL dibuat. Sistem akan terus mencoba membuat file "
                        "secara otomatis selama RUNNING."));
    }

    prosesAktif  = true;
    komposMatang = false;
    prosesAwalSelesai = false;

    buzzerMatangSudahBunyi = false;
    buzzerErrorSensorWarnaSudahBunyi = false;

    tanggalMulai = hariIni;  bulanMulai = bulanIni;  tahunMulai = tahunIni;
    jamMulai     = jamIni;   menitMulai = menitIni;   detikMulai = detikIni;

    tanggalAdukTerakhir  = -1;
    jamAdukTerakhir      = -1;

    akumSuhu = akumKelembapan = akumPh = 0.0;
    jumlahSampelAkumulasi = 0;

    jumlahGagalTulisSD = 0;
    jumlahSukesTulisSD = 0;

    motorStopMillis = 0;
    filterIdx = 0;
    for (int i = 0; i < FILTER_SIZE; i++) {
      bufferSuhu[i]        = 25.0;
      bufferKelembapan[i]  = 50.0;
      bufferPH[i]          = 7.0;
    }

    logBufferCount = 0;

    hitungDurasiPengomposan();
    statusSistem = RUNNING;
    motorOFF(); pompaOFF(); buzzerOFF();
    // [DIUBAH] Bip "buzzer start" dihapus karena tidak ada di diagram.
    // Sesuai diagram, buzzer hanya berbunyi sekali yaitu 10 detik saat
    // KOMPOS MATANG (label B), bukan di awal proses.

    // Mulai dari tahap pertama diagram: MOTOR PENGADUK 1 MENIT
    tahapAwal = TAHAP_STIR_AWAL;
    aksiTahapDimulai = false;

    Serial.println(F("START ditekan dari STANDBY."));
    Serial.print(F("Tanggal/Jam mulai: "));
    printTanggal(Serial); Serial.print(' '); printJam(Serial); Serial.println();
    Serial.println(F("Status: RUNNING. Mengikuti alur diagram dari tahap 'MOTOR PENGADUK 1 MENIT'."));

    prevSensorMillis = 0;
    prevLogMillis    = 0;
    prevSdHealthCheckMillis = 0;

    bacaSensor();
    simpanDataSD();
    tambahKeBufferLog();

    nextionUpdatePageMain();
    nextionUpdatePageSuhu();
    nextionUpdatePageKelembapan();
    nextionUpdatePagePH();
    nextionUpdatePageEnd();
    nextionUpdatePageLogData();
  }

  // ============================================================
  // ALUR PROSES AWAL (sebelum label A pada diagram)
  //   MOTOR PENGADUK 1 MENIT -> BACA SENSOR -> CEK KELEMBAPAN
  //   -> (RH<40%? POMPA 15 DETIK -> MOTOR 1 MENIT) -> label A
  // ============================================================
  void alurProsesAwal() {
    switch (tahapAwal) {

      case TAHAP_STIR_AWAL:
        // [DIAGRAM] MOTOR PENGADUK 1 MENIT
        if (!aksiTahapDimulai) {
          Serial.println(F("[ALUR] MOTOR PENGADUK 1 MENIT (awal)."));
          aktifkanMotor((unsigned long)DURASI_ADUK_AWAL_MENIT * 60000UL, MOTOR_STIR_AWAL);
          aksiTahapDimulai = true;
        }
        if (!motorAktif) {
          tahapAwal = TAHAP_BACA_SENSOR_AWAL;
          aksiTahapDimulai = false;
        }
        break;

      case TAHAP_BACA_SENSOR_AWAL:
        // [DIAGRAM] BACA SENSOR DS18B20 MOISTURE PH TCS3200
        // [DIUBAH] Sensor kini dibaca normal/terus-menerus di loop() utama,
        // jadi tahap ini cukup memakai nilai suhu/kelembapan/pH terkini
        // (tidak perlu menunggu cooldown motor lagi).
        Serial.println(F("[ALUR] BACA SENSOR (menggunakan nilai terkini dari pembacaan latar belakang)."));
        tahapAwal = TAHAP_CEK_KELEMBAPAN;
        break;

      case TAHAP_CEK_KELEMBAPAN:
        // [DIAGRAM] CEK KELEMBAPAN -> RH < 40% ?
        Serial.println(F("[ALUR] CEK KELEMBAPAN -> RH < 40%?"));
        if (kelembapan < RH_MIN_MATANG) {
          Serial.println(F("  -> YA. Menuju POMPA AKTIF 15 DETIK."));
          tahapAwal = TAHAP_POMPA_AKTIF;
        } else {
          Serial.println(F("  -> TIDAK. Lanjut ke loop monitoring (A)."));
          tahapAwal = TAHAP_SELESAI_AWAL;
        }
        break;

      case TAHAP_POMPA_AKTIF:
        // [DIAGRAM] POMPA AKTIF 15 DETIK
        if (!aksiTahapDimulai) {
          aktifkanPompa();
          aksiTahapDimulai = true;
        }
        if (!pompaAktif) {
          tahapAwal = TAHAP_STIR_SETELAH_SIRAM;
          aksiTahapDimulai = false;
        }
        break;

      case TAHAP_STIR_SETELAH_SIRAM:
        // [DIAGRAM] MOTOR AKTIF 1 MENIT
        if (!aksiTahapDimulai) {
          Serial.println(F("[ALUR] MOTOR AKTIF 1 MENIT (setelah penyiraman)."));
          aktifkanMotor((unsigned long)DURASI_ADUK_SETELAH_SIRAM_MENIT * 60000UL, MOTOR_SETELAH_SIRAM);
          aksiTahapDimulai = true;
        }
        if (!motorAktif) {
          tahapAwal = TAHAP_SELESAI_AWAL;
          aksiTahapDimulai = false;
        }
        break;

      case TAHAP_SELESAI_AWAL:
        // -> lompat ke label A pada diagram
        prosesAwalSelesai = true;
        prevSensorMillis = millis();
        prevLogMillis    = millis();
        Serial.println(F("[ALUR] Proses awal selesai -> masuk ke loop monitoring (A)."));
        break;
    }
  }

  // ============================================================
  // LOOP A/B (label A sampai label B pada diagram, diulang terus)
  //   UPDATE STATUS SENSOR & AKTUATOR -> SET JADWAL PENGADUKAN HARIAN
  //   -> waktu tercapai? MOTOR 1 MENIT (RTC) : MONITORING SENSOR &
  //      STATUS AKTUATOR
  //   -> UPDATE KE HMI DAN SIMPAN KE SD CARD
  //   -> CEK PARAMETER KEMATANGAN KOMPOS (label B)
  //      -> matang? SELESAI : ulangi label A
  // ============================================================
  void alurMonitoringA() {
    unsigned long nowMs = millis();

    // [DIAGRAM] UPDATE STATUS SENSOR DAN AKTUATOR
    // (dilakukan oleh updateAktuator()/updatePilotLamp() yang sudah
    //  dipanggil setiap iterasi loop())

    // [DIAGRAM] SET JADWAL PENGADUKAN HARIAN + diamond "APAKAH WAKTU TERCAPAI?"
    bool waktuTercapai = cekWaktuJadwalAduk();

    if (waktuTercapai && !motorAktif && !pompaAktif && belumDiadukJamIni()) {
      // [DIAGRAM] MOTOR 1 MENIT (RTC)
      catatWaktuAdukTerakhir();
      Serial.print(F("[ALUR-A] Jadwal jam "));
      Serial.print(jamIni);
      Serial.println(F(":00 tercapai -> MOTOR 1 MENIT (RTC)."));
      aktifkanMotor((unsigned long)DURASI_ADUK_TERJADWAL_MENIT * 60000UL, MOTOR_JADWAL);
    }
  }

  // ============================================================
  // TOMBOL RESET  ->  kembali ke STANDBY (fitur tambahan agar alat
  // dapat dipakai ulang; tidak digambarkan pada diagram)
  // ============================================================
  void resetSistem() {
    motorOFF();
    pompaOFF();
    buzzerOFF();

    motorStopMillis = 0;

    filterIdx = 0;
    for (int i = 0; i < FILTER_SIZE; i++) {
      bufferSuhu[i]       = 25.0;
      bufferKelembapan[i] = 50.0;
      bufferPH[i]         = 7.0;
    }

    prosesAktif  = false;
    komposMatang = false;
    prosesAwalSelesai = false;
    tahapAwal = TAHAP_STIR_AWAL;
    aksiTahapDimulai = false;

    buzzerMatangSudahBunyi = false;
    buzzerErrorSensorWarnaSudahBunyi = false;

    tanggalMulai = bulanMulai = tahunMulai = 0;
    jamMulai     = menitMulai = detikMulai = 0;
    hariPengomposan = jamSisaDurasi = menitSisaDurasi = 0;

    tanggalAdukTerakhir  = -1;
    jamAdukTerakhir      = -1;

    akumSuhu = akumKelembapan = akumPh = 0.0;
    jumlahSampelAkumulasi = 0;

    fileLogSiap         = false;
    namaFileLogAktif[0] = '\0';
    prevSensorMillis    = 0;
    prevLogMillis       = 0;
    prevSdHealthCheckMillis = 0;
    jumlahGagalTulisSD  = 0;
    jumlahSukesTulisSD  = 0;
    sdErrorSudahDilaporkan = false;

    logBufferCount = 0;

    statusSistem = STANDBY;

    Serial.println(F("RESET ditekan. Sistem kembali STANDBY."));
    nextionUpdatePageMain();
    nextionUpdatePageLogData();
    nextionUpdatePageEnd();
  }

  // ============================================================
  // SERIAL MONITOR
  // ============================================================
  void tampilkanSerial() {
    Serial.println();
    Serial.println(F("=== DATA MONITORING KOMPOS ==="));
    Serial.print(F("Tanggal          : ")); printTanggal(Serial); Serial.println();
    Serial.print(F("Jam              : ")); printJam(Serial);     Serial.println();
    Serial.print(F("Hari Pengomposan : ")); Serial.println(hariPengomposan);

    Serial.print(F("Suhu             : "));
    if (suhu <= -100.0) Serial.println(F("ERROR"));
    else { Serial.print(suhu, 2); Serial.println(F(" C")); }

    Serial.print(F("ADC Moisture     : ")); Serial.println(adcKelembapanTerakhir);
    Serial.print(F("Kelembapan       : ")); Serial.print(kelembapan, 2); Serial.println(F(" %"));
    Serial.print(F("ADC pH           : ")); Serial.println(adcPhTerakhir);
    Serial.print(F("pH               : ")); Serial.println(pH, 2);
    Serial.print(F("Pulse R (us)     : ")); Serial.println(pulseR);
    Serial.print(F("Pulse G (us)     : ")); Serial.println(pulseG);
    Serial.print(F("Pulse B (us)     : ")); Serial.println(pulseB);
    Serial.print(F("Pulse Klasifikasi: R=")); Serial.print(nilaiR);
    Serial.print(F(" G=")); Serial.print(nilaiG);
    Serial.print(F(" B=")); Serial.println(nilaiB);
    Serial.print(F("Warna            : ")); Serial.println(warnaText());
    if (sensorWarnaError) Serial.println(F("ERROR: SENSOR TCS3200"));

    Serial.print(F("Syarat Matang(B) : "));
    Serial.print(F("pH="));
    Serial.print((pH >= PH_MIN_MATANG && pH <= PH_MAX_MATANG) ? F("OK") : F("--"));
    Serial.print(F(" Warna="));
    Serial.println(warnaKompos == WARNA_COKLAT_GELAP ? F("OK") : F("--"));

    Serial.print(F("Status Motor     : ")); Serial.println(statusOnOff(motorAktif));
    Serial.print(F("Status Pompa     : ")); Serial.println(statusOnOff(pompaAktif));
    Serial.print(F("Status Sistem    : ")); Serial.println(statusSistemText());
    Serial.print(F("Status Kompos    : ")); Serial.println(statusKomposText());
    Serial.print(F("Status SD Card   : ")); Serial.println(statusSDText());
    Serial.print(F("SD Sukses/Gagal  : ")); Serial.print(jumlahSukesTulisSD);
    Serial.print('/'); Serial.println(jumlahGagalTulisSD);

    Serial.println(F("=============================="));
  }

  void tampilkanRingkasanAkhir() {
    float rataSuhu       = (jumlahSampelAkumulasi > 0) ? (akumSuhu / jumlahSampelAkumulasi)       : 0.0;
    float rataKelembapan = (jumlahSampelAkumulasi > 0) ? (akumKelembapan / jumlahSampelAkumulasi) : 0.0;
    float rataPh         = (jumlahSampelAkumulasi > 0) ? (akumPh / jumlahSampelAkumulasi)         : 0.0;

    Serial.println(F("=== RINGKASAN AKHIR PENGOMPOSAN (SELESAI) ==="));
    Serial.print(F("Status Kompos    : ")); Serial.println(statusKomposText());
    Serial.print(F("Rata-rata Suhu   : ")); Serial.print(rataSuhu, 2);       Serial.println(F(" C"));
    Serial.print(F("Rata-rata RH     : ")); Serial.print(rataKelembapan, 2); Serial.println(F(" %"));
    Serial.print(F("Rata-rata pH     : ")); Serial.println(rataPh, 2);
    Serial.print(F("Durasi Total     : "));
    Serial.print(hariPengomposan); Serial.print(F(" Hari "));
    Serial.print(jamSisaDurasi);   Serial.print(F(" Jam "));
    Serial.print(menitSisaDurasi); Serial.println(F(" Menit"));
    Serial.println(F("===================================="));
  }

  const char *statusSistemText() {
    switch (statusSistem) {
      case STANDBY:  return "STANDBY";
      case RUNNING:  return "RUNNING";
      case FINISHED: return "FINISHED";
      default:       return "UNKNOWN";
    }
  }

  const char *warnaText() {
    switch (warnaKompos) {
      case WARNA_HIJAU:            return "HIJAU";
      case WARNA_HIJAU_KEKUNINGAN: return "HIJAU KEKUNINGAN";
      case WARNA_KUNING:           return "KUNING";
      case WARNA_PUTIH:            return "PUTIH";
      case WARNA_COKLAT_MUDA:      return "COKLAT MUDA";
      case WARNA_COKLAT:           return "COKLAT";
      case WARNA_COKLAT_GELAP:     return "COKLAT GELAP";
      default:                     return "COKLAT MUDA";
    }
  }

  const char *statusKomposText() { return komposMatang ? "MATANG" : "BELUM MATANG"; }
  const char *statusOnOff(bool aktif) { return aktif ? "ON" : "OFF"; }
  const char *statusSDText() { return sdTersedia ? (fileLogSiap ? "OK" : "SIAP-TANPA-FILE") : "TIDAK TERDETEKSI"; }

  void print2Digits(Print &out, int value) {
    if (value < 10) out.print('0');
    out.print(value);
  }

  void printTanggal(Print &out) {
    print2Digits(out, hariIni); out.print('/');
    print2Digits(out, bulanIni); out.print('/');
    out.print(tahunIni);
  }

  void printJam(Print &out) {
    print2Digits(out, jamIni); out.print(':');
    print2Digits(out, menitIni); out.print(':');
    print2Digits(out, detikIni);
  }

  bool elapsed(unsigned long nowMs, unsigned long previousMs, unsigned long intervalMs) {
    return (unsigned long)(nowMs - previousMs) >= intervalMs;
  }

  // ============================================================
  // HMI NEXTION
  // ============================================================
  void nextionInit() {
    NEXTION_SERIAL.begin(NEXTION_BAUD);
    Serial.print(F("HMI Nextion siap di Serial3, "));
    Serial.print(NEXTION_BAUD);
    Serial.println(F(" baud."));
  }

  void nextionEndCmd() {
    NEXTION_SERIAL.write(0xFF);
    NEXTION_SERIAL.write(0xFF);
    NEXTION_SERIAL.write(0xFF);
  }

  void nextionSetText(const char *objName, const String &value) {
    NEXTION_SERIAL.print(objName);
    NEXTION_SERIAL.print(F(".txt=\""));
    NEXTION_SERIAL.print(value);
    NEXTION_SERIAL.print('"');
    nextionEndCmd();
  }

  void nextionCommand(const char *cmd) {
    NEXTION_SERIAL.print(cmd);
    nextionEndCmd();
  }

  void nextionGoPage(const char *pageName) {
    NEXTION_SERIAL.print("page ");
    NEXTION_SERIAL.print(pageName);
    nextionEndCmd();
  }

  void nextionPaksaIconEnd() {
    if (komposMatang || statusSistem == FINISHED) {
      nextionCommand("End.tm0.en=0");
      delay(100);
      nextionCommand("End.p0.pic=2");
      delay(100);
      nextionCommand("End.p0.pic=2");
    } else {
      nextionCommand("End.p0.pic=3");
      delay(100);
      nextionCommand("End.tm0.en=1");
    }
  }

  void nextionUpdatePageMain() {
    nextionSetText("Main.t0", String(suhu, 2) + " C");
    nextionSetText("Main.t1", String(kelembapan, 2) + " %");
    nextionSetText("Main.t2", String(pH, 2));
    nextionSetText("Main.g0", String(warnaText()));
    nextionSetText("Main.t4", String(statusSistemText()));
    nextionSetText("Main.t5", String(statusOnOff(motorAktif)));
    nextionSetText("Main.t6", String(statusOnOff(pompaAktif)));
    nextionSetText("Main.t7", String(statusOnOff(buzzerAktif)));
    nextionSetText("Main.t8", String(hariPengomposan) + " Hari");

    char durasi[24];
    snprintf(durasi, sizeof(durasi), "%d Jam %d Menit", jamSisaDurasi, menitSisaDurasi);
    nextionSetText("Main.g1", String(durasi));

    char rtcText[12];
    snprintf(rtcText, sizeof(rtcText), "%02d:%02d:%02d", jamIni, menitIni, detikIni);
    nextionSetText("Main.t10", String(rtcText));

    // [BARU] Tampilkan status SD Card di HMI (perlu komponen teks
    // "t11" pada halaman Main; sesuaikan nama objek jika berbeda di
    // project Nextion Anda).
    nextionSetText("Main.t11", String("SD:") + statusSDText());
  }

  void tambahKeBufferLog() {
    if (logBufferCount >= LOG_BUFFER_SIZE) {
      for (int i = 0; i < LOG_BUFFER_SIZE - 1; i++) {
        logBuffer[i] = logBuffer[i + 1];
      }
      logBufferCount = LOG_BUFFER_SIZE - 1;
    }

    LogEntry entry;
    snprintf(entry.tanggal, sizeof(entry.tanggal), "%02d/%02d", hariIni, bulanIni);
    snprintf(entry.jam,     sizeof(entry.jam),     "%02d:%02d", jamIni, menitIni);
    entry.suhu       = suhu;
    entry.kelembapan = kelembapan;
    entry.ph         = pH;
    strncpy(entry.warna, warnaText(), sizeof(entry.warna));

    logBuffer[logBufferCount] = entry;
    logBufferCount++;
  }

  void nextionUpdatePageLogData() {
    for (int i = 0; i < LOG_BUFFER_SIZE; i++) {
      char objNo[16], objTanggal[16], objWaktu[16], objSuhu[16],
          objRH[16], objPh[16], objWarna[16];

      snprintf(objNo,      sizeof(objNo),      "LogData.t%d", 35 + i);
      snprintf(objTanggal, sizeof(objTanggal), "LogData.t%d", 28 + i);
      snprintf(objWaktu,   sizeof(objWaktu),   "LogData.t%d", 21 + i);
      snprintf(objSuhu,    sizeof(objSuhu),    "LogData.t%d",  0 + i);
      snprintf(objRH,      sizeof(objRH),      "LogData.t%d",  7 + i);
      snprintf(objPh,      sizeof(objPh),      "LogData.t%d", 14 + i);
      snprintf(objWarna,   sizeof(objWarna),   "LogData.g%d", i);

      if (i < logBufferCount) {
        LogEntry &e = logBuffer[i];
        nextionSetText(objNo,      String(i + 1));
        nextionSetText(objTanggal, String(e.tanggal));
        nextionSetText(objWaktu,   String(e.jam));
        nextionSetText(objSuhu,    String(e.suhu, 1));
        nextionSetText(objRH,      String(e.kelembapan, 0));
        nextionSetText(objPh,      String(e.ph, 1));
        nextionSetText(objWarna,   String(e.warna));
      } else {
        nextionSetText(objNo,      String(""));
        nextionSetText(objTanggal, String(""));
        nextionSetText(objWaktu,   String(""));
        nextionSetText(objSuhu,    String(""));
        nextionSetText(objRH,      String(""));
        nextionSetText(objPh,      String(""));
        nextionSetText(objWarna,   String(""));
      }
    }
  }

  // ============================================================
  // KONVERSI NILAI SENSOR -> BYTE WAVEFORM
  // ============================================================
  byte suhuKeWaveform(float s) {
    if (s <= -100.0) return 0;
    float clamp = constrain(s, 10.0, 61.0);
    return (byte)((clamp - 10.0) / (61.0 - 10.0) * 255.0);
  }

  byte kelembapanKeWaveform(float rh) {
    float clamp = constrain(rh, 0.0, 100.0);
    return (byte)(clamp / 100.0 * 255.0);
  }

  byte phKeWaveform(float ph) {
    float clamp = constrain(ph, 4.0, 14.0);
    return (byte)((clamp - 4.0) / (14.0 - 4.0) * 255.0);
  }

  void nextionAddWaveformData(byte waveformId, byte channel, byte value) {
    String kirimData = "add ";
    kirimData += waveformId;
    kirimData += ",";
    kirimData += channel;
    kirimData += ",";
    kirimData += value;
    NEXTION_SERIAL.print(kirimData);
    NEXTION_SERIAL.write(0xFF);
    NEXTION_SERIAL.write(0xFF);
    NEXTION_SERIAL.write(0xFF);
  }

  void nextionUpdatePageSuhu() {
    char buf[16];
    if (suhu <= -100.0) {
      nextionSetText("Suhu.t7", String("ERROR"));
    } else {
      snprintf(buf, sizeof(buf), "%.2f C", suhu);
      nextionSetText("Suhu.t7", String(buf));
    }
  }

  void nextionUpdatePageKelembapan() {
    char buf[16];
    snprintf(buf, sizeof(buf), "%.2f %%", kelembapan);
    nextionSetText("Kelembapan.t7", String(buf));
  }

  void nextionUpdatePagePH() {
    char buf[12];
    snprintf(buf, sizeof(buf), "%.2f", pH);
    nextionSetText("pH.t7", String(buf));
  }

  void nextionUpdatePageEnd() {
    float tampilSuhu =
        (jumlahSampelAkumulasi > 0) ? (akumSuhu / jumlahSampelAkumulasi) : suhu;

    float tampilKelembapan =
        (jumlahSampelAkumulasi > 0) ? (akumKelembapan / jumlahSampelAkumulasi) : kelembapan;

    float tampilPh =
        (jumlahSampelAkumulasi > 0) ? (akumPh / jumlahSampelAkumulasi) : pH;

    // ==========================
    // DATA PAGE END
    // ==========================
    nextionSetText("End.t0", String(statusKomposText()));

    if (tampilSuhu <= -100.0) {
      nextionSetText("End.t1", String("ERROR"));
    } else {
      nextionSetText("End.t1", String(tampilSuhu, 1) + " C");
    }

    nextionSetText("End.t2", String(tampilKelembapan, 1) + " %");
    nextionSetText("End.t3", String(tampilPh, 2));

    char durasi[40];
    sprintf(durasi, "%d Hari %d Jam %d Menit",
            hariPengomposan, jamSisaDurasi, menitSisaDurasi);
    nextionSetText("End.t4", String(durasi));

    // ==========================
    // ICON PAGE END
    // pic 2 = checklist
    // pic 3 = ikon muter
    // ==========================
    if (komposMatang || statusSistem == FINISHED) {
      NEXTION_SERIAL.print("End.tm0.en=0");
      nextionEndCmd();
      delay(30);

      NEXTION_SERIAL.print("End.p0.pic=2");
      nextionEndCmd();
    } else {
      NEXTION_SERIAL.print("End.p0.pic=3");
      nextionEndCmd();
      delay(30);

      NEXTION_SERIAL.print("End.tm0.en=1");
      nextionEndCmd();
    }
  }