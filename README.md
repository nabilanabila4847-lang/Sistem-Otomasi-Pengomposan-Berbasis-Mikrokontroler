## Author

**Nabila**

Fresh Graduate D3 Teknik Elektronika Industri.

### Bidang yang Diminati

- Industrial Automation
- Electrical Engineering
- Instrumentation
- Maintenance Engineering
- Embedded System
- Industrial IoT

### Contact

- GitHub: [nabilanabila4847-lang](https://github.com/nabilanabila4847-lang)
- LinkedIn: https://www.linkedin.com/in/nabila130/
# Sistem Otomasi Pengomposan Berbasis Mikrokontroler

Sistem otomasi pengomposan yang dirancang untuk melakukan monitoring kondisi kompos dan mengendalikan beberapa aktuator secara otomatis menggunakan Arduino Mega.

Project ini mengintegrasikan sensor suhu, pH, kelembapan, dan warna dengan motor DC, pompa, relay, HMI Nextion, RTC, serta SD Card.

## Project Overview

Proses pengomposan membutuhkan pemantauan kondisi lingkungan agar bahan organik dapat terurai dengan baik.

Pemantauan secara manual memiliki beberapa keterbatasan, seperti:

- Pengukuran tidak dilakukan secara terus-menerus.
- Kondisi kompos dapat berubah tanpa diketahui operator.
- Data pengukuran tidak tercatat secara otomatis.
- Pengoperasian motor dan pompa masih bergantung pada manusia.

Sistem ini dibuat untuk membantu melakukan monitoring dan pengendalian proses pengomposan secara otomatis.

## Tujuan Project

- Memonitor suhu kompos.
- Memonitor nilai pH.
- Memonitor tingkat kelembapan.
- Mendeteksi perubahan warna material kompos.
- Menampilkan kondisi sistem melalui HMI.
- Menyimpan data pengukuran ke SD Card.
- Mengendalikan motor dan pompa berdasarkan logika program.
- Mengurangi ketergantungan terhadap monitoring manual.

## Fitur Utama

- Monitoring suhu menggunakan DS18B20.
- Monitoring pH menggunakan sensor pH.
- Monitoring kelembapan menggunakan Capacitive Soil Moisture Sensor.
- Deteksi warna menggunakan TCS3200.
- Tampilan informasi melalui HMI Nextion.
- Penyimpanan data menggunakan SD Card.
- Pencatatan waktu menggunakan RTC.
- Kontrol motor DC.
- Kontrol pompa.
- Pengaturan kecepatan menggunakan PWM.
- Komunikasi UART, SPI, dan I2C.

## Arsitektur Sistem

```text
DS18B20 ────────────────┐
Sensor pH ──────────────┤
Moisture Sensor ────────┤
TCS3200 ────────────────┤
RTC ────────────────────┤
                        ▼
                  Arduino Mega
                 ┌──────┼─────────┐
                 │      │         │
                 ▼      ▼         ▼
           HMI Nextion SD Card   Relay
                                  │
                          ┌───────┴───────┐
                          ▼               ▼
                       Motor DC          Pompa