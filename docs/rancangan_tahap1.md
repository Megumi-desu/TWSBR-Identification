# Rancangan Tahap 1: fondasi firmware identifikasi dan B2

Status: **disetujui dan diimplementasikan** (3 Desember 2026), termasuk usulan bagian 8. Build tanpa warning;
**belum diuji di robot.** Langkah uji: `docs/uji_b2.md`.

Penanda sumber: **[D]** dari dokumen, **[U]** jawaban Rachmat (3 Des 2026), **[T]** teori/perhitungan,
**[S]** usulan yang perlu disetujui.

## 0. Fakta dan hasil verifikasi

### 0.1 Nilai yang sudah ada [U]

| Besaran | Nilai | Catatan |
|---|---|---|
| Jari-jari roda r | 0,03375 m | **Sementara:** setengah diameter 67,5 mm [U]. Uji gelinding (Pers. 3.13) menyusul; `x` dihitung ulang offline dari encoder mentah. |
| Massa satu roda | 0,041 kg | |
| Massa badan tanpa roda Mp | 1,192 kg | dari `Data2/IP_OFF_T05_r10.json` |
| Ip | 2,91e-3 kg·m² | uji bifilar |
| Iw | tidak diukur | ditaksir dari data |
| l | 0,040 m | jarak poros ke pusat massa badan, dari Rachmat (3 Des 2026) |
| IMU | MPU6050, WHO_AM_I 0x68 | tanda sudah terverifikasi |
| GPIO16 | tidak dipakai | |

### 0.2 Duty nol: proposal benar [D]

Datasheet `Komponen/AT8236-TP.PDF`, Table 1:

| IN1 | IN2 | Keluaran |
|---|---|---|
| 0 | 0 | High-Z (coast); sleep setelah 1,2 ms (tipikal), bangun 45 µs |
| 1 | 0 | maju (OUT1 = H, OUT2 = L) |
| 0 | 1 | mundur (OUT1 = L, OUT2 = H) |
| 1 | 1 | kedua keluaran L: brake, slow decay |

`motor.c` di `Testing-TWSBR` memberi 0/0 untuk `u = 0`, padahal untuk `u -> 0+` hasilnya 1/1. Jadi ada
lompatan dari slow decay ke coast tepat di nol, dan Pers. (3.3) tidak berlaku pada coast.

Rancangan memisahkan dua keadaan:

- **D = 0 saat merekam** = IN1 = IN2 = 1 (brake). Sesuai proposal 3.2.
- **Motor dimatikan** (boot, init, tombol henti, error, berkas ditutup atau gagal ditutup) = IN1 = IN2 = 0 (coast).
  Tidak ada tegangan dari catu ke motor. Ditandai bit status `DRIVE_OFF`, karena V_a = D·V_s tidak berlaku.

### 0.3 Temuan datasheet yang berbeda dari proposal [D]

- Datasheet Tech Public menulis VM operasi 6,5-40 V (absolut 45 V). Proposal 3.2 menulis "hingga 17 V" (mengutip Yahboom).
  Batas **papan** tetap belum diketahui (rating kapasitor dan regulator di papan).
- Arus keluaran absolut 3,5 A (duty 100 %), OCP tipikal 4,2 A.
- Chip punya regulasi arus (VREF/ISEN). Apakah papan memakainya belum diperiksa. Bila aktif, arus akan mendatar
  walaupun duty naik, dan Pers. (3.3) tidak berlaku pada keadaan itu.

### 0.4 Jalur daya VM: baterai -> auto buck-boost 12 V -> VM [U]

Buck-boost **dipakai**, agar tegangan stabil dan selaras dengan topik lain. Ini berbeda dari proposal 3.2.

| Aspek | Dampak |
|---|---|
| Model | V_a = D·V_s tetap berlaku, karena ADC driver membaca VM, yaitu keluaran converter [T]. V_s tetap direkam tiap siklus |
| Papan driver | 12 V berada dalam label 5-12 V; paket 3S penuh 12,6 V sedikit di atasnya [D] |
| Arus regeneratif | converter umumnya tidak menyerap arus balik, sehingga VM dapat naik saat mengerem atau berbalik arah [T]. Berlaku juga saat menyeimbang |
| Proteksi LiPo | ADC tidak melihat tegangan baterai. Batas 10,5 V di firmware hanya mendeteksi gangguan VM. **Perlu alarm LiPo di konektor balance (>= 3,5 V/sel)** [S] |
| Batas arus | bila converter masuk batas arus, V_s turun; dip yang lebih cepat dari satu siklus tidak terlihat penuh [T] |
| Ripple | ripple switching diperiksa dengan osiloskop |

Syarat sebelum dipakai untuk data [S]:

1. Model modul, rating tegangan dan arus, dan apakah keluarannya sinkron/dua arah dicatat. **Belum diketahui.**
2. VM diamati dengan osiloskop pada uji REV bertahap, dengan konfigurasi daya yang sama dengan pengambilan data.
3. Bila VM melewati batas (keputusan 3): tambah kapasitor low-ESR di dekat pin VM (rating >= 25 V), atau
   rangkaian clamp/TVS; nilainya ditentukan dari hasil ukur, lalu uji diulang.
4. Proposal 3.2 (diagram daya, pernyataan "tidak ada regulator", penyerapan arus regeneratif oleh baterai),
   3.4.4 (REV) dan arti batas 10,5 V direvisi, dan pembimbing diberi tahu.
5. Konfigurasi daya tidak boleh berubah di antara rekaman yang dipakai bersama.

## 1. Struktur komponen

Ya, memakai `components/` (dua komponen, sesuai `CLAUDE.md`).

```
TWSBR-Identification/
  CMakeLists.txt
  sdkconfig.defaults
  components/
    twsbr_platform/   include/  twsbr_config.h twsbr_safe_io.h twsbr_motor.h twsbr_encoder.h
                                twsbr_mpu6050.h twsbr_vbat.h twsbr_angle_filter.h twsbr_led.h
    twsbr_logger/     include/  twsbr_record.h twsbr_logger.h
  main/
    main.c            memilih aplikasi lewat TWSBR_APP (di twsbr_config.h)
    ctrl_cycle.c/.h   urutan siklus 5 ms, dipakai semua aplikasi
    app_rectest.c     Langkah 2: rekam IMU + encoder, tanpa motor
    app_b2.c          Langkah 3
    b2_config.h       parameter uji B2 (bukan pin, bukan tanda)
```

| Komponen | REQUIRES | PRIV_REQUIRES |
|---|---|---|
| `twsbr_platform` | `esp_driver_gpio` | `esp_driver_i2c esp_driver_ledc esp_driver_pcnt esp_adc esp_timer freertos log` |
| `twsbr_logger` | (hanya komponen bawaan) | `twsbr_platform fatfs sdmmc esp_driver_sdspi esp_driver_spi vfs esp_timer freertos log` |
| `main` | - | `twsbr_platform twsbr_logger esp_driver_uart esp_app_format esp_hw_support esp_timer freertos log` |

`-Wdouble-promotion` dipasang per komponen milik proyek dengan `target_compile_options`.

`sdkconfig.defaults`: `CONFIG_FREERTOS_HZ=1000`, `CONFIG_FATFS_LFN_HEAP=y`, `CONFIG_ESPTOOLPY_FLASHSIZE_4MB=y`,
`CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_160=y`. `sdkconfig` lama (FREERTOS_HZ=100) harus dibuat ulang.
`ctrl_cycle.c` juga memuat `#error` bila `configTICK_RATE_HZ != 1000`.

### Antarmuka publik (ringkas)

```c
/* twsbr_safe_io.h */
void safe_outputs_init(void);                       /* all motor pins LOW, SD CS HIGH */

/* twsbr_motor.h : duty is in the ROBOT frame (+ = forward) */
esp_err_t motor_init(void);                                      /* leaves motors disabled */
float     motor_quantize(float duty);                            /* clamp + 11-bit rounding */
esp_err_t motor_set_duty(motor_side_t side, float duty);         /* 0 = brake (slow decay) */
esp_err_t motor_disable(motor_side_t side);                      /* IN1=IN2=0, coast */
esp_err_t motor_disable_all(void);

/* twsbr_encoder.h : counts already multiplied by SIGN_ENC_x */
esp_err_t encoder_init(void);
esp_err_t encoder_read(int32_t *n_left, int32_t *n_right);
esp_err_t encoder_zero(void);

/* twsbr_mpu6050.h */
esp_err_t mpu_init(mpu_info_t *info);                            /* WHO_AM_I, config, INT */
esp_err_t mpu_calibrate_gyro(mpu_info_t *info);                  /* robot must be still */
esp_err_t mpu_read_raw(mpu_raw_t *out);
void      mpu_int_get(int64_t *last_us, uint32_t *count);

/* twsbr_vbat.h */
esp_err_t vbat_init(void);
esp_err_t vbat_read(float *volts);                               /* mean of VBAT_N_AVG conversions */

/* twsbr_angle_filter.h : port of comp_filter.c, no new filter */
void  angle_filter_init(angle_filter_t *f, float tau_s, float ts_s);
float angle_filter_update(angle_filter_t *f, float phi_acc, float omega);

/* twsbr_logger.h */
esp_err_t logger_mount(void);
esp_err_t logger_open(const char *stem, const char *header_body, logger_file_t *info); /* picks free _rNN */
bool      logger_push(const twsbr_record_t *rec);                /* zero wait, false = dropped */
bool      logger_push_event(const logger_event_t *ev);           /* sidecar .EVT, zero wait */
esp_err_t logger_close(void);                                    /* drain, flush, fsync, close */
void      logger_get_status(logger_status_t *st);                /* written, dropped, max write us, error */
```

## 2. Rekaman 80 byte (`rec80_v1`, little-endian) [D: Tabel 3.1 dan 3.5]

| Offset | Medan | Tipe | Satuan | Arti |
|---|---|---|---|---|
| 0 | `k` | uint32 | - | nomor siklus, naik tiap siklus walaupun rekaman dibuang |
| 4 | `t_us` | uint32 | µs | waktu bangun siklus, relatif terhadap k = 0 |
| 8 | `eta` | float | V | eksitasi |
| 12 | `u` | float | V | perintah pengendali |
| 16 | `ud` | float | V | perintah diferensial |
| 20 | `duty_l` | float | - | D_L,k: dihitung di siklus k, diterapkan di awal k+1 |
| 24 | `duty_r` | float | - | D_R,k |
| 28 | `vs` | float | V | tegangan catu siklus k |
| 32 | `va_l` | float | V | D_L,k-1 · V_s,k (bekerja pada interval k) |
| 36 | `va_r` | float | V | D_R,k-1 · V_s,k |
| 40 | `n_l` | int32 | count | encoder kiri, sudah dikali tanda (+ = maju), nol di k = 0 |
| 44 | `n_r` | int32 | count | encoder kanan |
| 48 | `x` | float | m | r·(2π·n̄/CPR + phi_hat), Pers. (3.5) |
| 52 | `phi_hat` | float | rad | filter komplementer dikurangi phi0 (+ = condong ke depan) |
| 56 | `omega` | float | rad/s | SY·(gy - bias) |
| 60 | `ax, ay, az` | int16×3 | LSB | register mentah, kerangka sensor |
| 66 | `gx, gy, gz` | int16×3 | LSB | register mentah, tanpa koreksi bias |
| 72 | `imu_age_us` | uint16 | µs | waktu baca - waktu pulsa INT terakhir, jenuh di 65535 |
| 74 | `exec_us` | uint16 | µs | dari bangun sampai rekaman dibentuk |
| 76 | `status` | uint16 | bit | lihat bawah |
| 78 | `reserved` | uint16 | - | selalu 0 |

`static_assert(sizeof(twsbr_record_t) == 80)` ditambah `static_assert(offsetof(...))` untuk offset 8, 40, 60, 72, 78.

**Definisi D [D]:** Tabel 3.1 mendefinisikan D_k dari Pers. (3.2), dan Pers. (3.3) menyatakan V_a,k = D_k-1·V_s,k.
Jadi kolom D di baris k adalah D_k, sedangkan V_a di baris k memakai D dari baris sebelumnya. Nilai D yang
direkam adalah nilai **sesudah** kuantisasi 11 bit.

**Tanda encoder:** direkam sudah bertanda. Ini sesuai Tabel 3.7 (n positif = maju), dan hitungan mentah dapat
dipulihkan tanpa kehilangan (mentah = SIGN_ENC · n, tanda ada di header). Saran saya di Langkah 0 untuk merekam
mentah saya tarik.

| Bit | Nama | Arti |
|---|---|---|
| 0 | `SAT` | duty dibatasi (batas ±1 atau batas aplikasi) |
| 1 | `IMU_NEW` | ada pulsa INT baru sejak pembacaan sebelumnya |
| 2 | `IMU_ERR` | pembacaan I2C gagal; medan IMU menahan nilai terakhir (celah IMU) |
| 3 | `SAFETY` | batas aman tercapai pada siklus ini |
| 4 | `EVENT` | ada kejadian B2 pada siklus ini (rincian di `.EVT`) |
| 5 | `DRIVE_OFF` | motor coast; V_a tidak mewakili tegangan terminal |
| 6 | `VBAT_ERR` | pembacaan ADC gagal; `vs` menahan nilai terakhir |
| 7 | `ENC_ERR` | pembacaan PCNT gagal |
| 8 | `USER_STOP` | tombol henti ditekan |
| 9-15 | - | 0 |

**Pengisi kanal pada B2:** `eta = u = ud = 0`. Roda yang tidak diuji: coast, `duty = va = 0`
(`DRIVE_OFF` merujuk pada roda yang diuji). IMU, `phi_hat`,
`omega` dan `x` diisi nilai nyata dengan filter yang sudah ada [U]. `x` pada B2 tidak bermakna sebagai posisi robot.

## 3. Header berkas

Blok **tetap 4096 byte** (8 sektor) berisi teks ASCII, lalu rekaman 80 byte berurutan. Teks dipilih agar
aplikasi lain dapat menambah parameter tanpa menggeser offset apa pun [S].

```
TWSBR rec80_v1 header_version=1 header_bytes=4096 record_bytes=80
key: value
...
end_header
(diisi '\n' sampai byte ke-4096)
```

| Kelompok | Kunci |
|---|---|
| Identitas | `file, record_type, app, firmware_name, firmware_version, git (=none), build_date, idf_version, chip_revision` |
| Waktu | `ts_s=0.005, freertos_hz=1000, cpu_mhz=160` |
| Konvensi | `theta_pos=forward, u_pos=forward, x_pos=forward, yaw_pos=ccw_from_top, sign_motor_l=-1, sign_motor_r=1, sign_enc_l=1, sign_enc_r=-1, sign_sx, sign_sy, sign_sz, sign_syaw, encoder_counts=signed` |
| Pin | `pins_motor_l, pins_motor_r, pins_enc_l, pins_enc_r, pins_i2c, pin_imu_int, pins_sd, pin_vbat` |
| Mekanik | `cpr_wheel=827.2, r_m=0.033750, r_source=half_diameter_provisional, vm_source=battery_buckboost_12v, wheel_mass_kg=0.041, body_mass_kg=1.192, ip_kgm2=0.00291, iw_kgm2=not_measured, l_m=0.040` |
| IMU | `imu_chip, who_am_i, smplrt_div=0, dlpf_cfg=2, gyro_fs_dps=500, accel_fs_g=2, gyro_lsb_per_dps=65.5, accel_lsb_per_g=16384, gyro_bias_x/y/z_dps, tau_cf_s=0.5, phi0_rad=0, phi0_status=not_measured` |
| ADC | `adc_atten_db=6, adc_bits=12, adc_cali (efuse/default_vref), vbat_divider=11.51 (skala efektif, sementara), vbat_n_avg` |
| Aktuator | `pwm_hz=20000, pwm_bits=11, decay=slow, vc_l_v=not_measured, vc_r_v=not_measured` |
| Pengendali, eksitasi | `controller=none, excitation=none` |
| B2 | `wheel, direction, test, supply (lab/bb, dinyatakan operator)` dan seluruh batas, level, durasi, laju ramp, kriteria deteksi |
| Kondisi | `vs_start_v` |

- Nilai yang belum diukur ditulis `not_measured` (menjadi `null` di JSON), bukan angka tebakan.
- `dlpf_cfg = 2` sesuai aturan 3.7 untuk Ts = 5 ms: bandwidth 94/98 Hz, di bawah Nyquist 100 Hz [D+T].
- `tau_cf_s = 0,5` masih nilai sementara dari `Testing-TWSBR`.
- Ringkasan akhir (jumlah rekaman, yang dibuang) tidak ditulis ke header; pembaca menghitungnya dari berkas.
- Git ditunda [U]: `git=none`; `firmware_version` berupa string manual di konfigurasi.

## 4. Nama berkas

`B2_<L|R>_<FWD|BWD>_<LR|NL|DZ|REV>_r<NN>.BIN` ditambah `.EVT` dengan stem yang sama.

- Contoh: `B2_L_FWD_DZ_r03.BIN`. Untuk REV, arah berarti arah **pertama** sebelum dibalik.
- `NN` dipilih otomatis (01-99); berkas lama tidak pernah ditimpa.
- Uji fondasi: `TEST_OFF_T05_rNN.BIN` (bukan rekaman dataset).
- **[S] Perlu persetujuan pembimbing**, karena contoh pembimbing `B2_L_FWD_r03` tidak memuat jenis uji.

## 5. Urutan siklus 5 ms (sama untuk semua aplikasi) [D: 3.1]

Tugas kontrol di core 1, `xTaskDelayUntil`; tugas penulis di core 0.

| Langkah | Kegiatan | Perkiraan |
|---|---|---|
| 0 | bangun, catat `t_k` | - |
| 1 | periksa flag henti; **terapkan D_k-1** (berlaku pada periode PWM berikutnya, ≤ 50 µs) | < 20 µs [T] |
| 2 | baca dua encoder (PCNT) | < 10 µs [T] |
| 3 | catat umur sampel, baca 14 register IMU | ± 0,4 ms [D] |
| 4 | baca V_s (rerata N konversi) | N = 8: belum diukur, dugaan < 0,5 ms |
| 5 | filter sudut, x, V_a = D_k-1·V_s,k; logika aplikasi menghasilkan η, u, u_d, D_k; periksa batas aman | < 0,1 ms [T] |
| 6 | bentuk rekaman, `exec_us`, `xQueueSend` tanpa menunggu | < 30 µs [T] |

Total diperkirakan ± 1 ms. Angka sebenarnya dibaca dari `exec_us`.

- Pengecualian: tombol henti dan batas aman mematikan motor **seketika** pada siklus itu, tanpa menunggu satu sampel.
- **V_s:** `vbat.c` di `Testing-TWSBR` melakukan satu konversi per panggilan, lalu `balance_test.c` menyaringnya
  (τ ≈ 0,5 s). Rancangan ini mengikuti proposal 3.3.2: rerata N konversi per siklus **tanpa filter** untuk rekaman
  dan V_a. Untuk batas aman dipakai nilai yang sama dengan syarat beberapa siklus berturut-turut.
- Antrean statis 1024 rekaman (80 kB), tulis per blok 128 rekaman (10.240 byte) [D], `fsync` tiap 4 blok (± 2,6 s) [S].
  Muat tidaknya di DRAM dibuktikan saat build.
- SD SPI 5 MHz (20 MHz gagal) dari `Testing-TWSBR`. Laju data 16 kB/s.
- ISR INT hanya mencatat timestamp dan penghitung.

## 6. Rancangan B2

### 6.1 Mesin keadaan

```
IDLE --sel,supply--> SELECTED --open (cek V_s)--> READY (merekam, D=0 brake)
READY --go--> RUNNING (satu langkah/ramp) --selesai--> READY
RUNNING --henti/batas--> READY (motor coast)
READY --close--> CLOSING --> IDLE (motor coast)
mana pun --error SD/motor/V_s--> FAULT (motor coast, tutup berkas bila bisa)
```

### 6.2 Perintah serial (UART0, 115200)

| Perintah (diakhiri Enter) | Fungsi |
|---|---|
| **spasi** atau **x** (tanpa Enter) | henti. Selalu aktif, juga di tengah baris ketikan. Motor mati ≤ 1 siklus setelah byte diterima |
| `sel:L,FWD,DZ` | pilih roda (`L`/`R`), arah (`FWD`/`BWD`), uji (`LR`/`NL`/`DZ`/`REV`) |
| `supply:lab` atau `supply:bb` | pernyataan operator: catu lab, atau baterai + buck-boost (konfigurasi data). REV menolak bila bukan `bb` |
| `open` | cek V_s, buat berkas, mulai merekam |
| `go` atau `go:0.12` | jalankan langkah berikutnya dari daftar, atau duty tertentu (≤ batas uji) |
| `hold:20` | lama tahan langkah NL dalam detik (≤ 30), untuk pemeriksaan terminal dengan osiloskop (Pers. 3.3) |
| `i:0.152` | catat arus multimeter (A) untuk langkah yang sedang/baru selesai |
| `v:12.01` | catat pembacaan tegangan eksternal (uji idle, skala ADC) |
| `ilim:1.0` | batas arus operator (bawaan 1,0 A, maksimum 2,5 A, sebelum `open`); arus ketikan >= ilim menghentikan langkah dan memblokir duty itu ke atas |
| `close`, `st`, `h` | tutup berkas, status, bantuan |

Supaya spasi selalu berarti henti, pemisah argumen adalah titik dua dan koma. Tidak ada perintah atau argumen
yang memuat huruf `x`.

### 6.3 Pencatatan arus

Berkas `.EVT` (CSV), ditulis oleh tugas penulis dan di-`fsync` per baris:

`event,step,k,duty_cmd,vs_v,va_v,current_a,value,n,note`

Kejadian: `step_start, hold_start, hold_end, step_end, current, vref, dz_move, dz_stop, dz_no_motion, rev_flip, stop, safety`.
`value` = kecepatan roda [rad/s] pada `hold_end`, atau tegangan referensi pada `vref`. Baris rekaman pada `k`
yang sama diberi bit `EVENT`. Ketik ulang `i:` menambah baris baru; pembaca memakai yang terakhir untuk langkah itu.
Rekaman 80 byte tidak berubah.

### 6.4 Parameter awal [S]

Dasar perkiraan arus [T]: stall ± 3 A pada 12 V [D] memberi R ≈ 4 Ω. R_ef sebenarnya **belum diukur**; setelah LR,
tabel ini dihitung ulang. Perkiraan: I_stall ≈ D·V_s/4.

| Uji | Nilai awal | Batas di `b2_config.h` | Alasan |
|---|---|---|---|
| LR | D = 0,05 / 0,10 / 0,15 / 0,20; nyala 2 s (1-3 s); jeda minimal 10 s | 0,25 | 0,15-0,6 A; batas ± 0,75 A, seperempat stall |
| DZ | ramp 0,01 /s naik sampai 0,30, lalu turun ke 0; 1 percobaan per berkas | 0,30 | `Testing-TWSBR` menguji 0,01-0,10; bila macet pada 0,30 arus ± 0,9 A. Ramp penuh memberi data kecepatan-duty |
| NL | D = 0,15 sampai 0,50 langkah 0,05 (8 level); tahan 3 s (1-30 s); perubahan duty diramp 0,5 /s | 0,50 | motor sudah pernah diuji tanpa beban sampai duty 1; mulai dari separuh |
| REV | D = 0,20; tahan 2 s, balik seketika, tahan 2 s, ramp ke 0 | 0,40 | lihat di bawah |

**REV dan arus [T]:** saat dibalik seketika, GGL balik searah dengan tegangan baru, sehingga
I ≈ 2·D·V_s/R. Pada 12,6 V: D = 0,2 → 1,3 A; D = 0,4 → 2,5 A; D = 0,5 → 3,2 A; D ≈ 0,67 → 4,2 A (OCP).
"Duty cycle besar" di proposal tidak boleh berarti mendekati 1. Batas dinaikkan hanya setelah R_ef terukur.

**Deteksi DZ [S]** (dicatat di header): *bergerak* bila |Δn| ≥ 10 hitungan dalam jendela 200 ms
(± 4,4°); *berhenti* bila |Δn| < 2 hitungan dalam 200 ms. V_a dicatat pada kedua kejadian. Data ramp lengkap
tetap ada di `.BIN`, sehingga metode titik potong garis kecepatan-PWM dan kriteria lain dapat dihitung ulang offline.

**Pembatas lain [S]:**

| Kondisi | Tindakan |
|---|---|
| `open` dengan V_s di luar 11,0-12,8 V | tolak |
| V_s < 10,5 V selama 40 siklus (200 ms) | motor mati, tutup berkas, sesi berakhir [D: batas 10,5]. Dengan buck-boost ini bukan proteksi baterai (0.4) |
| V_s > 13,5 V selama 2 siklus | motor mati (hanya penjaga kasar; lonjakan cepat hanya terlihat di osiloskop) |
| LR: |Δn| > 40 hitungan dalam satu langkah | henti (roda tidak tertahan) |
| NL/REV: tidak ada hitungan 500 ms pada |D| ≥ 0,2 (di luar saat pembalikan) | henti (macet atau encoder lepas) |
| arah hitungan berlawanan dengan D lebih dari 50 hitungan (di luar pembalikan) | henti (tanda/kabel salah) |
| langkah melewati durasi maksimumnya | selalu berakhir sendiri, walaupun serial terputus |

**LED GPIO2:** padam = tidak merekam; menyala = merekam; kedip 2 Hz = berkas tertutup benar; kedip 10 Hz = error SD.

**GPIO14 (IN2 motor kanan):** firmware tidak dapat mencegah gerak saat boot/reset. Selama B2 roda terangkat.
Keputusan perangkat keras tetap belum diambil.

## 7. Rencana verifikasi

### Tanpa robot (saya kerjakan)

- `idf.py build` tanpa warning untuk `rectest` dan B2; `static_assert` 80 byte dan offset.
- Skrip MATLAB terpisah `make_synth_twsbr.m` membuat berkas sintetis: header, rekaman dengan celah k yang
  diketahui, kanal B2, dan `.EVT`.
- `read_twsbr_bin.m` diuji terhadapnya: ukuran rekaman, jumlah celah, konversi SI, hitung ulang x dan V_a,
  penggabungan `.EVT`, JSON pendamping (skema pembimbing, dengan `record_layout = rec80_v1`, `cpr_wheel = 827.2`).
- Ekspor ke format paket pembimbing (`twsbr_data.py`, `platform_R2.json`) menunggu paketnya; langkah terpisah di PC.

### Menunggu robot (Rachmat; daftar langkah rinci diserahkan di akhir Langkah 3)

1. `rectest`: SD, header, tanpa celah k, `exec_us`, umur sampel, tanda IMU dan encoder.
2. Hitungan 10 putaran roda, ADC aktif dan nonaktif (errata GPIO36/39). Glitch filter tetap 1 µs:
   jarak tepi minimum ± 120 µs [T] jauh di atas 1 µs, dan 1 µs jauh di atas pulsa errata 80 ns.
3. Skala V_s terhadap multimeter pada beberapa tegangan.
4. Gelombang IN1/IN2 dan tegangan terminal (brake pada D = 0, Pers. 3.3).
5. B2 berurutan: idle → DZ → NL → LR → REV (urutan prosedur Rachmat). Pada LR, resistansi multimeter dan kabel seri ikut masuk R_ef [T]:
   pakai range 10 A atau ukur resistansinya lalu dikurangkan.

## 8. Keputusan yang perlu disetujui

| # | Keputusan | Usulan |
|---|---|---|
| 1 | Buck-boost (0.4): model/modulnya apa? Batas arusnya bisa diatur? Setuju syarat 1-5 dan alarm LiPo? | batas arus 1,5 A untuk LR/DZ/NL bila bisa diatur |
| 2 | "Max 5A" saya tafsirkan sebagai kemampuan maksimum catu. Range dan sekring multimeter? | konfirmasi |
| 3 | Batas VM di osiloskop untuk menghentikan REV | 15 V sementara, setelah rating kapasitor papan dibaca |
| 4 | r = 33,75 mm | **diputuskan [U]:** setengah diameter dulu, uji gelinding menyusul |
| 5 | D = 0 brake, motor mati = coast (0.2) | setuju |
| 6 | Definisi D_k dan V_a (bagian 2); encoder direkam bertanda | setuju |
| 7 | Header teks 4096 byte, bit status, berkas `.EVT` | setuju |
| 8 | Nama berkas B2 | setuju, diteruskan ke pembimbing |
| 9 | Spasi/`x` = henti; pemisah argumen koma/titik dua | setuju |
| 10 | Parameter dan pembatas 6.4, termasuk batas REV 0,40 | setuju |
| 11 | `sdkconfig` lama dihapus dan dibuat ulang dari `sdkconfig.defaults` | izinkan |
| 12 | `CLAUDE.md` belum memuat r sementara dan buck-boost | boleh saya perbarui? |
