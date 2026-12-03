# Tugas: rekaman tanpa pengendali B0 (derau statis) dan B1 (uji jatuh), proposal 3.4.6

Aturan tetap ada di `CLAUDE.md`. Dokumen ini hanya berisi tugasnya.

## Cara kerja

1. Baca dulu: proposal Subbab 3.3 (urutan rekaman, 3.3.4 filter sudut), 3.4.6, Tabel 3.9, aturan DLPF di
   Subbab 3.7, dan U6 di Tabel 3.12; catatan pembimbing (tabel kode rekaman B0 dan B1);
   `docs/rancangan_tahap1.md`, `docs/uji_b2.md`, serta kode di `main/` dan `components/`.
2. Berikan **rencana** dan daftar pertanyaan, lalu **tunggu persetujuan saya** sebelum menulis kode.
3. Jangan flash dan jangan menggerakkan motor tanpa persetujuan saya.
4. Jangan menambah fitur di luar daftar ini. Saran ditulis terpisah.

## Keputusan yang sudah diambil

- Hanya **Ts = 5 ms** sekarang. Ts 1, 10, 20 ms tidak dikerjakan dan tidak diuji. Cukup jangan menambah
  hal yang membuat Ts makin sulit diganti nanti.
- τ filter ditetapkan lewat **uji singkat + analisis MATLAB** (lihat bagian B), lalu dibekukan.
- B1 memakai **baterai + buck-boost 12 V** (konfigurasi pengambilan data), dan **tali pengaman sudah ada**.
- B1: **10 kali jatuh ke depan dan 10 kali ke belakang** (20 berkas). Kalimat proposal ambigu; catatan
  pembimbing menyebut 10x ke depan dan 10x ke belakang.
- V_a memakai V_s nominal 12,00 V. Kanal `vs` tetap nilai ADC.

## A. Pengaturan DLPF (tetapkan sebelum B0)

- Aturan 3.7: DLPF aktif dengan bandwidth terbesar yang masih di bawah Nyquist 1/(2 Ts).
- Untuk Ts = 5 ms (Nyquist 100 Hz), firmware sekarang memakai `DLPF_CFG = 2` (accel 94 Hz, gyro 98 Hz).
  Verifikasi terhadap register map MPU6050 dan baca balik register dari chip.
- Catat di header: `dlpf_cfg`, bandwidth, dan delay accel/gyro menurut register map (bedakan fakta dokumen
  dari asumsi). Delay yang melebihi Ts/2 relevan untuk analisis 3.7; cukup dicatat, jangan dikompensasi
  di firmware.
- Tabulasikan (dokumen saja) nilai CFG yang memenuhi aturan untuk Ts 1, 10, 20 ms.

## B. τ filter komplementer

- Sekarang `CF_TAU_S = 0.5` s, sementara.
- Data yang dibutuhkan: rekaman B0 (diam) dan satu atau beberapa rekaman pendek dengan badan digerakkan
  tangan (miring, juga maju-mundur sehingga ada percepatan translasi), motor tidak digerakkan.
  Rekaman uji ini diberi nama berawalan `TEST_`.
- Skrip MATLAB (di `TWSBR\MATLAB\`): hitung ulang φ̂ dari akselerometer dan giroskop mentah menurut
  (3.6)-(3.7) untuk beberapa τ. Pertama pastikan hasil untuk τ yang dipakai firmware sama dengan φ̂ yang
  direkam.
- Sebelum mengolah, **usulkan kriteria pemilihan τ** (derau saat diam, drift, galat saat ada percepatan)
  dan sebutkan acuan sudut apa yang dipakai. Bila data tidak cukup untuk memutuskan, katakan.
- τ terpilih saya setujui dulu, baru dimasukkan ke `twsbr_config.h`, **sebelum B1** (batas aman B1 memakai φ̂).

## C. B0: derau statis

- Robot ditopang tegak dan tidak disentuh. Kedua motor **D = 0 dalam keadaan brake (slow decay)**,
  bukan coast. Periksa kode: `drive = false` berarti coast.
- Durasi minimal 60 s (usul durasi dan jumlah ulangan, tandai sebagai usulan).
- Nama berkas: `B0_OFF_T05_rNN`.
- Analisis MATLAB: varians tiap kanal (nilai awal Λ pada (2.29), terutama x, φ̂, ω_y), bias giroskop dan
  pergeserannya selama rekaman, derau φ̂, proporsi sampel IMU berulang, celah k, waktu eksekusi maksimum.
- Varians x kemungkinan nol atau hanya kuantisasi encoder. Laporkan apa adanya dan usulkan penanganan
  untuk Λ; jangan mengarang nilai.

## D. B1: uji jatuh

- Robot di lantai, ditahan tangan pada sudut kecil dari tegak, dilepas dengan **D = 0 (brake)**.
  Driver harus bercatu agar brake bekerja.
- Merekam sejak sebelum dilepas sampai |φ̂| mencapai batas aman 15 derajat (batas |x| 0,5 m dan batas
  catu 10,5 V tetap berlaku). Setelah itu berkas ditutup dan motor kembali ke keadaan aman.
- Nama berkas: `B1_OFF_T05_rNN`. Arah jatuh (FWD/BWD) dicatat di header dan `.EVT`.
- Usulkan:
  - syarat siap (rentang sudut awal, robot cukup diam) dan penanda kapan boleh dilepas;
  - cara memulai tanpa kabel USB mengganggu jatuhnya robot. Jangan memakai pin baru tanpa bertanya.
    Tanyakan bagaimana ESP32 dicatu bila USB dicabut;
  - urutan aman terkait GPIO14 (BIN2) yang dapat menggerakkan motor saat boot/reset.
- Analisis MATLAB: deteksi saat dilepas, periksa kelengkapan 10 + 10, bandingkan respons bebas model
  (masukan nol, keadaan awal ditaksir) dengan data, dan taksir kutub tak stabil. Pembanding sementara:
  `MATLAB\model_awal.m`, p = 8,04 rad/s (**sementara**, karena arus motor belum diukur dengan benar).
  B1 tidak dipakai untuk estimasi.
- Perhatikan bahwa φ0 (titik seimbang) belum dikalibrasi. Jelaskan pengaruhnya pada analisis B1.

## E. Prosedur uji

Tulis `docs/uji_b0_b1.md`: langkah di robot, perintah serial, kriteria lulus (tandai yang usulan), cek VM
dengan multimeter sebelum dan sesudah sesi, alarm LiPo di konektor balance, posisi tali pengaman, dan
catatan permukaan lantai.

## Selesai bila

- `idf.py build` berhasil tanpa warning baru; format rekaman 80 byte tidak berubah.
- Skrip MATLAB berjalan pada data sintetis atau data `TEST_` yang sudah ada.
- Aplikasi B2 dan rectest tetap bisa di-build.
- Laporan menyebut apa yang sudah diverifikasi dan apa yang belum diuji di robot.
