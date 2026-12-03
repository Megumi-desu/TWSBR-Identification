# Panduan uji di robot: rectest lalu B2

Dibuat 3 Desember 2026. **Belum ada satu pun langkah di sini yang pernah dijalankan di robot.**
Kriteria bertanda **(usulan)** adalah angka saran saya, bukan dari proposal.

## 0. Sebelum mulai

### Yang harus diketahui lebih dulu

| Hal | Dipakai di | Status |
|---|---|---|
| Range arus multimeter dan sekringnya | uji 3 dan 4 | belum dikonfirmasi |
| Model buck-boost, rating, batas arusnya | uji 5 (REV) | belum dicatat |
| Rating tegangan kapasitor di papan driver | batas VM uji 5 | belum dibaca |

### Aturan henti (berlaku di semua uji)

- **Spasi** atau **x** (tanpa Enter) menghentikan motor. Siapkan juga saklar catu motor dalam jangkauan tangan.
- Matikan catu motor segera bila: ada bau atau asap, motor atau driver terlalu panas untuk disentuh,
  roda tetap berputar setelah spasi, arus melebihi perkiraan jauh, atau robot bergeser dari penyangga.
- Roda **terangkat dan tidak menyentuh apa pun**. Motor diuji satu per satu.
- GPIO14 (BIN2) dapat menggerakkan motor kanan saat boot/reset. **Saat flash dan reset, catu motor OFF.**
  Nyalakan setelah teks bantuan B2 muncul.
- LED: menyala = merekam; kedip lambat = berkas tertutup benar; kedip cepat = error SD atau gagal start.

### Build dan flash

Di PowerShell, dari folder proyek:

```powershell
. "C:\Espressif\tools\Microsoft.v6.0.2.PowerShell_profile.ps1"
```

Ganti `COMx` dengan port ESP32 Anda. Keluar dari monitor: `Ctrl+]`.

```powershell
idf.py -p COMx flash monitor
```

Aplikasi dipilih di `components/twsbr_platform/include/twsbr_config.h`, baris `#define TWSBR_APP`
(`TWSBR_APP_RECTEST` atau `TWSBR_APP_B2`).

Kartu microSD harus sudah berformat FAT32. Firmware tidak pernah memformat dan tidak menimpa berkas.

## 1. Uji fondasi (`rectest`), motor tidak pernah digerakkan

Pilih `TWSBR_APP_RECTEST`, flash. Robot diam saat kalibrasi giroskop. Perekaman 60 detik mulai otomatis
(`TEST_OFF_T05_rNN`). Selama merekam:

1. Putar roda kiri **tepat 10 putaran ke arah maju** dengan tangan (beri tanda pada roda), catat `nL`.
2. Sama untuk roda kanan, catat `nR`.
3. Condongkan badan ke depan sekitar 10-20 derajat, lalu kembalikan.

| Yang diamati | Lulus bila |
|---|---|
| `nL`, `nR` setelah 10 putaran | positif, sekitar 8272 (827,2 x 10); selisih ≤ 20 hitungan **(usulan)** |
| `phi` saat condong ke depan | positif |
| baris penutup | `closed`, `dropped=0`, `imu_err=0`, `overruns=0` |
| `vs` | cocok dengan multimeter di VM (diperiksa lebih teliti di uji 2) |
| di MATLAB | tanpa peringatan; `max(data.exec)` jauh di bawah 5 ms (< 2 ms **usulan**); `data.imu_age` < 5 ms |

Ini juga pemeriksaan errata GPIO36/39 (encoder kanan) dengan ADC aktif. Bila `nR` meleset sedangkan `nL`
benar, **berhenti dan laporkan**; jangan ubah glitch filter dulu.

## 2. Persiapan B2 dan uji idle

Pilih `TWSBR_APP_B2`, flash (catu motor OFF), lalu nyalakan catu lab pada 12,0 V.

Batas arus catu lab **(usulan)**: mulai 0,5 A (idle, deadzone), lalu 1,0 A (tanpa beban) dan 1,2 A
(rotor terkunci). Bila catu masuk batas arus, tegangannya turun; di bawah 10,5 V sesi berakhir dan perlu
tekan EN.

Pembacaan idle, ulangi pada tiga tegangan (misalnya 11,2 / 12,0 / 12,6 V; `open` menolak di luar 11,0-12,8 V):

```text
sel:L,FWD,DZ
supply:lab
open
v:12.00
i:0.045
close
```

- `v:` = tegangan **multimeter di titik VM** (lebih baik daripada display catu). Layar menampilkan selisih ADC.
- `i:` = I_idle. Catat di buku dari alat mana angkanya (display catu = arus suplai, bukan arus jangkar).

| Yang diamati | Lulus bila |
|---|---|
| motor | diam, tidak berdengung |
| ADC - referensi | |selisih| ≤ 0,10 V di ketiga titik **(usulan)**. Bila lebih, laporkan ketiga pasang angkanya; skala 11,51 baru dikalibrasi di satu titik |

## 3. Deadzone (DZ)

Tidak perlu multimeter. Satu `go` = satu percobaan (ramp naik sampai 0,30 lalu turun, ± 61 s), berkas
menutup sendiri. **5 ulangan per roda per arah = 20 berkas.**

```text
sel:L,FWD,DZ
supply:lab
open
go
```

Ulangi `open`, `go` sampai 5 berkas, lalu ganti `sel:L,BWD,DZ`, `sel:R,FWD,DZ`, `sel:R,BWD,DZ`.

| Yang diamati | Lulus bila |
|---|---|
| arah roda | sesuai `FWD`/`BWD`. Bila terbalik: spasi, **berhenti, laporkan** |
| kejadian | ada `dz_move` dan `dz_stop` (nilai `va` = tegangan ambang) |
| ulangan | nilai `va` konsisten; sebaran > 20 % dari rata-rata perlu dilihat ulang **(usulan)** |
| `dz_no_motion` | roda macet atau deadzone > 0,30: berhenti, laporkan |

Kriteria deteksi: bergerak bila ≥ 10 hitungan per 200 ms; berhenti bila < 2 hitungan per 200 ms.

## 4. Tanpa beban (NL)

Multimeter **seri pada salah satu kabel motor** yang diuji (arus jangkar rata-rata, proposal 3.4.4).
Pasang saat catu motor OFF. Daftar level: 0,15 0,20 0,25 0,30 0,35 0,40 0,45 0,50.

```text
sel:L,FWD,NL
supply:lab
hold:5
open
go
i:0.152
go
```

Ketik `go`, baca multimeter menjelang akhir tahan, ketik `i:<A>`, lalu `go` lagi. Setelah 8 level: `close`.
**3 ulangan per roda per arah = 12 berkas** (jumlah ulangan adalah saran, proposal tidak menyebut).

- Level tambahan: `go:0.18` (maksimum 0,50).
- Bila suatu level berada di bawah deadzone hasil uji 3 dan langkah dibatalkan (`no encoder counts`),
  pakai `go:<duty>` yang lebih tinggi.
- `ilim` bawaan 1,0 A: arus yang diketik ≥ ilim menghentikan langkah dan memblokir duty itu ke atas
  sampai berkas ditutup.

| Yang diamati | Lulus bila |
|---|---|
| `hold_end value` | kecepatan roda [rad/s], tanda sesuai arah, naik bersama duty |
| kewajaran | duty 0,5 kira-kira di bawah 29 rad/s (setengah dari 57,6 rad/s tanpa beban 12 V; perkiraan kasar) |
| arus | kecil dan stabil. Lonjakan atau mendatar tidak wajar: berhenti, laporkan |
| penutup | `dropped=0` |

## 5. Rotor terkunci (LR)

Roda dikunci dengan **penjepit atau penahan**, bukan tangan. Multimeter tetap seri. Level 0,05 0,10 0,15 0,20
(perkiraan 0,15-0,6 A pada 12 V, dengan R ± 4 Ω yang **belum diukur**). Tahan 2 s (`hold:1` sampai `hold:3`),
jeda wajib 10 s.

```text
sel:L,FWD,LR
supply:lab
ilim:1.0
open
go
i:0.15
```

`go` berikutnya setelah jeda. Setelah 4 level: `close`. Ulangan: 3 per roda per arah **(usulan)**.
Beri jeda lebih lama bila motor terasa hangat.

| Yang diamati | Lulus bila |
|---|---|
| `step_end va` dan arus | naik kira-kira linear (Pers. 3.15) |
| `wheel moved` | penahan kurang kuat: perbaiki, ulangi (berkas itu tidak dipakai) |
| arus > 1 A pada duty ≤ 0,20 | spasi, berhenti, laporkan |

Catat resistansi multimeter pada range yang dipakai beserta kabelnya: nilai itu ikut masuk R_ef dan harus
dikurangkan [teori].

## 6. Pembalikan arah (REV) dan pemeriksaan terminal

**Jangan dimulai** sebelum: model/rating buck-boost dicatat, rating kapasitor papan dibaca, alarm LiPo
(≥ 3,5 V/sel) terpasang di konektor balance, osiloskop terpasang di VM. ADC firmware hanya melihat keluaran
buck-boost, jadi batas 10,5 V **bukan** proteksi baterai.

Naikkan bertahap; setelah tiap langkah baca puncak VM (mode single/peak):

```text
sel:L,FWD,REV
supply:bb
open
go:0.10
go:0.15
go:0.20
```

Lanjutkan 0,25, 0,30, 0,35, 0,40 hanya bila puncak VM masih aman. **Berhenti bila puncak VM ≥ 15 V**
(batas sementara, turunkan bila rating kapasitor mengharuskan). Firmware memutus pada > 13,5 V selama
10 ms, tetapi lonjakan singkat hanya terlihat di osiloskop. Perkiraan arus saat balik: 0,2 → 1,3 A;
0,4 → 2,5 A.

### Tegangan terminal terhadap D·V_s (Pers. 3.3)

Gunakan uji NL dengan tahan panjang: `hold:30`, `open`, `go:0.20` (lalu 0,30, 0,40, 0,50).

- **Jepit ground probe jangan ke terminal motor** (kedua terminal digerakkan driver). Pakai dua probe dengan
  ground di GND, lalu math CH1 − CH2.
- Bandingkan rata-rata CH1 − CH2 dengan `va` pada `hold_end`. Magnitudo yang dibandingkan; tanda terhadap
  arah robot bergantung pada `SIGN_MOTOR_x`.
- Sekalian periksa: PWM 20 kHz dan fase brake (kedua keluaran rendah).

## 7. Setelah pengujian

Salin `.BIN` dan `.EVT` ke PC (jangan ganti nama), lalu di MATLAB:

```matlab
addpath('D:\Kuliah\SKRIPSI RAHMAT\TWSBR\MATLAB')
[data, hdr, ev, meta] = read_twsbr_bin("B2_L_FWD_DZ_r01.BIN", date="2026-12-05", operator="Rachmat");
```

Berkas `.json` dibuat di sebelah `.BIN`. `meta.quality.used_for = "excluded"` berarti ada celah k, batas aman,
atau error encoder. Bila satu nilai arus diketik ulang, pakai baris `current` terakhir untuk langkah itu.

Yang perlu dikirim balik bila ada masalah: salinan teks monitor, `.BIN`, `.EVT`, dan nomor langkah di panduan ini.
