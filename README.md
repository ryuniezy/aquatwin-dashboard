# AquaTwin

**Prototipe Pemantauan Kekeruhan dan Otomatisasi Pergantian Air pada Kolam Lele**

AquaTwin memantau kekeruhan air kolam lele. Bila kekeruhan melewati ambang, ESP32 menjalankan pergantian air otomatis: pompa buang mengeluarkan sebagian air kolam, lalu pompa isi menambahkan air bersih dari tandon. Dashboard web menampilkan kekeruhan, status pompa, estimasi level air, dan model 3D kolam (digital twin) yang bergerak mengikuti data perangkat.

Proyek mata kuliah ASDA 2026, IPB University.

## Komponen sistem

| Bagian | Isi |
|---|---|
| Perangkat | ESP32 (PlatformIO, framework Arduino), disimulasikan di Wokwi for VS Code. Sensor kekeruhan disimulasikan dengan potensiometer. |
| Komunikasi | MQTT melalui broker publik EMQX |
| Dashboard | Satu file HTML (`src/dashboard.html`): grafik, kontrol pompa, prediksi twin, panel 3D Three.js |
| Model 3D | Rancangan AutoCAD (`cad/ASDA_AQUATWIN.dwg`), diubah menjadi STL per bagian di `model3d/` |

## Struktur folder

```
src/main.cpp           firmware ESP32 (state machine, model twin, MQTT)
src/dashboard.html     dashboard web + digital twin 3D
diagram.json           rangkaian Wokwi
wokwi.toml             konfigurasi simulator Wokwi
platformio.ini         konfigurasi PlatformIO dan pustaka
cad/                   rancangan AutoCAD (DWG) dan hasil ekspor DXF
model3d/               STL per bagian + model.json (dibaca dashboard)
tools/dxf_ke_stl.py    pengubah DXF -> STL per bagian
index.html             halaman awal GitHub Pages (diarahkan ke dashboard)
```

## Cara menjalankan

1. Buka folder ini di VS Code dengan ekstensi PlatformIO dan Wokwi Simulator.
2. Build firmware: PlatformIO **Build** (hasilnya `.pio/build/esp32dev/firmware.bin`).
3. Jalankan simulator: `Ctrl+Shift+P` → **Wokwi: Start Simulator**.
4. Buka dashboard: klik kanan `src/dashboard.html` → **Open with Live Server**.

Bila dashboard tidak menerima data selama 8 detik, dashboard masuk **mode demo** (data simulasi di browser) dan memberi label "demo" pada data serta file CSV.

Dashboard yang dibuka dari komputer sendiri (Live Server/localhost) bisa mengontrol perangkat. Dashboard yang dibuka dari GitHub Pages hanya untuk memantau. Tambahkan `#kontrol` di akhir alamat untuk mengaktifkan kontrol.

## MQTT

| Hal | Nilai |
|---|---|
| Broker (ESP32) | `44.232.241.40:1883` (IP broker.emqx.io, karena DNS Wokwi gagal me-resolve nama broker) |
| Broker (dashboard) | `wss://broker.emqx.io:8084/mqtt` |
| Topik data | `aquatwin/aquatwin-annisa-01/state` |
| Topik status | `aquatwin/aquatwin-annisa-01/status` (`online` / `offline` lewat LWT) |
| Topik perintah | `aquatwin/aquatwin-annisa-01/cmd` |

Perintah berupa JSON dengan `id` dan `cmd`; perangkat membalas lewat field `ack` dan `ackMsg` pada topik data.

| `cmd` | Contoh |
|---|---|
| `mode` | `{"id":1,"cmd":"mode","value":"manual"}` |
| `pump` | `{"id":2,"cmd":"pump","target":"buang","state":true}` (hanya mode MANUAL) |
| `start` / `stop` | `{"id":3,"cmd":"start"}` |
| `calibrate` | `{"id":4,"cmd":"calibrate","level":100}` |

## Logika otomatis (mode AUTO)

PANTAU → BUANG (10 dtk) → ISI (10 dtk) → COOLDOWN (30 dtk) → PANTAU.

- Ambang kekeruhan 80 %, rata-rata bergerak 5 sampel.
- Kedua pompa tidak pernah menyala bersamaan.
- Maksimal 3 siklus per jam.
- Model twin di ESP32 mengestimasi level air dari lama pompa menyala × debit (tangki 20 L, debit 2 L/menit). Pompa buang berhenti bila estimasi level ≤ 30 %, pompa isi berhenti bila level 100 %.
- Prediksi kekeruhan setelah siklus memakai model pencampuran `K_sesudah = (1 − f)·K_sebelum + f·K_air_bersih`, lalu dibandingkan dengan pembacaan sensor setelah cooldown (dashboard menampilkan MAE).

Parameter di atas masih nilai simulasi dan perlu dikalibrasi dengan tangki fisik.

## Memperbarui model 3D

Model AquaTwin di AutoCAD tersusun dari 3DFACE, jadi diekspor lewat DXF:

1. Di AutoCAD buka `cad/ASDA_AQUATWIN.dwg`, jalankan `DXFOUT`, simpan sebagai `cad/ASDA_AQUATWIN.dxf`.
2. Di terminal: `python tools/dxf_ke_stl.py cad/ASDA_AQUATWIN.dxf model3d`
3. Muat ulang dashboard.

Bagian dipisah menurut layer, warna, dan posisi. Komponen dengan layer/warna baru tetap tampil sebagai bagian diam.
