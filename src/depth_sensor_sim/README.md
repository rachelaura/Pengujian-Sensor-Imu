# Depth sensor DDS simulation

Package ini menjalankan komunikasi satu arah dari sensor kedalaman sintetis
ke GCS pada topic `/depth/data`. Node benchmark hanya menerima salinan pesan
untuk menghitung performa; tidak ada komunikasi balik.

## Build

Jalankan dari `~/ros2_ws`:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select depth_sensor_sim
source install/setup.bash
```

Jalankan ketiga perintah berikut di tiga terminal berbeda. Source ROS dan
workspace pada setiap terminal. Jalankan subscriber dan benchmark lebih dulu;
publisher menunggu sampai kedua subscriber dengan QoS yang cocok terhubung.

## BEST_EFFORT

Terminal 1:

```bash
ros2 run depth_sensor_sim gcs_subscriber_node --ros-args \
  -p reliability:=BEST_EFFORT
```

Terminal 2:

```bash
ros2 run depth_sensor_sim depth_benchmark_node --ros-args \
  -p reliability:=BEST_EFFORT
```

Terminal 3:

```bash
ros2 run depth_sensor_sim depth_sensor_node --ros-args \
  -p reliability:=BEST_EFFORT
```

## RELIABLE

Ulangi pengujian dengan `RELIABLE` pada ketiga node:

```bash
ros2 run depth_sensor_sim gcs_subscriber_node --ros-args \
  -p reliability:=RELIABLE
ros2 run depth_sensor_sim depth_benchmark_node --ros-args \
  -p reliability:=RELIABLE
ros2 run depth_sensor_sim depth_sensor_node --ros-args \
  -p reliability:=RELIABLE
```

Perintah di atas tetap dijalankan di tiga terminal berbeda dengan subscriber
dan benchmark lebih dulu. Secara default sensor mengirim 1.000 pesan pada
10 Hz, sehingga satu pengujian berlangsung sekitar 100 detik. Publisher
berhenti setelah seluruh pesan dikirim; benchmark menunggu dua detik tanpa
pesan, menulis hasil, lalu berhenti. Node GCS juga berhenti setelah dua detik
tanpa pesan. Jika publisher tidak mulai mengirim, subscriber dan benchmark
berhenti dengan pesan timeout.

## QoS dan format pesan

Semua node menggunakan `KEEP_LAST`, depth `5`, dan `VOLATILE`. Parameter
`reliability` harus sama pada ketiga node (`BEST_EFFORT` atau `RELIABLE`).
Payload `std_msgs/msg/String` berbentuk `sequence,sent_monotonic_ns,depth_m`.
Timestamp monotonic mengukur latency antar proses pada host yang sama.

Benchmark menulis satu CSV per pengujian ke
`~/ros2_ws/benchmark_results/`. Kolom hasil mencakup:

- **Loss Rate**: pesan berurutan yang tidak diterima dibagi jumlah pesan yang
  diharapkan, dalam persen.
- **Average Latency**: rata-rata selisih timestamp pengiriman dan penerimaan,
  dalam milidetik.
- **Communication Rate**: pesan unik yang diterima per detik selama rentang
  pesan pertama hingga terakhir.
- **Throughput**: byte payload UTF-8 yang diterima per detik; overhead DDS
  tidak termasuk.
- **Bandwidth**: throughput payload dikonversi ke kilobit per detik.
- **Jitter**: rata-rata perubahan absolut latency antara dua pesan berurutan.

Publisher dan subscriber mencetak setiap sampel (sequence, kedalaman, dan
latency penerimaan) secara langsung. Benchmark menampilkan ringkasan progres
secara periodik, lalu mencetak laporan akhir berformat terminal dan menyimpan
metrik yang sama ke CSV.

Parameter default juga dapat diubah lewat ROS parameters. Publisher memakai
`frequency_hz` dan `total_messages`; benchmark memakai `expected_messages`,
`idle_timeout_sec`, `test_timeout_sec`, `report_interval_sec`, dan
`csv_directory`. Jika jumlah pesan publisher diubah, samakan
`expected_messages` pada benchmark.
