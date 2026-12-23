# CarSpek — Donanımdan Bağımsız Otonom ADAS Çekirdeği

**CarSpek**, 1. aşaması ekip projesi olarak (`ADAS-Kontrol-Motoru`) tamamlanan Web SIL karar motorunun, **2. aşama (ROS 2 Jazzy + Gazebo Harmonic 3B Fizik Simülasyonu)** ve **3. aşama (Gerçek Donanım / CAN-Bus / HIL)** için ayrılmış sade, modüler ve donanımdan bağımsız C++17 geliştirme deposudur.

## Mevcut Çekirdek Bileşenler

- `include/VehicleInterfaces.hpp` — HAL/SAL soyutlama katmanı (`TelemetryData`, `ActuatorCommand`, `ISensorSource`, `IActuatorSink`, `IVehiclePlatform`)
- `include/PIDController.hpp` — Anti-windup korumalı kapalı çevrim PID kontrolcü
- `include/AdasController.hpp` / `src/AdasController.cpp` — Saf C++17 karar çekirdeği (AEB + Histerezis + Override, PID-ACC, Cut-In & Takip Süresi, Öngörülü Süspansiyon, TSR, Sinyal Kontrollü LDW)
- `include/Logger.hpp` / `src/Logger.cpp` — Thread-safe Singleton kayıt sistemi
- `tests/test_adas_controller.cpp` — 22 maddelik bağımsız C++17 birim test paketi (`CTest`)
- `ros2_ws/src/` — Gelecek `carspek_ros2_bridge` ROS 2 paketi alanı

## Derleme ve Birim Testleri

```bash
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

## Yol Haritası

### Faz 2 — ROS 2 Jazzy + Gazebo Harmonic (3B Fizik Simülasyonu)
- **Yanal Kontrol / LKA:** Pure Pursuit veya Stanley algoritması ile direksiyon açısı kontrolü (SAE Seviye 2 hedefi)
- **Kalman Filtresi (1B / EKF):** 3B radar/LiDAR gürültüsünü filtreleme
- **`Ros2VehicleBridge`:** `IVehiclePlatform` arayüzünü ROS 2 topic/publisher/subscriber yapısına bağlama
- **OpenCV Algılama:** Kamera görüntüsünden şerit ve hız tabelası tespiti
- **Telemetri Analizi:** ROS 2 Bag / CSV kayıtlarından hız, TTC ve duruş mesafesi grafikleri

### Faz 3 — Gerçek Donanım & Araç Entegrasyonu (HIL)
- Linux `SocketCAN` / mikrodenetleyici üzerinden gerçek sensör ve aktüatör haberleşmesi
- 1:10 ölçekli mobil test platformunda gerçek zamanlı doğrulama