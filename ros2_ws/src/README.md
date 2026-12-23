# CarSpek ROS 2 Köprü Alanı

Bu dizin, 2. aşamada eklenecek `carspek_ros2_bridge` ROS 2 (Jazzy) paketini barındırmak için hazırlanmıştır.

Planlanan yapı:
- `carspek_ros2_bridge` düğümü (`rclcpp`)
- `IVehiclePlatform` arayüzünü uygulayan `Ros2VehicleBridge` adaptörü
- Gazebo Harmonic 3B fizik simülasyonu ile sensör (`TelemetryData`) ve aktüatör (`ActuatorCommand`) topic bağlantıları