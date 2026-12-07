# Task 03: Network-Connected Device (ESP32 + MPU6050 + LED + MQTT)

## What It Does
- Connects ESP32 over Wi-Fi (`Wokwi-GUEST`) and publishes JSON telemetry (`ts_ms`, `tilt_deg`, `led`, `buffered`) via MQTT (`broker.hivemq.com`) to `adwaithworks/esp32/task03/mpu6050`.
- Uses non-blocking `millis()` retry timers for Wi-Fi and MQTT reconnects so the loop never stalls with `delay()`.
- Stores up to 50 readings in a ring buffer while offline and flushes buffered readings automatically once reconnected.

## Evidence & Wiring
- Live MQTT payloads and wiring diagram are included as screenshots in this repository.
- MPU6050: `VCC -> 3V3`, `GND -> GND`, `SDA -> GPIO 21`, `SCL -> GPIO 22`.
- LED (with resistor): `GPIO 18` and `GND`.
