### อุปกรณ์ที่ใช้
- Arduino Mega 2560
- MPU9250 (IMU: Accel + Gyro + Magnetometer)
- GPS Module (NEO-6M หรือคล้ายกัน)
- ESC 50A × 4
- BLDC 2000KV × 4
- RC Receiver + Transmitter


### การต่อสาย (Pinout)
- ESC → ขา PWM: D3, D5, D6, D9
- RC Channels → D22 (Throttle), D23 (Roll), D24 (Pitch), D25 (Yaw)
- GPS → Serial1 (TX1=19, RX1=18)
- IMU (MPU9250) → I2C (SDA=20, SCL=21)


### ไลบรารีที่ต้องติดตั้ง
1. **MadgwickAHRS**
2. **TinyGPS++**
3. **Servo** (มีใน Arduino IDE)


### วิธีใช้งาน
1. เปิด `drone_full.ino` ใน Arduino IDE
2. ติดตั้งไลบรารีที่จำเป็นจาก Library Manager
3. เลือก Board = Arduino Mega 2560
4. อัปโหลดโค้ด
5. เปิด Serial Monitor (115200) เพื่อ Debug


### ฟีเจอร์
- Madgwick filter รวม Gyro+Accel+Magnetometer → ลด yaw drift
- PID ควบคุม Roll, Pitch, Yaw
- RC Input (PWM)
- GPS + Auto Return-to-Home (RTH)


---


## 🖼️ wiring_diagram.png
```
[Arduino Mega 2560]
|-- I2C SDA/SCL → MPU9250
|-- Serial1 (TX/RX) → GPS
|-- PWM D3,D5,D6,D9 → ESC → BLDC Motors
|-- D22,D23,D24,D25 → RC Receiver Channels
```


---
