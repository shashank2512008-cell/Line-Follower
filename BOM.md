# Bill of Materials (BOM), Pinout & Stall-Current Check

| Component | Exact Part | Key Spec / Notes |
| :--- | :--- | :--- |
| **MCU** | Arduino Nano (ATmega328P) | 5V logic, `A0–A4` 10-bit ADC, `D9/D10` hardware PWM |
| **Motor Driver** | TB6612FNG Breakout | Dual H-bridge, `1.2 A` continuous / `3.2 A` peak per channel (no L298N) |
| **Motors (x2)** | 300 RPM 6V DC Gearmotors | `~1.0–1.6 A` stall each; paired with `65 mm` wheels (`1.02 m/s` max) |
| **5-IR Array** | [SmartElex 5-Channel Analog Tracker Sensor](https://robu.in/product/smartelex-tracker-sensor/) | 5 true analog outputs (`15 mm` pitch; avoid `74HC14D` digital 0/1 boards) |
| **Battery** | 2S LiPo (`7.4 V`, `1000–1500 mAh`, `20C+`) | Keyed XT30 connector (`20 A+` max discharge) |
| **Buck Converter** | MP1584EN (`5 V, 3 A`) | Steps `7.4 V` down to regulated `5 V` for Nano + IR bar |
| **Protection** | SPST Switch (`>= 5 A`), `4 A` Fuse, `470 uF` Cap | Fuse on `VBAT+`; `470 uF` cap across `VM–GND` at TB6612FNG |

## Pin-to-Pin Wiring Map
- **IR Array -> Nano ADC:** `OUT1..OUT5` -> `A0, A1, A2, A3, A4`
- **Nano -> TB6612FNG:** `D9 (PWM)` -> `PWMA`, `D4` -> `AIN1`, `D5` -> `AIN2`, `D6` -> `STBY`, `D7` -> `BIN1`, `D8` -> `BIN2`, `D10 (PWM)` -> `PWMB`
- **Power Rails:** `2S LiPo (+)` -> `4A Fuse` -> `Switch` -> `+7.4V VMOT` (`TB6612 VM`, `470 uF +`, `Buck VIN`); `Buck VOUT (+5V)` -> `Nano 5V`, `TB6612 VCC`, `IR VCC`
- **Common GND:** `LiPo (-)`, `470 uF (-)`, `Buck GND`, `IR GND`, `Nano GND`, and `TB6612 GND` tied to one Common GND Bus

## Stall-Current Check
- Worst-case stall: `2 x 1.6 A` (motors) + `0.2 A` (Nano + IR LEDs) = **`3.4 A` total**.
- Protected by a **`4 A` inline fuse**; within the TB6612FNG's **`3.2 A` peak per channel** and 2S LiPo's **`20 A+`** rating.
