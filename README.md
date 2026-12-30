# ESP32-C6 Variometer: Barometer + IMU Kalman Filter

A handheld **variometer**: an instrument that shows how fast you are climbing or sinking. A **3-state Kalman filter** fuses a barometer with the world-frame vertical acceleration from an IMU. The result is a vertical-speed reading that is both **quiet** and **lag-free**, drawn on a 1.9" display and logged to a microSD card for analysis in Python.

The project builds on my [ESP32-C6 AHRS](https://github.com/OrhanErtugrul/esp32c6-ahrs): the same board, the same 10-DOF module and the same Madgwick attitude filter, used here to find which way is "up".

![Variometer showing vertical speed, altitude and a 10-second history](docs/device.jpg)

## Highlights

- **133× less noise than the raw barometer.** At rest, the Kalman vertical speed has a standard deviation of **0.066 m/s**. Differentiating the raw barometer gives **8.74 m/s** of noise (measured on the same log).
- **No lag.** A simple exponential filter hides the noise but reacts late and understates the peak (+0.85 m/s instead of +1.6 m/s on the same lift). The Kalman filter reacts at once, because the accelerometer sees the motion before the barometer does.
- **Accelerometer bias is estimated online.** The filter state is `[altitude, velocity, accel bias]`, so a slowly drifting accelerometer offset does not integrate into a velocity error.
- **Library-free BMP180 driver.** The datasheet's integer compensation is implemented directly and checked against the datasheet's worked example (T = 15.0 °C, p = 69964 Pa). A non-blocking state machine reads the sensor without stalling the 200 Hz loop.
- **FreeRTOS.** A sensor task (priority 5, 200 Hz) runs the IMU, the attitude filter and the Kalman filter. The display (~25 FPS) and the SD-card writer run in `loop()`. Samples reach the writer through a FreeRTOS queue.
- **Flight logging + analysis.** Each recording goes to a new CSV file on the microSD card. `tools/vario_analysis.py` plots it and prints the noise figures quoted above.

## Hardware

| Part | Notes |
|---|---|
| Waveshare ESP32-C6-Touch-LCD-1.9 | ESP32-C6 (RISC-V, 160 MHz), ST7789 170×320 SPI LCD, microSD (TF) slot |
| 10-DOF IMU module (GY-87 style) | MPU6050 accel+gyro `0x68`, BMP180 barometer `0x77` |
| microSD card | FAT32 |

**Wiring (I²C):** module VCC → 3V3, GND → GND, SDA → **GPIO18**, SCL → **GPIO8**.

**SPI:** the LCD and the microSD card share one bus: MOSI 4, SCLK 5. They have separate chip selects: LCD CS 7, SD CS 20. SD MISO is GPIO19. The LCD backlight (GPIO15) is **active-low**.

## Architecture

```mermaid
flowchart LR
  subgraph I2C["I²C @ 400 kHz"]
    MPU["MPU6050<br/>accel ±8 g · gyro ±1000 °/s"]
    BMP["BMP180<br/>OSS 3 · ~28 Hz"]
  end
  subgraph Sensor_Task["sensorTask · priority 5 · 200 Hz"]
    MADG["Madgwick 6-DOF<br/>which way is up"]
    AZ["World-frame<br/>vertical accel"]
    KF["Kalman filter<br/>h · v · bias"]
  end
  subgraph Loop["loop() · ~25 FPS"]
    UI["Display"]
    LOG["CSV writer"]
  end
  MPU --> MADG --> AZ -->|"predict · 200 Hz"| KF
  BMP -->|"update · ~28 Hz"| KF
  KF -- "shared state<br/>(critical section)" --> UI
  KF -- "FreeRTOS queue" --> LOG --> SD["microSD"]
  UI --> LCD["ST7789"]
```

## Why a Kalman filter?

The BMP180 measures pressure in steps of 1 Pa, about **8.5 cm** of altitude. At rest its altitude reading has a standard deviation of **0.38 m** (183 samples, 37 Hz).

That is fine for altitude. But a variometer shows **vertical speed**, the derivative of altitude. Taking the difference of two noisy samples and multiplying by the sample rate turns 0.38 m of noise into roughly **±10–20 m/s** of fake vertical speed. A board lying on the desk would claim to be climbing like an airliner.

Smoothing the altitude first helps with the noise but adds lag. The accelerometer has the opposite problem: it reacts instantly, but integrating it twice drifts within seconds. The Kalman filter uses each sensor for what it is good at.

### The model

State `x = [h, v, b]`: altitude (m), vertical speed (m/s), accelerometer bias (m/s²).

**Predict (200 Hz).** The input is the vertical acceleration `a`, measured in the world frame:

```
u  = a − b
h ← h + v·dt + ½·u·dt²
v ← v + u·dt
b ← b
```

**Update (~28 Hz).** The measurement is the barometric altitude, with σ = 0.40 m.

To get `a`, the Madgwick quaternion gives the "up" direction in the sensor frame. The accelerometer vector is projected onto it, and 1 g is subtracted. This works at any tilt, so the board does not have to be held level.

| Parameter | Value | Meaning |
|---|---|---|
| `SIGMA_A` | 0.30 m/s² | Accelerometer noise (process noise on h and v) |
| `SIGMA_B` | 0.01 m/s²/√s | How fast the bias may wander |
| `SIGMA_BARO` | 0.40 m | Barometer noise (measured) |

## Results

### A 40-second log

The board rests on the desk for 15 s, then is lifted and lowered several times.

![Flight log: altitude, vertical speed and acceleration](docs/flight_log.png)

| | Value |
|---|---|
| Duration / samples | 40.8 s, 1151 samples, 28.6 Hz |
| Velocity noise at rest, Kalman | **0.066 m/s** |
| Velocity noise at rest, raw barometer derivative | 8.74 m/s |
| Improvement | **133×** |
| Peak vertical speed | +1.69 / −1.50 m/s |
| Estimated accel bias | −0.132 → −0.056 m/s² |

### Kalman vs. exponential smoothing

Live Serial Plotter output. Green is the Kalman vertical speed, orange is an exponentially smoothed derivative of the barometer.

![Kalman vs EMA](docs/kalman_vs_ema.png)

On a lift, the Kalman filter peaks at **+1.6 m/s** immediately. The EMA reaches only **+0.85 m/s**, about 0.3 s later.

Near the right edge, the barometer suddenly reads about +1 m while the board was not moving: a pressure transient in the room. The EMA reports a +1.7 m/s climb. The Kalman filter barely reacts, because the accelerometer says nothing moved.

### Barometer bench tests

| Test | Result |
|---|---|
| Noise at rest | σ = 0.38 m, 37 Hz, 1 Pa steps ≈ 8.5 cm |
| Desk → floor (3-s averages) | −0.83 m |
| Repeatability (desk, before vs. after) | 1 cm |
| Drift over a few minutes | ~0.8 m (room pressure change, ~9 Pa) |

The drift is why altitude is shown relative to a reference that the user can reset with the BOOT button. Vertical speed is not affected by it.

## Debugging stories

### 1. `Serial.printf` froze the real-time loop

The first display version printed a line to the serial port at every barometer sample, from inside the 200 Hz sensor task. With the Serial Plotter open, everything worked. With it closed, the display froze for seconds at a time, the history chart became a staircase, and the speed jumped to values like **−12.6 m/s**.

The ESP32-C6 uses its built-in USB-Serial/JTAG port. When no program on the PC reads the port, the transmit buffer fills, and `Serial.printf` **blocks** until a timeout. The sensor task stalled, and the Kalman filter then integrated over huge time steps.

![Before and after the fix](docs/serial_stall_fix.jpg)

The fix had three parts:
1. The sensor task never touches the serial port. The display loop prints, and only when `Serial.availableForWrite()` shows room. `Serial.setTxTimeoutMs(0)` drops data instead of waiting.
2. A **stall guard**: a time step longer than 20 ms is counted and not integrated.
3. The loop rates are on screen (`200/28Hz`). The text turns red if a stall ever happens.

The same rule shaped the SD logger: the sensor task only puts samples into a queue, without waiting. All writing to the card happens in `loop()`.

### 2. The Serial Plotter rescaled itself

The noise test also printed a statistics line every 5 seconds. The plotter parsed numbers from it as data, drew ~180 m spikes, and auto-scaled the axis to −80…240 m. A 1 m height change became a 4-pixel bump. The firmware now has a `MODE` switch: plot data only, statistics only, or a button-triggered height test.

### 3. Arduino's hidden function prototypes

`void drawScreen(const VarioState &s)` failed with *"'VarioState' does not name a type"*, although the struct was defined above it. Before compiling, the Arduino IDE inserts prototypes for all functions near the top of the sketch, above the struct. The fix: define every type that function signatures use at the very top of the file.

### 4. `B1` is already taken

The BMP180 datasheet calls two calibration coefficients `B1` and `B2`. Arduino defines `B1` as a binary-literal macro (`0b1`), so the declaration did not compile. The coefficients are named `CB1` and `CB2` in this code.

## Known limitations

- After the board has been moved by hand, the velocity can stay at −0.3 to −0.5 m/s for a few seconds before it settles. When the board tilts during fast motion, the attitude filter's "up" estimate lags slightly, and part of gravity leaks into the vertical acceleration. Better tuning, or a zero-velocity update when the board is detected at rest, should reduce this.
- The BMP180 is an old sensor. A BMP390 or MS5611 has lower noise and would allow a smaller `SIGMA_BARO`.
- There is no audio. Classic variometers beep faster as the climb rate increases. A passive buzzer on a spare GPIO would add this.

## Usage

| Button | Action |
|---|---|
| BOOT, short press | Start / stop recording (`/VARIO_001.CSV`, `/VARIO_002.CSV`, …) |
| BOOT, hold 1.5 s | Reset altitude to 0 |

Keep the board still for about 5 seconds after power-up while the gyro bias and the reference pressure are measured. Stop the recording before removing the card.

**Analysing a log:**
```
pip install -r tools/requirements.txt
python tools/vario_analysis.py data/VARIO_001.CSV
```

`data/VARIO_001.CSV` is the log shown above, so the figures can be reproduced without the hardware.

CSV columns: `t_ms, baro_m, kalman_m, kalman_v, acc_up, acc_bias`.

## Building

- Arduino IDE with the **esp32** core (tested with 3.3.12)
- Library: **GFX Library for Arduino** (latest version; 1.5.6 does not compile with core 3.3.x)
- Tools menu: **USB CDC On Boot: Enabled** (otherwise the serial port stays silent)

## Repository layout

```
firmware/
  bmp180_test/    Step 1: library-free BMP180 driver, noise and height tests
  kalman_vario/   Step 3: Kalman filter, Serial Plotter comparison with EMA
  vario_kayit/    Final firmware: display + Kalman + microSD logging
tools/
  vario_analysis.py   Plots a CSV log and prints the noise figures
data/
  VARIO_001.CSV   The 40-second log shown above
docs/             Images used in this README
```

Code comments are in Turkish.

## License

MIT
