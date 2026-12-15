# Hardware Reference

## MCU

Raspberry Pi Pico 2 or Pico 2W (RP2350A, dual Cortex-M33 @ 150 MHz).
Only core 0 is used. Zephyr targets are `rpi_pico2/rp2350a/m33` and `rpi_pico2/rp2350a/m33/w`.

Car pins are the same on both boards. On Pico 2W, GP23, GP24, GP25 and GP29 belong to the CYW43439 and stay unused. The car Wi-Fi bridge remains the ESP8266 on UART1. The Pico 2W user LED is on that radio chip, so the `build-pico2w` image has no heartbeat LED.

## Pin Map

| GPIO | Function | Notes |
|------|----------|-------|
| GP0 | I2C0 SDA | MPU-6050 IMU + SSD1306 OLED |
| GP1 | I2C0 SCL | 400 kHz |
| GP2 | I2C1 SDA | 6× VL53L0X ToF |
| GP3 | I2C1 SCL | 100 kHz |
| GP4 | UART1 TX | ESP8266 WiFi bridge |
| GP5 | UART1 RX | ESP8266 WiFi bridge |
| GP6 | XSHUT sensor 0 | Hard-Right |
| GP7 | XSHUT sensor 1 | Front-Right |
| GP8 | XSHUT sensor 2 | Right |
| GP9 | XSHUT sensor 3 | Left |
| GP10 | PWM5A — Servo | Steering, 50 Hz |
| GP11 | PWM5B — ESC | Motor, 50 Hz |
| GP12 | GPIO | Menu encoder DT, pull-up, active low |
| GP13 | Tachometer | Rising-edge IRQ |
| GP14 | XSHUT sensor 4 | Front-Left |
| GP15 | XSHUT sensor 5 | Hard-Left |
| GP16 | UART0 TX | Debug console |
| GP17 | UART0 RX | Debug console |
| GP18 | GPIO | Piezo buzzer |
| GP19 | GPIO | Menu encoder button, pull-up, active low |
| GP20 | GPIO (optional) | ESP8266 `RST`, open-drain: only pulled low (see [esp-flash-via-rp.md](esp-flash-via-rp.md)) |
| GP21 | GPIO (optional) | ESP8266 `D3` (GPIO0), open-drain: only pulled low; header pins 26/27 |
| GP22 | GPIO | Menu encoder CLK, pull-up, active low |
| GP26 | ADC ch0 | Battery (18 kΩ / 10 kΩ divider) |

## Sensor Layout (top-down view)

```text
             REAR / rear

      [0 HR]           [5 HL]
      Hard-Right       Hard-Left

          [1 FR]   [4 FL]
          Front-R  Front-L

          [2 R]    [3 L]
          Right    Left

            FRONT / front
```

Indices match the XSHUT power-on sequence and devicetree order.

## VL53L0X ToF Sensors

- 6 sensors on shared I2C1 bus at 100 kHz
- Default I2C address 0x29; Zephyr driver reassigns to 0x30–0x35 via XSHUT sequencing
- Requires `CONFIG_VL53L0X_RECONFIGURE_ADDRESS=y`
- Range: 30–2000 mm (values above 8190 mm treated as out-of-range)
- Internal units: mm (same scale as cm×10)

| Index | Position | I2C address | XSHUT |
|------:|----------|------------:|-------|
| 0 | Hard-Right | `0x30` | GP6 |
| 1 | Front-Right | `0x31` | GP7 |
| 2 | Right | `0x32` | GP8 |
| 3 | Left | `0x33` | GP9 |
| 4 | Front-Left | `0x34` | GP14 |
| 5 | Hard-Left | `0x35` | GP15 |

## MPU-6050 IMU

- I2C0 at 400 kHz, address 0x68
- Only gyroscope Z-axis is used (yaw rate)
- Full-scale range: ±500°/s
- Calibration: 200 samples at 5 ms intervals on startup

## SSD1306 OLED

- I2C0 at 400 kHz, address 0x3C
- Shares the I2C0 bus with the MPU-6050
- u8g2 owns the display directly; Zephyr display subsystem is disabled

## Servo (Steering)

- PWM period: 20 ms (50 Hz)
- Pulse range: 700–2300 µs
- Angle mapping: 0° → 700 µs, 180° → 2300 µs
- Default limits: min 40°, neutral 90°, max 140°
- Steering input: -1000 (full left) to +1000 (full right)

## ESC (Motor)

- PWM period: 20 ms (50 Hz)
- Neutral: 1500 µs (motor off)
- Forward range: 1520–1700 µs (configurable via MSP/XSP)
- Reverse: 1460 µs (configurable via BSP)
- Calibration sequence on first boot: 2000 → 1000 → 1500 µs

## Tachometer

- Optical encoder on GP13
- 62 holes per revolution (configurable via ENH)
- Wheel diameter: 60 mm (configurable via WDM)
- Debounce: 200 µs minimum pulse interval
- Speed formula: `v = π × diameter / (holes × interval)`

## Battery Monitoring

- 2S LiPo (7.4 V nominal)
- Resistor divider: R1 = 18 kΩ, R2 = 10 kΩ → multiplier 2.8
- ADC: 12-bit, 3.3 V reference
- Low-voltage cutoff: 6.0 V (configurable, 10 s sustained)

## Piezo Buzzer

- Connected to GP18 and GND
- Driven as a GPIO square wave by the `buzzer` thread
- Boot ready, RUN start, STOP, and ESC calibration completion have short sound cues

## ESP8266 WiFi Bridge

- Connected via UART1 at 115200 baud
- TX on GP4, RX on GP5
- Acts as transparent serial-to-WiFi bridge
- No AT commands — firmware on ESP handles TCP/WiFi
- All robot commands and telemetry pass through this link
- Optional backup flashing path through the RP2350: GP20 -> ESP `RST`,
  GP21 -> ESP `D3` (GPIO0), plus the existing GND; both pins are released
  (no pull, input buffer off) at boot in every build. Wiring, procedure and
  recovery: [esp-flash-via-rp.md](esp-flash-via-rp.md)

```text
Pico GP4  (pin 6)  --TX---> D1 Mini RX      (existing)
Pico GP5  (pin 7)  <--RX--- D1 Mini TX      (existing)
Pico GND           ------- D1 Mini G        (existing)
Pico GP20 (pin 26) -------> D1 Mini RST     (optional, open-drain)
Pico GP21 (pin 27) -------> D1 Mini D3      (optional, open-drain)
```

- The GP20/GP21 wires are **not soldered yet** and the flash path has **never run on hardware** [VERIFIED: T-20261215-01..04 used the FTDI and WiFi only; no test-log row for `$ESPFLASH`].
- **Never leave the ESP's USB-UART (FTDI) attached when testing the car link.** It drives the same UART lines as GP4/GP5: the car gets no replies and `$GET` over WiFi gets no reply (T-20261214-02 and -03 in `testing/Test log.md`).
- Flash backups of the ESP (`esptool read_flash`) contain the WiFi password and the OTA key: never commit or share them. See [../esp8266/docs/ota.md](../esp8266/docs/ota.md).

## Debug Console

- Connected via UART0 at 115200 baud
- TX on GP16, RX on GP17
- **The race build (`make build`, `make build-race`) has no UART0 console**: `race.conf` sets `CONFIG_CONSOLE=n`, `CONFIG_LOG=n` and `CONFIG_APP_DEBUG_UART_CMD=n`, so nothing is printed and no `$` command is read there. Use a bench build (`make build-bench`) for logs, UART0 commands and `$ESPFLASH`/`$ESPRST`. `$GET` etc. over WiFi work in every build.
- Replies are copied to UART0 only if `CONFIG_APP_WIFI_DEBUG_UART_MIRROR=y` (default n); a bench build without it shows no protocol output on UART0 [VERIFIED: T-20261214-01].
