# Flashing the ESP8266 through the RP2350 (backup path)

Backup way to (re)flash the ESP8266 WiFi bridge (Wemos D1 Mini) when it is
built into the car and its USB port is not reachable. It needs **two extra
wires** and a **bench firmware**. The normal way (USB cable to the D1 Mini, or
WiFi OTA) is preferred when available.

## How it works

```text
PC --USB-- Debug Probe --UART0 (GP16/GP17)--+
                                             | RP2350 (bench firmware)
ESP8266 UART0 (RX/TX, ROM bootloader) --UART1 (GP4/GP5)--+
ESP8266 RST <-- GP20,  ESP8266 D3 (GPIO0) <-- GP21
```

1. `tools/esp_flash_via_rp.py` sends `$ESPFLASH` on the probe UART.
2. The car checks it is idle, pulls GPIO0 and RST low, releases RST and then
   GPIO0: the ESP8266 ROM now waits for esptool.
3. The car replies `$ESPFLASH:READY`, mutes its own UART0 output and becomes a
   raw UART0 <-> UART1 byte bridge at 115200 (`src/esp_flash_bridge.c`).
4. The script closes the port and runs `esptool` on the same port at 115200,
   `--before no_reset --after no_reset write_flash ...`.
5. After 45 s without any byte (or 60 s if esptool never started, or 5 min in
   total) the car resets the ESP (it boots the new firmware), restores the
   normal protocol and prints `$ESPFLASH:DONE,reason=...`.

## Wiring (solder only these two wires, plus the existing GND)

| Pico 2 / 2W | Header pin | D1 Mini | Note |
|-------------|-----------:|---------|------|
| GP20 | 26 | `RST` | open-drain: only ever pulled low |
| GP21 | 27 | `D3` (GPIO0) | open-drain: only ever pulled low |
| GP4 (UART1 TX) | 6 | `RX` | already wired |
| GP5 (UART1 RX) | 7 | `TX` | already wired |
| GND | 3/8/... | `G` | already wired |

Header pins 26 and 27 are adjacent. Do not connect a USB cable to the D1 Mini
during the procedure (its USB-serial chip shares the same UART).

[ASSUMED] The D1 Mini has about 10-12 kOhm pull-ups on RST and D3, so the pins
never need to be driven high. Confirm on the board; if the pull-up on D3 is
missing, GPIO0 floats high on the ESP8266 module's own pull-up anyway.

## Safe idle state (all builds, including race)

At boot (`esp_ctl_init`, POST_KERNEL) GP20 and GP21 are configured as
open-drain outputs in the released state: output disabled, **no pull-up, no
pull-down, input buffer disabled** (Zephyr `gpio_rpi_pico` does this for a
pin configured without `GPIO_INPUT`/`GPIO_PULL_*`; verified in
`drivers/gpio/gpio_rpi_pico.c`). The pins are driven low only inside
`esp_reset()` / `esp_enter_bootloader()` and never driven high. With the wires
absent nothing changes; with the wires soldered the ESP is not reset or
strapped. The race build contains only this idle init (about +190 bytes of
flash), not the bridge, not `$ESPFLASH`, not `$ESPRST`.

Before `esp_ctl_init` runs (boot ROM, first milliseconds) the RP2350 pad
defaults apply (input enabled, weak pull-down). [ASSUMED] This about 50-80 kOhm
pull-down against the ESP's about 10-12 kOhm pull-up keeps RST and GPIO0 above
their thresholds. Verify on hardware: reboot the RP (`$FI:FAULT` or
power-cycle) with the wires fitted and check that the ESP does not restart.

### Erratum RP2350-E9

Not documented in the offline sources available here (hal_rpi_pico and Zephyr
contain no mention; the datasheet is not installed). From the RP2350 datasheet
erratum list [ASSUMED, verify against the current datasheet]: on A2 silicon
(the stepping on current Pico 2 boards) a GPIO with its **input buffer enabled
and the internal pull-down enabled** can latch/leak (a pad driven high then
released may stay around 2 V, up to ~120 uA leakage). Workarounds: do not use
the internal pull-down, disable the input buffer when not reading, or add an
external pull-down of 8.2 kOhm or less. It does not matter here:
- there is no internal pull-down on GP20/GP21 at any time;
- the input buffer is disabled in the idle state (see above);
- the pads are only driven low or floated, never driven high and released;
- the ESP's pull-ups (not a pull-down) define the idle level.
The existing menu pins (GP19, GP22, GP12) use pull-ups, also unaffected.

## Procedure

1. Build and flash the **bench** firmware to the RP2350 (a race image has no
   bridge and does not answer `$ESPFLASH`):

   ```bash
   make build-bench && make flash        # or: make flash-probe BUILD_DIR=build-bench
   ```

2. Build the ESP firmware (see `esp8266/` docs) so that
   `esp8266/build/flash_args` exists.
3. Connect the Debug Probe (UART on `/dev/ttyACM0`), stop the car (idle), then:

   ```bash
   make esp-flash-rp                      # defaults: PROBE_UART=/dev/ttyACM0,
                                          #           ESP_FLASH_ARGS=esp8266/build/flash_args
   # or directly:
   python3 tools/esp_flash_via_rp.py --port /dev/ttyACM0 --flash-args esp8266/build/flash_args
   python3 tools/esp_flash_via_rp.py -- 0x0 bootloader.bin 0x10000 app.bin 0x8000 partitions.bin
   ```

   The script refuses `/dev/ttyUSB0` unless `--force-port` is given. It needs
   `pyserial` and `esptool` (`esptool.py`, `esptool`, or `python -m esptool`;
   or `--esptool "<cmd>"`).
   After esptool exits the script waits at most 60 s for `$ESPFLASH:DONE`
   (`--done-timeout`); without it, it tells you to send `$ESPRST`. It warns on
   `drop>0`, `reason=cap` / `no_traffic` and `rst!=0`. Exit codes: 0 ok, 2
   refused / no reply / esptool error code, 3 no DONE, 4 DONE reported
   `drop>0` or `rst!=0`.
4. Expect about one minute for a typical image (115200 baud). The script ends
   after `$ESPFLASH:DONE` and the ESP boots the new firmware; the car prints
   its normal `#WIFISTATUS` traffic again.

## UART0 commands (bench build, console only, not accepted over WiFi)

| Command | Reply | Effect |
|---------|-------|--------|
| `$ESPFLASH` | `$ESPFLASH:READY`, later `$ESPFLASH:DONE,reason=idle\|no_traffic\|cap,h2e=N,e2h=N,drop=N,rst=0` | Put the ESP into the bootloader and bridge UART0 <-> UART1 raw |
| `$ESPFLASH` | `$ESPFLASH:NAK:busy` | Car not idle (RUN, countdown, MONITOR, `$DRV`, raw output, recovery, test) |
| `$ESPFLASH` | `$ESPFLASH:NAK:gpio` / `:uart` / `:mute` | RST/D3 pins or UART not usable; `mute`: no active UART log backend found, or more than the bridge can restore |
| `$ESPRST` | `$ESPRST:OK`, `$ESPRST:NAK:busy` (car not idle) or `$ESPRST:NAK:gpio` | Reset the ESP (RST low 100 ms) without flashing; idle car only |

Replies go to UART0 only (never to the ESP). Race builds do not contain these
commands.

## Safety behavior during a session

- Allowed only when the car is idle. The car is forced neutral (ESC neutral,
  servo centred) and `control_is_ready()` is false for the whole session, so
  `$START`, `$DRV`, `$ESC`, `$SRV`, `$TEST`, `$MONITOR`, recovery and OLED
  menu starts reply `$NAK:not_ready` (replies are not delivered while the
  bridge owns UART1).
- The control thread keeps running and feeding the 500 ms watchdog. Only the
  UART0 command thread is occupied by the session.
- wifi_cmd stops writing UART1 (and the optional UART0 mirror) and its UART1
  ISR is detached; the Zephyr UART log backend is deactivated after a 100 ms
  flush and the `printk` hook points to a sink, so UART0 carries only the
  esptool stream. All are restored at the end.
- Buffers: 2 x 2048 byte SPSC rings. UART RX interrupts (ISR context, RX
  only, they just fill a ring and signal a semaphore) feed them; the UART0
  command thread is the only writer of both TX FIFOs (no TX interrupts, no
  ISR-to-ISR calls). At equal baud rates the rings only absorb scheduling
  jitter; overflow is counted (`drop=`).

The 45 s idle timeout is **unmeasured**: esptool's erase (FLASH_BEGIN) and
flash writes can leave the line silent for several seconds (esptool allows
~30 s/MB). Measure the longest silent gap on the real image and adjust
`ESP_SESSION_IDLE_MS` in `src/esp_ctl_logic.h` if needed.

## Recovery

- esptool failed or the PC went away: the car leaves the bridge on its own
  after 45 s of silence (60 s if nothing ever arrived, 5 min cap), resets the
  ESP and prints DONE. Run the script again.
- RP rebooted during a session (watchdog, power): the ESP stays in its ROM
  bootloader and the car has no WiFi. Send `$ESPRST` on the probe UART, or
  power-cycle the car.
- Why the bench firmware does not reset the ESP at every boot: that would drop
  the car's WiFi on every RP reboot (watchdog and `$FI` fault tests included)
  and change bench behavior for a rare case; `$ESPRST` covers it explicitly.
- ESP stuck or unresponsive: `$ESPRST` (needs the RST wire).
- No reply to `$ESPFLASH`: not a bench build, wrong port, or probe UART not on
  GP16/GP17. A `NAK:busy` means stop the car first.
- Flash with the normal USB route if the wires are not (yet) soldered.

## Limitations

- **Image size:** the car ends a session after 5 min (`ESP_SESSION_CAP_MS`) and
  the link is 115200 baud (~11.5 KB/s), so at most ~3.4 MB cross the bridge;
  the tool refuses a larger total image size (limit ~3.1 MB with a 10 %
  margin) unless `--force`. esptool compression must stay on: with the stub it
  is the default (`-z`; the ESP8266 RTOS SDK esptool.py compresses unless
  `--no-stub`/`-u` is given), so do not pass `--no-compress`/`-u`/`--no-stub`;
  an uncompressed 4 MB image would be cut off mid-write.

- Needs the bench firmware and the two wires; never available in race builds.
- 115200 baud only: the bridge never changes the baud rate, so esptool (stub
  loader included) runs at 115200 (about 1 minute for a ~500 kB image).
- One session at a time, UART0 console only; the probe is a plain UART, not
  USB, so there is no hardware flow control.
- **Never run on hardware** as of 2026-12-15 [VERIFIED: no test-log row; the
  GP20/GP21 wires are not soldered]. Pending: bootloader entry timing,
  reset-default pad levels, the 45 s idle timeout against a real image,
  end-to-end esptool run. The tested ESP update paths so far are the FTDI and
  WiFi OTA (T-20261214-02, T-20261215-01..04). Order of preference and
  reasoning: [[decisions/ADR-006 ESP firmware update paths]].
- Never leave the ESP's USB-UART (FTDI) attached during a session or when
  testing the car link: it shares the same UART lines.
- A flash backup of the ESP contains the WiFi password and the OTA key: never
  commit or share it.
