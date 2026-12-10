# Bench Fault Tests

Manual target checks for the fail-safe paths (watchdog, fatal-error handler,
sensor degradation) and for `$TEST` cancellation. They need a **bench build**
(`make build-bench`, `CONFIG_APP_FAULT_INJECTION=y`); race builds answer every
`$FI` command with `$NAK:disabled`. Command reference:
[wifi-protocol.md → Fault Injection](wifi-protocol.md#fault-injection-fi-bench-only).

## Setup

- Car on a stand, **wheels off the ground**, battery connected (ESC armed).
- Console on WiFi or UART0 (`make monitor-uart0`); `$EV` lines enabled
  (bench default). Optional: scope/logic analyser on the ESC signal (GP11)
  and servo signal (GP10).
- Before each test: `$STOP`, `$FI:CLR`, `$FI?` → `$FI:tof=00,imu=ok,tach=ok`.
- Faults are RAM-only: any reset clears every injection.

## 1. Watchdog: hung control thread

1. Idle (no `$START`/`$DRVEN`/`$MONITOR`/`$TEST`): send `$FI:HANG=control`.
   Expect `$ACK` and `$EV:<ms>,FI,hang=control`. While anything moves the
   command returns `$NAK:busy`.
2. Expect a reset within about 0.5 s (`CONFIG_APP_WDT_TIMEOUT_MS`); telemetry
   stops, then the boot lines appear:
   `$BOOT:...,RST=WDT,...` and `$EV:<ms>,BOOT,cause=watchdog,prev_fault=0`.
3. `$SYS` → `RST=watchdog`. `$BBOX` → `$BBH:...,cause=watchdog,fault=0,frozen=1`
   followed by the last control ticks before the hang (mode 0 IDLE).
4. The car must not move after the reset (no automatic start).

Fail: no reset within ~1 s, `cause` other than `watchdog`, or any ESC pulse
other than neutral (1500 us) during the hang.

## 2. Fatal-error path: CPU fault

1. Idle: send `$FI:FAULT`. Expect `$ACK` and `$EV:<ms>,FI,fault=now`; about
   100 ms later the command thread executes an undefined instruction.
2. Expect exactly one reset (one `*** Booting Zephyr` banner, `boot` in
   `$BBH` +1); boot lines show `RST=SW` and
   `$EV:<ms>,BOOT,cause=software,prev_fault=1`. A second banner ~0.5 s into
   boot with `RST=WDT` means the previous session's watchdog survived the
   SYSRESETREQ (see `failsafe_stop_stale_wdt()` in `src/failsafe.c`).
3. `$BBOX` → `$BBH:...,cause=software,fault=1,frozen=1` and
   `$BBF:reason=36,...,thread=wifi_cmd` (36 =
   `K_ERR_ARM_USAGE_UNDEFINED_INSTRUCTION` = `K_ERR_ARCH_START` 16 + 20;
   `thread=debug_uart_cmd` when sent over UART0); `pc` inside `raise_fault`
   (`arm-zephyr-eabi-nm build-bench/zephyr/zephyr.elf | grep raise_fault`).
   `cfsr`/`hfsr` read 0: Zephyr's fault decoder clears the CFSR status bits
   (write-1-to-clear) before `k_sys_fatal_error_handler()` runs, so `reason`
   carries the cause. `mmfar`/`bfar` are meaningful only when CFSR
   MMARVALID/BFARVALID were set (also cleared); ignore them otherwise.
   Bench 2026-12-10 (bench mirror build): `reason=36,pc=0x10015524`
   (= `raise_fault`), `thread=debug_uart_cmd`.
4. With a scope: ESC and servo go to neutral before the reset.

## 3. Sensor degradation

### ToF sensor dead

1. `$FI:TOF=2,off` → `$ACK`, `$EV:..,FI,tof2=off`.
2. Within ~0.2 s: `$SNSPROF`/`$SNSSTAT:...,i=2` shows `err` rising and `seq`
   frozen; the control thread starts ToF recovery (`$EV:..,SNS_REC,state=start`),
   the restart of sensor 2 fails (`$EV:..,SNS_OFF,idx=2`), `$SNS` reports
   `online=5` and distance `9999` for index 2. In RUN the car stops
   (`$EV:..,STOP,src=recovery`).
3. While the sensor stays dead, recovery repeats (each attempt keeps the car
   stopped, 1-2 s on the control thread).
4. `$FI:TOF=2,on` (or `$FI:CLR`) → the next recovery brings it back
   (`SNS_ON,idx=2`, `online=6`). Re-arm manually.

### IMU failure

1. `$FI:IMU=fail` → `$EV:..,IMU,state=fail,rc=-5`; `$IMU` heading stops changing
   while the car is turned by hand (the control thread samples the IMU every
   tick, idle included).
2. `$FI:IMU=ok` → `$EV:..,IMU,state=ok`; heading follows again.

### Tachometer frozen

1. Spin a wheel by hand (or `$TEST:taho`): `pulses` increase.
2. `$FI:TACH=freeze` → `pulses` stop increasing and speed falls to `0.00`
   within 0.5 s although the wheel keeps turning. In RUN this is how a
   broken Hall sensor looks to the stall detector.
3. `$FI:TACH=ok` → counting resumes.

## 4. `$TEST` cancellation (UMB-1)

1. Wheels up. `$TEST:esc`; wait for `$T:ESC,phase=run` (ESC at `MSP`).
2. Send `$STOP`. Expect `$ACK`, `$STS:STOP`, `$EV:..,STOP,src=wifi` and
   `$EV:..,TEST,name=esc,state=cancelled,src=wifi`; no further `$T:ESC` lines
   and no `$TDONE:esc`.
3. Scope on GP11: the pulse returns to 1500 us at the stop and stays there
   (no later pulse from the test). Without a scope: the wheel spins down and
   `$PWR` shows `ESC=1500`.
4. Repeat with the OLED: start a motor test from the Tests menu; the display
   stays on the running-test screen; a click stops it
   (`state=cancelled,src=menu`).
5. Queue/busy rules: `$TEST:pidtune` then `$START` → `$NAK:busy` for the
   start; `$TEST:esc` while another test runs → `$NAK:busy`;
   `$TEST:foo` → `$NAK:unknown_test`.

Record the firmware `FW=` string, the commands sent and the captured log for
each run; host tests do not cover the target timing (watchdog window, PWM
output, real fault handler).
