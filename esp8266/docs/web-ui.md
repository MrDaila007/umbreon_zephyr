# Web UI

The embedded single-page application (SPA) is served on port 80 and communicates with the car via WebSocket on port 81. It is stored as a C++ raw string literal in `main/web_ui.cpp` (~25 KB) and lives entirely in flash.

## Accessing the Dashboard

1. Connect to the ESP8266's WiFi network (STA or AP mode)
2. Open `http://<esp-ip>/` in a browser
3. The WebSocket connection establishes automatically

## Sections

### Sensors

Displays real-time distance sensor readings (4 or 6 sensors depending on configuration). Each sensor is color-coded by distance:

- Green: safe distance
- Yellow: caution
- Red: close obstacle

Also shows current speed, steering angle, and target values.

### Track Map

2D canvas visualization of the car's path:

- Real-time position and heading
- Zoom and pan controls
- Follow-car mode (auto-centers on car)

The map is drawn in the browser from telemetry. The car has no track
learning (`$TRK`), so there are no record/save/race controls.

### Control

| Button | Command | Description |
|--------|---------|-------------|
| Start | `$START` | Begin autonomous driving |
| Stop | `$STOP` | Stop the car |
| Ping | `$PING` | Check connectivity (expects `$PONG`) |
| Status | `$STATUS` | Request current status |

### Settings

Expanded by default (click the **Settings** header to collapse). After **Read**
(`$GET`), every settable key is shown in the same groups as the car's OLED
menu (Obstacles, PID, Speed/ESC, Steering, Tachometer, Control, Navigation,
Maneuver, Hardware), plus a read-only **Info** group (`IMU`, `DBG`, `SNS`,
`SMX`, `FWV`). Numeric inputs carry the car's accepted range as `min`/`max`,
and each tooltip ends with that range.

Labels, kinds, ranges and tooltips are not edited here: they come from
`shared/settings_params.def` (repository root), which also drives the car's
validation and OLED menu. After editing it run `python3 tools/gen_settings.py`;
it rewrites the `var SP=[...]` block between `// <settings-params>` markers in
`main/web_ui.cpp`. `make test` fails while that block is stale.

Workflow: **Read** → edit → **Write** (`$SET:...`) → **Save EE** (`$SAVE`) on the Pico.

### Calibration

Servo calibration wizard:

- Move servo to min/max/neutral positions with `$SRVCAL:<0..180>` (full
  mechanical range, independent of the saved `MNP`/`XNP`; bench firmware only,
  a race build replies `$NAK:disabled`). The car holds a position for 500 ms,
  so the wizard resends it every 200 ms and stops after 30 s without input.
- Save requires Min ≤ Neutral ≤ Max and runs `$STOP` → `$SET:MNP,NTP,XNP` →
  `$SAVE`, each step waiting for `$ACK`; any `$NAK` or 1.5 s without a reply
  aborts with an error toast instead of "saved".

### ESC Min Speed

- Range 1500..`XSP` (taken from `$CFG`); the car refuses `$ESC` outside
  `BSP`..`XSP`.
- Dragging the slider sends `$ESC:<us>` every 200 ms; the motor runs only while
  the slider is held (released, blurred or 10 s without a change: the car's
  500 ms hold expires).
- **Apply & Save**: `$STOP` → `$SET:MSP=<us>` → `$SAVE` with `$ACK` checks.

### Tests

Hardware test buttons:

| Test | Command | Description |
|------|---------|-------------|
| LiDAR | `$TEST:lidar` | Distance sensor test |
| Servo | `$TEST:servo` | Steering servo test |
| Tacho | `$TEST:taho` | Tachometer test |
| ESC | `$TEST:esc` | Motor controller test |
| Speed | `$TEST:speed` | PID speed hold test |
| Autotune | `$TEST:autotune` | PID autotune (wheels up) |
| PID Tune | `$TEST:pidtune` | On-track step ID + IMC/PI suggestions |
| Reactive | `$TEST:reactive` | Reactive steering test |
| Beep | `$BEEP` | GP18 piezo buzzer chime |
| Calibrate | `$TEST:cal` | ESC calibration |

### Manual Drive

Manual control with safety lock, virtual joystick, and optional collision avoidance:

1. Toggle safety lock to enable controls
2. **Virtual Joystick** — drag to drive: X axis = steering (-1000..1000), Y axis = speed (0..0.5 m/s, no reverse: the car accepts `$DRV` speed 0..5 only). Auto-sends commands while held, springs back to center on release
3. **Sliders** — fine-grained control: steering (-1000..1000), speed (0..3.0 m/s). Press "Drive" to start sending
4. **Anti-Collision** checkbox — when enabled, uses live sensor readings to prevent crashes:
   - Hard stop at 10 cm from a wall
   - Speed reduction + steering correction at 15 cm
   - Sensors classified by direction: front (0°), left (>0°), right (<0°)
5. Commands sent as `$DRV:<steer>,<speed>` every 200 ms
6. `$DRVEN` on enable, `$DRVOFF` on disable
7. When the car stops by itself (`$STS:STOP`: 500 ms without `$DRV`, Release,
   `$STOP`, sensor recovery, battery cutoff) the UI switches back to LOCKED;
   tick Enable again to drive

### Debug Console

Real-time log viewer:

- **Telemetry tab**: Raw sensor data lines
- **Command tab**: Sent commands
- **System tab**: WiFi events, errors, status
- Regex-based filtering
- Timestamps on each entry
- 500-line scrollback buffer
- Downloadable log export as TXT or CSV
- Auto-scroll with manual scroll lock
- Quick command buttons include `$BEEP` and `$BEEP:1200,120`

## Status Indicators

- **WiFi status**: Mode (STA/AP), SSID, IP address
- **RSSI bars**: Signal strength indicator (STA mode only)
- **Battery voltage**: Parsed from `$BAT:` messages
- **Firmware version**: Parsed from `$BOOT` metadata or `$GET` field `FWV`
- **ESP bridge version**: `ESP <version>` next to the car firmware version (full label with hash and channel in the tooltip). Parsed from the WebSocket hello line (`ESP=<label>`), a `#ESPVER:<label>` reply or a `# ESP:` status line
- **Connection dot**: Green when WebSocket is connected, red when disconnected

## WebSocket Reconnection

The UI automatically reconnects to WebSocket every 2 seconds if the connection is lost. A visual indicator shows connection status.

## Design

- Dark theme with Tailwind-inspired utility classes
- Responsive grid layout
- Collapsible sections
- Toast notifications for events
- No external dependencies (fully self-contained HTML/CSS/JS)
