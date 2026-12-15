# Bridge Protocols

The ESP8266 is a transparent line bridge between the car (RP2350, UART) and
browser clients (WebSocket). It does not interpret car commands or replies.

**The car command set** (`$START`, `$SET`, `$DRV`, `$SRVCAL`, `$TEST:*`, replies,
telemetry formats, settings keys) **is documented once, in
[`docs/wifi-protocol.md`](../../docs/wifi-protocol.md)** at the repository root.
This file covers only what the bridge itself does. Constants are from
`include/app_config.h`.

## UART (car link)

UART0, 115200 baud, 8N1 (`UART_NUM`, `UART_BAUD`).

### Car → ESP (lines to clients)

- Bytes are split into lines on `\n`; `\r` is dropped and empty lines are skipped.
- A line longer than 511 characters (`UART_LINE_SIZE` 512) is cut to 511; the
  rest of that line up to `\n` is discarded.
- Each line goes to the WebSocket broadcast queue (`Q_LINE_DEPTH`, 8 lines,
  non-blocking). If the WebSocket task falls behind, new lines are dropped.
- On a UART FIFO/ring overflow the input is flushed and the bridge broadcasts
  `# DATA_LOSS`.

Lines the bridge handles itself and does **not** forward to clients:

| Line from car | Bridge action |
|---------------|---------------|
| `#WIFISTATUS` | Replies on UART with the `# Mode:` / `# SSID:` / `# IP:` / `# RSSI:` / `# Status:` block plus a `# ESP: <label>` line with the bridge version (the car's parser ignores unknown keys; [status poll](../../docs/wifi-protocol.md#status-poll)) |
| `$WIFICFG:<hex>` | Decrypts and stores WiFi credentials, replies `$WIFICFG:ACK` or `$WIFICFG:NAK` ([credential provisioning](../../docs/wifi-protocol.md#credential-provisioning)) |

### ESP → car (commands from clients)

- Each command is written as `<command>\r\n` in one `uart_write_bytes` call, so
  nothing can land between a command and its line ending.
- Trailing `\r`/`\n` from the client are stripped first. Commands that are empty
  or contain an embedded `\r`, `\n` or NUL are dropped.
- Commands up to 511 characters pass, the same limit as the car's line reader.
- **`$STOP` has priority.** It skips the command queue: the WebSocket task sets
  a flag and the UART task sends `\r\n$STOP\r\n` before any queued command, and
  checks again between queued commands. The leading `\r\n` ends any partial
  line the car may be holding. Several `$STOP`s that arrive before the UART task
  runs are sent once.
- Other commands go through a queue of `Q_CMD_DEPTH` (4) entries. When it is
  full the command is dropped and counted in `g_cmd_drops`. The UART task drains
  the queue after every UART receive event and at least every 50 ms.

Command the bridge answers itself (not sent to the car):

| Command from client | Reply to clients |
|---------------------|------------------|
| `$RSSI` | `$RSSI:<dBm>` of the ESP's WiFi link |
| `#ESPVER` | `#ESPVER:<label> heap=<free>/<min>` (bytes; the heap suffix was appended in 1.1.0), sent to the asking client only (answered in the WebSocket task, never queued or forwarded to the car) |
| `#OTASTATE` | `# OTA: boot rst=<n> intent=<0 or 1> state=<0 valid, 1 pending> attempts=<n> slot=0x<offset>` (` bad` appended if the OTA record is unreadable), asking client only, never forwarded to the car. Dropped while an upload runs. See [ota.md](ota.md#watching-the-update-otastate) |

## HTTP server (port 80)

- Any `GET` returns `200 OK` with the single-page UI (`PAGE_HTML` from
  `main/web_ui.cpp`, about 53 KB), streamed in 1 KB chunks (`HTTP_CHUNK_SIZE`).
- `GET /ota/nonce` returns a single-use upload nonce and `POST /ota` is the
  authenticated firmware upload (HMAC over nonce and image digest), see
  [ota.md](ota.md).
  Other methods return `405 Method Not Allowed` (`Allow: GET, POST`).
- Request headers (up to `HTTP_REQ_MAX` = 512 bytes) are read with a 3 s timeout.

## WebSocket server (port 81)

RFC 6455, text frames only.

### Connection

- Handshake: `GET` with `Upgrade: websocket` and `Sec-WebSocket-Key`, answered
  with `101 Switching Protocols` and `Sec-WebSocket-Accept`. Headers must arrive
  within 5 s (`WS_HS_TIMEOUT_MS`).
- Up to 4 clients at once (`WS_MAX_CLIENTS`); a fifth connection is closed.
- After the handshake the bridge sends `# Umbreon WiFi Bridge — connected, ESP=<label>`, where `<label>` is the bridge build label (see [Bridge version](#bridge-version)).

### Client → bridge

- Masked text frames; each frame is one command, forwarded as described in
  [ESP → car](#esp--car-commands-from-clients).
- A frame of 512 bytes or more (`CMD_SIZE`) is drained and the client is closed
  with status 1009 (message too big).
- A close frame (opcode 0x08) or a read error removes the client.

### Bridge → client

- Every forwarded car line goes to every client as one unmasked text frame
  (frame buffer: 511-character line plus header).
- Sends are non-blocking. If a client's socket buffer is full (for example
  during a `$DBG:2` stream or a `$BBOX` dump), the line is dropped for that
  client only and counted in `g_ws_frame_drops`; the connection and its `$DRV`
  stream stay open.
- A partially sent frame is finished with a blocking send (200 ms timeout).
  If that fails, or any other send error occurs, the client is closed.

### Bridge version

The bridge has its own semantic version, `ESP_VERSION` in
`include/bridge_version.h`, independent of the car's `FW_VERSION`. Label
format (same as the car's): `<version> (<git hash>) <channel>[+dirty|+nogit]`,
for example `1.0.3 (abc1234) dev+dirty`. `+dirty` means `git status --porcelain`
on `esp8266/` showed changes at configure time; `+nogit` means git was not
available. The hello line and the `#ESPVER` reply end with ` heap=<free>/<min-ever-free>`. During a firmware upload the bridge broadcasts `# OTA: begin`, `# OTA: ok, rebooting` or `# OTA: failed: <reason>` and pauses telemetry (see [ota.md](ota.md)). It is shown in the WebSocket hello line, the `#ESPVER` reply, the
`# ESP:` line of the UART boot banner and `#WIFISTATUS` reply, and the ESP log
(`Bridge version ...`).

## Not provided

- There is no TCP/telnet server. Older documentation described one on port 23;
  the firmware serves only HTTP (80) and WebSocket (81).
- `g_cmd_drops` and `g_ws_frame_drops` are internal counters; no command
  reports them yet.
