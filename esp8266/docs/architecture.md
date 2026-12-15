# Architecture

## Overview

umbreon_esp_web is a FreeRTOS application running on an ESP8266 (Wemos D1 Mini). It acts as a WiFi bridge between a Raspberry Pi Pico connected via UART and network clients over HTTP and WebSocket.

All telemetry from the Pico is received on UART0 and broadcast to connected network clients. Commands from clients are forwarded back to the Pico via UART.

## Task Graph

| Task | File | Port / HW | Priority | Stack | Purpose |
|------|------|-----------|----------|-------|---------|
| `uart_task` | `uart_driver.c` | UART0 @ 115200 | 10 | 2 KB | RX lines from Pico, TX commands, intercepts `#WIFISTATUS` / `$WIFICFG` / `$RSSI`, sends `$STOP` first |
| `ws_server_task` | `ws_server.c` | TCP:81 | 7 | 4 KB | Up to 4 WebSocket clients, RFC 6455 |
| `http_server_task` | `http_server.c` | TCP:80 | 5 | 3 KB | Serves embedded web UI (~53 KB) |
| `led_task` | `led_task.c` | GPIO2 | 3 | 1 KB | Status LED state machine (4 patterns) |
| WiFi (event-driven) | `wifi_manager.c` | WiFi radio | -- | -- | STA1 -> STA2 -> AP fallback |

## Inter-Task Communication

```
                       g_line_queue_ws (depth 8)
  uart_task ──────────────────────────────────────> ws_server_task
                                                          │
                g_cmd_queue (depth 4)                     │
  uart_task <─────────────────────────────────────────────┤
                g_stop_pending ($STOP, bypasses queue)    │
  uart_task <─────────────────────────────────────────────┘

  Volatile flags (g_led_state, g_*_has_client) ──> led_task
```

### Queues

| Queue | Item Size | Depth | Direction |
|-------|-----------|-------|-----------|
| `g_line_queue_ws` | 514 bytes | 8 | UART -> WS server |
| `g_cmd_queue` | 514 bytes | 4 | WS server -> UART (all commands except `$STOP`) |

All queue sends are non-blocking (timeout = 0). If a queue is full, the message is dropped. This prevents the UART task from blocking on slow network consumers.

### Shared State

| Variable | Type | Writers | Readers | Protection |
|----------|------|---------|---------|------------|
| `g_led_state` | `volatile led_state_t` | ws_server, main | led_task | Single-core atomic |
| `g_last_uart_rx_ms` | `volatile uint32_t` | uart_task | led_task | Single-core atomic |
| `g_stop_pending` | `volatile bool` | ws_server | uart_task | Cleared in `taskENTER_CRITICAL` |
| `g_cmd_drops`, `g_ws_frame_drops` | `volatile uint32_t` | ws_server | (none yet) | Counters |
| `g_ws_has_client` | `volatile bool` | ws_server | led_task | Single-core atomic |
| `g_wifi_is_sta` | `volatile bool` | wifi_manager | ws_server | Set once at init |
| WS client FDs | `int[]` | ws_server | ws_server | `g_ws_clients_mutex` |

> **Porting note**: On multi-core targets (ESP32, RP2350), the volatile globals would need mutexes or `stdatomic`.

## Message Flow

### Telemetry (Pico -> Clients)

1. `uart_task` reads bytes from UART0, accumulates until `\n`
2. Complete line is copied into a `uart_line_t` struct
3. Struct is sent to `g_line_queue_ws` (non-blocking; dropped if full)
4. `ws_server_task` dequeues and broadcasts to all connected WS clients as text frames

### Commands (Clients -> Pico)

1. `ws_server_task` receives a command (one text frame) from a client
2. `$STOP` sets `g_stop_pending`; any other command is queued into `g_cmd_queue`
   (dropped and counted in `g_cmd_drops` if full)
3. `uart_task` sends a pending `$STOP` first, then drains `g_cmd_queue`, after each
   UART receive event and at least every 50 ms; each command is written as
   `<command>\r\n` in one call (see [protocols.md](protocols.md))

### Local Interception

Handled locally by `uart_task`, not forwarded:

- `#WIFISTATUS` (from Pico): replies to the Pico with the WiFi status block
- `$WIFICFG:<hex>` (from Pico): stores WiFi credentials, replies `$WIFICFG:ACK`/`NAK`
- `$RSSI` (from a client): replies to clients with `$RSSI:<dBm>`

## WiFi State Machine

```
          ┌─────────┐
          │  START   │
          └────┬─────┘
               │
          ┌────▼─────┐     timeout (15s)    ┌──────────┐
          │ Try STA1 │ ──────────────────── │ Try STA2 │
          └────┬─────┘                      └────┬─────┘
               │ GOT_IP                          │ GOT_IP
               │                                 │
          ┌────▼─────────────────────────────────▼───┐
          │              STA Connected               │
          └────────────────┬─────────────────────────┘
                           │ DISCONNECTED
                     ┌─────▼──────┐
                     │ Reconnect  │ (5s timer)
                     │  Timer     │──── retry STA ──┐
                     └────────────┘                 │
                                                    │
          ┌──────────┐     both fail    ┌───────────▼──┐
          │  AP Mode │ <────────────── │   STA Failed  │
          └──────────┘                  └──────────────┘
```

## Memory Budget

### Static (Stack)

| Resource | Size |
|----------|------|
| uart_task stack | 2,048 B |
| http_server stack | 3,072 B |
| ws_server stack | 4,096 B |
| led_task stack | 1,024 B |
| **Total** | **10,240 B** |

### Dynamic (Queues + Buffers)

| Resource | Size |
|----------|------|
| g_line_queue_ws (8 x 514) | 4,112 B |
| g_cmd_queue (4 x 514) | 2,056 B |
| Mutexes/semaphores | ~1,024 B |
| **Total** | **~7 KB** |

ESP8266 has ~80 KB of user RAM. Total usage is well within budget.

### Flash

| Resource | Size |
|----------|------|
| Bootloader, partition table, NVS, otadata, phy_init | up to 0x10000 (64 KB) |
| ota_0 (application slot) | 0xF0000 (960 KB) |
| ota_1 (second slot, WiFi update target) | 0xF0000 (960 KB) |
| Application image today | about 527 KiB (`build/umbreon_esp_web.bin`, 539 488 B in T-20261215-04), includes the embedded web page (`PAGE_HTML`) |
| **Layout** | 2 MB flash, see [ota.md](ota.md#first-flash-serial-once) |

## Design Principles

- **Almost no dynamic allocation**: telemetry and command buffers are static. The only regular heap use is the OTA upload (one 1 KB block plus a SHA-256 context, freed afterwards) and the SDK/lwIP itself. Free and minimum free heap are reported in the WS hello and `#ESPVER` (about 46 KB free, 35.7 to 46 KB minimum on 1.1.0, [VERIFIED: T-20261215-01, -03]).
- **Non-blocking telemetry**: Queue drops preferred over blocking the UART task.
- **Graceful degradation**: WiFi falls back STA1 -> STA2 -> AP. Network failures don't affect UART.
- **Flash-resident UI**: Web page stored in `.rodata` (flash), not copied to RAM.
- **Single-file modules**: Each task is a single `.c` file with clear responsibility.
