# WiFi firmware update (OTA)

The bridge can replace its own firmware over the AP, without the FTDI cable,
after one initial serial flash. Image: `build/umbreon_esp_web.bin` (about
520 KB; each slot is 0xF0000 = 960 KB).

## Threat model

- The AP is WPA2-protected, but anyone who knows the AP password is on the
  network and can reach `POST /ota`. Because of that, uploads are
  **authenticated with a separate shared key** (`OTA_KEY`): the upload must
  carry `X-OTA-Auth = HMAC-SHA256(OTA_KEY, sha256(image))`. Without the key
  nobody can make the ESP boot a new image.
- Fail closed: while `OTA_KEY` is missing, empty, or still the placeholder
  `CHANGE-ME-OTA-KEY` from `wifi_config_example.h`, `/ota` answers `403` and
  nothing is touched.
- The headers are authenticated **before anything is touched**: right after
  parsing, `HMAC(OTA_KEY, X-SHA256)` must equal `X-OTA-Auth` (constant-time),
  otherwise `403` and no state changes (no `$STOP`, no telemetry pause, no
  flash erase). The body is then bound to the authenticated `X-SHA256` by
  comparing it with the SHA-256 computed from the received bytes (constant-time)
  before `esp_ota_end` and before the boot slot is switched.
- Uploads are refused (`409`) while the running image is still `PENDING`, so
  the only known-good slot can never be overwritten.
- Accepted limits (decided, not oversights):
  - **No replay or downgrade protection (accepted for now):** there is no nonce
    and no monotonic version in the signed data. An attacker who is on the WPA2
    AP and captured a previous upload (its `X-SHA256`/`X-OTA-Auth` pair) can
    reflash that older image, or pass the gate with the genuine headers and a
    different body. The latter fails the end-of-upload digest check, is rejected
    and leaves the previous image running; it costs the car a `$STOP`, a
    telemetry pause and an erased inactive slot, but the slot is invalidated
    and never becomes the boot image or a rollback target.
  - The key is compiled into the firmware image, so a flash dump reveals it
    (physical access is out of scope). The key is never logged or sent.
  - No transport encryption: plain HTTP over the WPA2 link.
- **Setting the key:** the owner edits `esp8266/include/wifi_config.h` (git-ignored,
  next to the WiFi credentials) and sets `#define OTA_KEY "<long random value>"`
  (for example `openssl rand -hex 32`). Agents and tools must never read that
  file. The same value goes into the `UMBREON_OTA_KEY` environment variable (or
  a key file readable only by the owner) used by `tools/esp_ota.py`. Rotating the
  key needs one OTA (or serial flash) with the old key, which ships the new key.

## First flash (serial, once)

The old single-app partition table has no second slot. The first image with the
two-OTA table must be flashed over serial (FTDI, ESP in flash mode) with a
**full** flash: bootloader, partition table, `otadata` and app. `make flash`
(= `idf.py flash`) does all of them:

```bash
cd esp8266
# an existing local sdkconfig keeps the OLD table: regenerate it first
# (move it to the Trash: gio trash -- sdkconfig) so sdkconfig.defaults applies
PATH=/tmp/esp-venv/bin:$PATH make IDF_PATH=/media/user/D/Misc/ESP8266_RTOS_SDK
PATH=/tmp/esp-venv/bin:$PATH make flash IDF_PATH=/media/user/D/Misc/ESP8266_RTOS_SDK PORT=/dev/ttyUSB1
```

which writes `0x0 bootloader.bin`, `0x8000 partition-table.bin`,
`0xd000 ota_data_initial.bin`, `0x10000 umbreon_esp_web.bin`.
The `nvs` partition stays at `0x9000` (0x4000), so saved WiFi override settings
survive. Layout:

| Name | Offset | Size |
|------|--------|------|
| nvs | 0x9000 | 0x4000 |
| otadata | 0xd000 | 0x2000 |
| phy_init | 0xf000 | 0x1000 |
| ota_0 | 0x10000 | 0xF0000 |
| ota_1 | 0x110000 | 0xF0000 |

Both slots are at the same offset modulo 1 MB (`0x10000`), so the same `.bin`
runs from either slot (the app is linked for `APP_OFFSET & 0xFFFFF`).
`OTA_KEY` must be set in `wifi_config.h` before this build, otherwise OTA stays
disabled (403).

## Updating

```bash
cd esp8266
make IDF_PATH=...                       # build the new image
UMBREON_OTA_KEY=... make ota            # or: make ota OTA_KEY_FILE=~/.umbreon_ota_key
# options: make ota OTA_HOST=192.168.4.1 OTA_IMAGE=build/umbreon_esp_web.bin
```

Join the `Umbreon` AP first. `tools/esp_ota.py` prints the WS hello line before,
uploads with progress, prints the HTTP answer, waits for the reboot and prints
the hello line after (`--expect 1.1.0` fails if that text is missing). The key
is only read from `UMBREON_OTA_KEY` or `--key-file`, never from arguments.

Raw request (any client): `POST /ota`, `Content-Length` (required, 1..999999999
digits, no chunked), `X-SHA256`, `X-OTA-Auth` (both mandatory, 64 hex digits),
body = the raw `.bin`.

### Server behaviour

1. `403` if no usable `OTA_KEY`; `400`/`401`/`411` for missing or malformed
   `Content-Length`, `X-SHA256`, `X-OTA-Auth`; `409` if an update is running.
2. `400` for length 0, `413` if the image is larger than the slot, `422` if
   the first byte is not `0xE9` (ESP image magic).
3. Before the flash is touched the running image is described in NVS (last-known-good
   record, see below), which hashes the running slot the first time (about 1 to 2 s).
   From here the flash is touched: `$STOP` is sent to the car (sticky flag, goes
   out ahead of any command), `# OTA: begin` is broadcast, **WS telemetry fan-out
   is paused** (lines from the car are discarded, WS clients' commands to the car
   are dropped, including `$` commands) so lwIP buffers are free for the upload.
   This is a deliberate trade: no telemetry during the ~30 s upload, no live
   RAM measurement either.
4. The body is read in 1 KB chunks (one 1 KB heap block plus a SHA-256 context,
   freed afterwards; nothing else is buffered) and written with `esp_ota_write`
   to the inactive slot. Each `recv` times out after 10 s and the whole upload
   after 120 s.
5. At the end: SHA-256 vs `X-SHA256` (`422` on mismatch), HMAC vs `X-OTA-Auth`
   (`403`), `esp_ota_end` (header/checksum/entry validation, `422`). Any failure
   aborts, leaves the boot slot unchanged and answers with a plain-text reason
   (`# OTA: failed: ...` is also broadcast).
   After a failure the first sector of the inactive slot is erased so partial
   bytes (which may still start with a valid magic byte) are not bootable.
6. Only then the record `PENDING` is stored in NVS, `esp_ota_set_boot_partition`
   is called, `200 OK` is sent and the chip reboots 0.5 s later.

On the car side nothing changes: the ESP reboot looks like a bridge restart.

## Self-validation and rollback

SDK 3.4 has no application rollback, so the bridge implements it
(`main/ota_logic.c`, host-tested state machine; glue in `main/ota_boot.c`):

- A freshly written image is `PENDING` (NVS namespace `ota`, key `rec`, bound
  to the slot's flash offset).
- `app_main` calls `ota_boot_init()` first: each boot of the pending image
  increments the attempt counter. The first **3** boots may run; on the **4th**
  pending boot the previous slot is made the boot slot and the chip reboots
  (the record is cleared first, so it cannot loop).
- The image becomes `VALID` when WiFi (STA or AP fallback) is up **and** the
  HTTP server has been listening continuously for 10 s
  (`OTA_VALIDATE_SOAK_MS`). It does not wait for the car (it may be off). If that
  is not reached within 120 s of boot the chip reboots, which counts as a
  failed boot.
- **The rollback target must be proven good.** NVS (`ota`/`lkg`) holds the
  last-known-good record: slot offset, image length and SHA-256. It is written
  (a) at upload start for the running validated image (hashing the whole slot
  if no matching record exists, e.g. after a serial flash) and (b) when a
  pending image validates (length and digest taken from the upload). Before a
  rollback the previous slot is re-hashed over the stored length and must equal
  the record. With no record or a different digest (aborted upload, replayed
  headers with another body, flash damage) the bridge does **not** roll back: it
  keeps running the pending image, caps the counter, logs the refusal and
  prints `# OTA: rollback refused, previous slot not verified` on the UART.
  Staying on a pending image is deliberately preferred to booting unverified
  bytes (a brick). Recovery is then over serial.
- A pending record for another slot (e.g. after a serial flash) is ignored.
- Not covered: an image that crashes before `app_main` is only protected by
  the bootloader's own header/checksum checks; a crash loop there needs the
  FTDI. Software hangs after validation are not rolled back.

## Recovery

Any state can be recovered over serial: reflash everything with
`make flash` (full flash, see above; this also resets `otadata` to slot
`ota_0`). To restore an old image keep a known-good `.bin` and its sha256.
If the FTDI is unavailable and the ESP is stuck on a bad but "valid" image,
there is no WiFi recovery.

## Heap reporting

The WS hello line, `#ESPVER` reply and the web header tooltip carry
` heap=<free>/<min-ever-free>` (bytes) after the version label. Read it before
and after traffic to see how much headroom the bridge has.
