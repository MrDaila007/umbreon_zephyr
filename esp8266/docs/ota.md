# WiFi firmware update (OTA)

The bridge can replace its own firmware over the AP, without the FTDI cable,
after one initial serial flash. Image: `build/umbreon_esp_web.bin` (about
520 KB; each slot is 0xF0000 = 960 KB).

## Threat model

- The AP is WPA2-protected, but anyone who knows the AP password is on the
  network and can reach `POST /ota`. Uploads are therefore **authenticated with
  a separate shared key** (`OTA_KEY`): `X-OTA-Auth = HMAC-SHA256(OTA_KEY,
  nonce || sha256(image))`, where the nonce comes from `GET /ota/nonce`.
  Without the key nobody can make the ESP boot a new image.
- **Replay is closed.** The device keeps exactly one outstanding nonce (16
  bytes from `esp_fill_random`). It expires after 30 s and is consumed by the
  first upload attempt that presents it, whether that attempt succeeds, fails
  auth, is refused with 409 or aborts. A captured header set (`X-SHA256`,
  `X-OTA-Nonce`, `X-OTA-Auth`) is useless for a second request, and cannot be
  used to stop the car or erase flash. A wrong nonce value does not burn the
  outstanding one.
- Fail closed: while `OTA_KEY` is missing, empty, or still the placeholder
  `CHANGE-ME-OTA-KEY`, `/ota` and `/ota/nonce` answer `403` and nothing is
  touched. If the OTA state in NVS is unreadable they answer `503` (see
  Self-validation).
- The headers are authenticated **before anything is touched**: right after
  parsing, the nonce must be the live one and `HMAC(OTA_KEY, nonce || X-SHA256)`
  must equal `X-OTA-Auth` (constant-time), otherwise `403` and no state
  changes (no `$STOP`, no telemetry pause, no flash erase, no partition
  lookup). The body is then bound to the authenticated `X-SHA256` by comparing
  it with the SHA-256 computed from the received bytes (constant-time) before
  `esp_ota_end` and before the boot slot is switched.
- Uploads are refused (`409`) while the running image is still `PENDING`, so
  the only known-good slot can never be overwritten.
- Accepted limits (decided, not oversights):
  - **Downgrade is still possible for a key holder.** There is no monotonic
    version in the signed data: whoever has `OTA_KEY` can sign and upload any
    older image. That needs the key, so it is a trust decision, not an attack
    by an AP member.
  - An AP member can still invalidate the outstanding nonce by calling
    `GET /ota/nonce` (only one nonce exists and a new one replaces it), so a
    legitimate upload can fail with `403` and has to be retried. Issuing is
    rate-limited globally to one nonce per second (`429`, `Retry-After: 1`), so a
    flood cannot keep replacing it, and the replace semantics mean nobody can hold
    the only nonce for its 30 s. The tool retries a `429`. The limiter reduces
    nonce flooding but does not remove it: an attacker on the AP who polls once
    per second can still make legitimate uploads fail and force retries. This is
    denial of service only, never a way to flash. The nonce itself is SHA-256 over three RNG reads, the tick counter and
    the previous nonce, truncated to 16 bytes.
  - The key is compiled into the firmware image, so a flash dump reveals it
    (physical access is out of scope). The key is never logged or sent.
  - No transport encryption: plain HTTP over the WPA2 link.
- **Setting the key:** the owner edits `esp8266/include/wifi_config.h` (git-ignored,
  next to the WiFi credentials) and sets `#define OTA_KEY "<long random value>"`
  (for example `openssl rand -hex 32`). Agents and tools must never read that
  file. The same value goes into the `UMBREON_OTA_KEY` environment variable (or
  a key file readable only by the owner; the tool warns if it is group/world
  readable) used by `tools/esp_ota.py`. Rotating the key needs one OTA (or serial
  flash) with the old key, which ships the new key.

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

**Then erase the NVS region once** (verified on hardware 2026-12-15):

```bash
python esptool.py -p /dev/ttyUSB1 erase_region 0x9000 0x4000
```

The old single-app table had `nvs` at `0x9000` with size `0x6000`; the two-OTA
table shrinks it to `0x4000` and puts `otadata` at `0xd000` over the old NVS
tail. The truncated NVS has no free page, and the SDK startup code
(`esp_mac_init()`, before `app_main`) asserts on `ESP_ERR_NVS_NO_FREE_PAGES`
(`Init NVS error=4365`), so the ESP boot-loops at 74880 baud. Saved NVS data
(WiFi override settings) is lost by this migration; take a full backup first
(`esptool.py read_flash 0 0x200000 backup.bin`). Layout:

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

## Before the first flash: backup and secrets

Take a full backup first (`esptool.py read_flash 0 0x200000 backup.bin`). **The
backup contains the WiFi password(s) and the OTA key** (both are compiled into
the image, and NVS holds saved WiFi settings). Keep it out of git (`*.bin` is
ignored here, but do not rely on that), do not attach it to tickets or chats and
do not share it. The same applies to any `build/*.bin` made from your local
`wifi_config.h`.

**Never leave the FTDI attached when you test the car link.** It is wired to the
same UART0 lines as the car: `$GET` over WiFi gets no reply (T-20261214-02: no reply with the FTDI attached;
T-20261214-03: `$GET` returned the full `$CFG` after the FTDI was removed).
Attach it only to flash or recover, then unplug it.

## Updating

```bash
cd esp8266
make IDF_PATH=...                       # build the new image
UMBREON_OTA_KEY=... make ota            # or: make ota OTA_KEY_FILE=~/.umbreon_ota_key
# options: make ota OTA_HOST=192.168.4.1 OTA_IMAGE=build/umbreon_esp_web.bin
```

Join the `Umbreon` AP first. `tools/esp_ota.py` prints the WS hello line before,
uploads with progress, prints the HTTP answer, waits for the reboot and prints
the hello line after. It **fails if the version label after the reboot equals
the one before** (that means a rollback or an unchanged image) unless
`--expect <text>` is given (then that text must appear) or `--allow-same` is
passed. Socket timeout is 120 s (the first upload hashes the running slot and
erases the target). The key is only read from `UMBREON_OTA_KEY` or `--key-file`,
never from arguments, and is never printed.

### Watching the update (`#OTASTATE`)

Open a WebSocket to `ws://192.168.4.1:81/` and send `#OTASTATE` (any client that
speaks WS works, for example the web UI debug console). The bridge answers that
client only:

```text
# OTA: boot rst=2 intent=1 attempts=1 state=1 slot=0x110000
```

Read it as: `state=1` pending (not yet validated), `attempts` counted boots of
this pending image, `slot` the running slot (`0x10000` = ota_0, `0x110000` =
ota_1), `intent=1` the last restart was a deliberate software restart. After
about 10 s of healthy WiFi and HTTP the state becomes `0` (valid). Verified
sequence on hardware (T-20261215-03): a broken image booted three times
(`attempts=1/2/3`, about 2 min apart), then the bridge was back on the old slot
with `state=0`. While an upload is running the query is dropped; the
`# OTA: begin|ok, rebooting|failed: ...` lines are broadcast instead. With the
FTDI attached the same line is on the UART banner at 74880 baud (capture was
unreliable, T-20261215-03, so prefer `#OTASTATE`).

Raw protocol (any client):

1. `GET /ota/nonce` returns 32 hex digits (16 random bytes), valid 30 s.
2. `POST /ota` with `Content-Length` (required, 1..999999999, no chunked),
   `X-SHA256` (64 hex), `X-OTA-Nonce` (32 hex, from step 1), `X-OTA-Auth` (64 hex,
   `HMAC-SHA256(OTA_KEY, nonce_bytes || sha256_bytes)`), body = the raw `.bin`.

The largest accepted image is slot size minus 1 (0xEFFFF): `esp_ota_begin`
erases `(len / 4096 + 1) * 4096` bytes, so a length equal to the slot size is
refused with `413` before anything is touched.

### Server behaviour

1. `400`/`401`/`411` for missing or malformed `Content-Length`, `X-SHA256`,
   (`431` for incomplete or oversized request headers),
   `X-OTA-Auth`. Then the gate: `403` no usable `OTA_KEY`, `503` OTA state
   unreadable, `403` nonce missing/expired/reused, `403` bad auth, `409` running
   image still pending or another update running.
2. `400` for length 0, `413` if `(len/4096+1)*4096` exceeds the slot, `422` if
   the first byte is not `0xE9` (ESP image magic).
3. Before the flash is touched the running image is described in NVS (last-known-good
   record, see below), which hashes the running slot the first time (about 1 to 2 s).
   From here the flash is touched. In this order: `g_ota_active` is set (the WS
   task stops enqueueing commands, the UART task sends nothing but `$STOP`), the
   command queue is flushed, then `$STOP` is sent and **re-asserted about every
   second for the whole upload** by the UART task; `# OTA: begin` is announced and
   **WS telemetry fan-out is paused** (lines from the car are discarded, WS
   clients' commands to the car are dropped, including `$` commands) so lwIP
   buffers are free for the upload.
   This is a deliberate trade: no telemetry during the ~30 s upload, no live
   RAM measurement either.
4. The body is read in 1 KB chunks (one 1 KB heap block plus a SHA-256 context,
   freed afterwards; nothing else is buffered) and written with `esp_ota_write`
   to the inactive slot. Each `recv` times out after 10 s and the whole upload
   after 120 s.
5. At the end: SHA-256 of the received bytes vs the authenticated `X-SHA256`
   (`422` on mismatch), then `esp_ota_end` (header/checksum/entry validation,
   `422`). Any failure
   aborts, leaves the boot slot unchanged and answers with a plain-text reason
   (`# OTA: failed: ...` is also broadcast).
   After a failure the first sector of the inactive slot is erased so partial
   bytes (which may still start with a valid magic byte) are not bootable.
6. Only then the record `PENDING` is stored in NVS, `esp_ota_set_boot_partition`
   is called, `200 OK` is sent and the chip reboots 0.5 s later.

Status lines (`# OTA: begin`, `ok, rebooting`, `failed: ...`, stack
measurements) are queued to the WS task, which is the only task that writes to
WS clients. Error replies are half-closed (`shutdown(SHUT_WR)`) and the unread
request bytes are drained for up to 1 s / 4 KB before `close`, so an early 4xx is
not lost to a TCP reset.

Stack measurement: after an upload (success or failure) and after validation
the bridge announces `# OTA: stack http min free N bytes` / `stack ota_val ...`
to WS clients only (never to the car's UART; this SDK counts task stacks in
bytes). Use them to decide whether `STACK_HTTP` (4096) and `STACK_OTA_VALIDATE`
(3072) can shrink or must grow.

On the car side nothing changes: the ESP reboot looks like a bridge restart.

## Self-validation and rollback

SDK 3.4 has no application rollback, so the bridge implements it
(`main/ota_logic.c`, host-tested state machine; glue in `main/ota_boot.c`):

- A freshly written image is `PENDING` (NVS namespace `ota`, key `rec`, bound
  to the slot's flash offset).
- `app_main` calls `ota_boot_init()` first: each *counted* boot of the pending
  image increments the attempt counter. The first **3** boots may run; on the
  **4th** the previous slot is made the boot slot **first**, then the chip
  reboots. The record is deliberately not rewritten before the switch: it still
  says `PENDING` for the slot being left, and the boot of the other slot reads
  that as stale (target slot != running slot) and clears it. A reset between the
  switch and the reboot is therefore harmless, and a bad image can never end up
  marked `VALID`. If the switch fails, the record stays `PENDING` with the counter
  at the maximum and the image keeps running (no reboot loop).
- **Every boot of a pending image is counted at start**, whatever the reset
  reason, so a bad image that browns out the rail still rolls back after 3 boots.
  **ESP8266 caveat (found on hardware):** `esp_restart()` is reported by the
  chip as an *external* reset (ROM `rst cause:2`), and the SDK's
  `get_reset_reason()` ignores the software hint, so `esp_reset_reason()` returns
  `ESP_RST_EXT` for our own restarts too. Reset reason alone therefore cannot
  separate "we restarted" from "power/reset pin". Fix: every restart in this
  firmware goes through `ota_restart(kind)`, which first writes a **restart-intent
  marker** to RTC no-init RAM (`.rtc_noinit`: magic, kind, inverse of magic, so
  power-on garbage is never valid). `ota_boot_init` reads and clears it on every
  boot. Marker valid: an intentional software restart, always a counted boot and
  never refunded (validation timeout, store-exhausted, rollback, OTA reboot,
  credential change). No marker: power-on, reset pin (`EXT`) and brownout are
  **refunded** by the validation task if that boot stays up 30 s
  (`OTA_POWER_REFUND_MS`); panic and watchdog resets stay counted. A fast crash
  loop never reaches 30 s; a user switching the car off after minutes of uptime
  does not burn attempts. The classification is the pure `ota_classify_boot`.
- **Boot diagnostic:** the UART banner and the `#OTASTATE` reply (WS, answered by
  the bridge, never forwarded; the car ignores `# ` lines from the ESP) carry
  `# OTA: boot rst=<esp_reset_reason int> intent=<0|1> state=<0 valid|1 pending>
  attempts=<n> slot=0x<offset>` (` bad` appended when the OTA record is unreadable).
- The image becomes `VALID` when WiFi (STA connected with an IP, or the AP
  started; read live from `wifi_manager_is_up()`) **and** the HTTP server
  (listening socket bound, cleared if `listen` fails) have held continuously for
  10 s (`OTA_VALIDATE_SOAK_MS`); a drop restarts the soak. It does not wait for the
  car (it may be off). If that is not reached within 120 s of boot the chip
  reboots, which counts as a failed boot; the timeout only applies while not
  ready, never in the middle of a soak. Writing `VALID` is retried at most
  `OTA_VALIDATE_STORE_RETRIES` (10) times, logging only the first failure and the
  last; then the chip restarts so the boot is counted and rollback stays
  possible. On validation `VALID` is stored first,
  then the lkg record (power loss in between leaves lkg describing the old slot,
  which is harmless: no rollback is pending, and the next upload re-describes
  the running image).
- **Fail closed on NVS, with self-heal.** Both NVS records start with a layout
  version byte (`OTA_REC_VERSION` = 1). A record of another size or version
  (old/future layout, truncation) or with garbage contents is discarded
  explicitly (`ota_rec_parse`); it is never read as `VALID`. The bridge then
  attempts no rollback and marks nothing valid, and `/ota`, `/ota/nonce` answer
  `503`, **until the running image passes the normal validation soak** (WiFi + HTTP
  for 10 s): only then is the record overwritten with `VALID` and the lockout
  cleared (`# OTA: state repaired`). If the soak never passes, OTA stays off for
  that boot. A bad or other-layout lkg record is dropped the same way: it never
  matches, rollback is refused and the next upload recomputes it. `nvs_flash_init`
  errors in `ota_boot_init` (`NO_FREE_PAGES`, `NEW_VERSION_FOUND`, ...) cannot be
  healed (nothing can be written): they are not "fixed" by erasing NVS and
  disable OTA for that boot. "No record yet" (never written) is distinct and
  normal. Manual repair if ever needed: erase the NVS partition over serial
  (`esptool.py erase_region 0x9000 0x4000`, which also drops saved WiFi override
  settings) and reboot. (`wifi_manager_init` keeps its pre-existing
  erase-on-`NO_FREE_PAGES`, since WiFi needs NVS; it would wipe the OTA record,
  which only removes the rollback target.)
- **The rollback target must be proven good.** NVS (`ota`/`lkg`) holds the
  last-known-good record: slot offset, image length and SHA-256. It is written
  (a) at upload start for the running validated image (hashing the whole slot
  if no matching record exists, e.g. after a serial flash) and (b) when a
  pending image validates (length and digest taken from the upload). Before a
  rollback the previous slot is re-hashed over the stored length and must equal
  the record. With no record or a different digest (aborted upload, replayed
  headers with another body, flash damage) the bridge does **not** roll back: it
  keeps running the pending image, caps the counter, logs the refusal and
  prints the actual cause on the UART boot banner: `# OTA: rollback refused,
  previous slot not verified` or `# OTA: rollback failed, boot switch error`.
  If such an image never validates it restarts every 120 s, which is accepted.
  Staying on a pending image is deliberately preferred to booting unverified
  bytes (a brick). Recovery is then over serial.
- A pending record for another slot (e.g. after a serial flash) is ignored.
- **Accepted fail-closed limit:** a corrupt or unreadable boot record combined
  with an image that crashes before it passes its soak leaves no counter and no
  rollback (self-heal needs the soak to pass first). The result can be a boot loop
  that only a serial flash (full `make flash`, plus an NVS erase if needed)
  recovers. Booting an unverified slot instead was judged worse.
- **WiFi that never comes up.** The soak needs `wifi_manager_is_up()`. In our
  `wifi_manager`, AP mode counts as up: it is set when the AP starts, and
  `CFG_MODE_STA` falls back to the AP after both STA attempts time out, so a
  pending image with unreachable STA networks still validates through the AP. It
  is only "never up" if WiFi init itself fails (that aborts and resets, a counted
  boot) or if an established STA link drops and is not restored within 120 s (there
  is no AP fallback after the initial connection): the validation timeout then
  restarts the chip, and after 3 such boots the image rolls back.
- If the boot-time attempt-counter write fails (NVS not writable), exhausted
  validation write retries do not restart (a restart would loop without ever
  rolling back); the image stays up. The 30 s power-boot refund is skipped when
  a rollback was refused or its switch failed, and when the attempts were already
  at the maximum at boot, so a needed rollback retry is not delayed by a boot.
- Not covered: an image that crashes before `app_main` (so before
  `ota_boot_init` can count anything) is only protected by the bootloader's own
  header/checksum checks; a crash loop there needs the FTDI. Software hangs after
  validation are not rolled back.

## Recovery

Order of preference: WiFi OTA, then flashing through the car's RP2350
(`make esp-flash-rp` from the car repo root, optional, two wires, bench
firmware only, not soldered and never run on hardware as of 2026-12-15, see
[../../docs/esp-flash-via-rp.md](../../docs/esp-flash-via-rp.md)), then the FTDI
on the ESP USB/UART. The reasoning is in
[ADR-006](../../docs/decisions/ADR-006%20ESP%20firmware%20update%20paths.md).

Any state can be recovered over serial: reflash everything with
`make flash` (full flash, see above; this also resets `otadata` to slot
`ota_0`). To restore an old image keep a known-good `.bin` and its sha256.
If the FTDI is unavailable and the ESP is stuck on a bad but "valid" image,
there is no WiFi recovery.

## Heap reporting

The WS hello line, `#ESPVER` reply and the web header tooltip carry
` heap=<free>/<min-ever-free>` (bytes) after the version label. Read it before
and after traffic to see how much headroom the bridge has.
