---
tags: [decision, esp8266, security, operations]
date: 2026-12-15
status: accepted
decided_by: "owner, 2026-12-15 (the flash-via-RP path is accepted as the backup but stays untested until GP20/GP21 are soldered, see Q13)"
---

# ADR-006: ESP firmware update paths (WiFi OTA primary, flash via RP as backup, FTDI as recovery)

## Context

The ESP8266 bridge sits inside the car. Updating it over its USB-UART (FTDI) needs access to the board and, while the FTDI is attached, it blocks the car link: the FTDI shares the ESP UART, so the car gets no replies (T-20261214-02, -03). Three update paths were built on 2026-12-14 and 2026-12-15: authenticated WiFi OTA (UMB-69), flashing through the car's RP2350 (UMB-70) and the existing FTDI route. Journal: [[journal/2026-12-15]] Steps 25 to 29.

## Decision

Order of preference:

1. **WiFi OTA is the normal path.** `make ota` in `esp8266/` uploads to the inactive of two slots (`ota_0`, `ota_1`, 0xF0000 each). Uploads are authenticated with `OTA_KEY` (HMAC-SHA256 over a single-use 30 s nonce and the image SHA-256). A new image must pass a self-check (WiFi and HTTP up for 10 s) within 3 boots or the bridge rolls back to the previous slot, if that slot still matches its stored SHA-256. Verified on hardware: upload, auth rejects, rollback (after a fix), and an upload with the car attached (T-20261215-02, -03, -04). Details: `esp8266/docs/ota.md` (repo file outside the vault).
2. **Flash through the RP2350 is the backup** when the ESP USB is not reachable. Two wires (GP20 -> `RST`, GP21 -> `D3`), bench firmware only, UART0 commands `$ESPFLASH` / `$ESPRST`, `make esp-flash-rp`. The race build contains only the released-pin init. **Not soldered and never run on hardware** (Open questions Q13, Q14). See [[esp-flash-via-rp]].
3. **FTDI is the recovery and first-flash path**: the first flash of the two-OTA layout, a bad image that is still "valid", a boot loop before `app_main`, a corrupt OTA record. It must be unplugged afterwards.

The first flash with the two-OTA table is a full serial flash plus a one-time NVS erase (`erase_region 0x9000 0x4000`), verified on hardware (T-20261215-01).

## Threat model (summary)

- Anyone who knows the AP password is on the network and can reach `POST /ota`; the AP password alone must not allow a flash. Hence the separate `OTA_KEY`; without a real key OTA answers 403.
- Headers are authenticated before anything is touched (no `$STOP`, no erase). The nonce is single-use and expires in 30 s, so a captured request cannot be replayed. The body is bound to the authenticated SHA-256.
- A pending (unvalidated) image is never overwritten (409), and rollback only goes to a slot whose hash was verified, so a bad update cannot brick the only known-good image.
- During an upload the car gets `$STOP`, re-asserted about every second; verified in T-20261215-04.
- The flash-via-RP path is UART0 only (never over WiFi) and bench-only; it refuses to start unless the car is idle and keeps the car neutral during the session.

## Accepted risks (decided, not oversights)

- **Downgrade by a key holder:** the signed data has no monotonic version, so whoever has `OTA_KEY` can upload an older image.
- **Nonce denial of service:** an AP member can invalidate the outstanding nonce (one per second at most, `429` otherwise) and make a legitimate upload retry. Never a way to flash.
- **Key in the image:** `OTA_KEY` and the WiFi password are compiled in, so a flash dump reveals them. Physical access is out of scope. **Flash backups are therefore secrets: never commit or share them.**
- **No transport encryption:** plain HTTP over the WPA2 link.
- **No WiFi recovery from a bad but valid image,** or from a crash before `app_main`, or from a corrupt OTA record combined with a crash before the soak: only the FTDI recovers it. Software hangs after validation are not rolled back.
- **A pending image that never validates restarts every 120 s** until the third counted boot rolls it back.
- The ESP8266 reports its own `esp_restart()` as an external reset; rollback therefore relies on an RTC restart-intent marker (found on hardware, T-20261215-03).

## Alternatives and cost

- **FTDI only:** simple, but needs physical access and blocks the car link while attached. Kept as recovery.
- **Unauthenticated or AP-password-only OTA:** rejected; any AP member could flash the bridge.
- **Flash via RP as the primary path:** rejected; it needs wires, a bench firmware, is slow (115200 baud, about 1 minute per image) and is unverified.
- **Signed images with a public key (no shared secret in the image):** not done; costs a crypto library and key management on a 80 KB RAM chip. Revisit if downgrade or key extraction becomes a concern.

## Open items

Q13 (solder and verify the RP path), Q14 (idle timeout), Q15 (`ESP_VERSION` bump) in [[Open questions]].

Related: [[Home]], [[esp-flash-via-rp]], [[hardware]], [[journal/2026-12-15]], [[testing/Test log]], [[testing/Firmware versions]], [[decisions/ADR-002 Safety policy]]
