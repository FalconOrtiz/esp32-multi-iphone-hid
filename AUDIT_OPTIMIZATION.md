# ESP32 Multi-iPhone HID v3.4.2 — Deep Audit & Optimization Plan (Grok 4.8 Experimental)

Audited commit: `6442ff6` (`firmware/multi_iphone_hid/multi_iphone_hid.ino`, `build_opt.h`, `report_map.h`, `host/`, `README.md`).
Verified ESP32-S3 build with CI toolchain (core `3.3.7`, NimBLE `2.5.1`) + `host/` tests.

---

## P0 — Critical Stability, Multi-Peer & Security Bugs

1. **ESP32-S3 `build_opt.h` bond/CCCD limits silently overridden by `sdkconfig.h` (ELF-verified):**
   - Core 3.3.7 `sdkconfig.h` redefines `CONFIG_BT_NIMBLE_MAX_BONDS=3`, `MAX_CCCDS=8`, `MSYS1_BLOCK_COUNT=12` (confirmed in ELF: 128 B CCCD = 8 entries, 264 B bonds = 3). The 9th CCCD evicts the oldest bond!
   - **Fix:** Use `-DMYNEWT_VAL_BLE_STORE_MAX_BONDS=6`, `-DMYNEWT_VAL_BLE_STORE_MAX_CCCDS=48`, `-DMYNEWT_VAL_MSYS_1_BLOCK_COUNT=48` (guarded by `#ifndef`), read `MYNEWT_VAL` in lines 838–840 with `static_assert`, and return `BLE_HS_ENOMEM` in `onStoreStatus` (598–603) instead of evicting bonds.
2. **Disconnect races `loop()` & erases active job (`onDisconnect` line 476):**
   - `onDisconnect` overwrites the slot without locking, making `"peer dropped"` (1112–1117) dead code and leaving the host waiting until timeout (or applying a job to the next phone in that slot).
   - **Fix:** `loop()` exclusively owns `peers[]`; BLE callbacks push POD events into a FreeRTOS queue; add a per-slot generation counter.
3. **`forget` / `unpair` fail while advertising (`ble_gap_unpair` `EBUSY`):**
   - `ble_gap_unpair` returns `EBUSY` if the bond has an IRK while advertising, causing `forget` to return `"bond not found"` (1330–1332). Lines 1278–1281 also block forgetting a disconnected phone.
   - **Fix:** Exclude `forget` and `allow` from peer routing; stop advertising → unpair → resume advertising.
4. **Stuck keys / mouse buttons on failed release:**
   - If a release notify fails (1123, 1130, 1137, 1165, 1200, 1241, 1849), local state is already zeroed and never retried. `reset` (1502–1511) does not cancel active jobs; `glide` (1585) mutates buttons before checking busy; `press`/`down`/`mouse` sneak in during a job.
   - **Fix:** Per-peer `pending_release` retry flag until notify succeeds; `reset` aborts active job cleanly.
5. **Unauthenticated remote channels + `secrets.h` not in `.gitignore`:**
   - GATT `f41c0003` (1727–1729) accepts unencrypted writes; TCP `7300` (1806–1831) accepts any LAN client.
   - **Fix:** Compile out remote channels by default, require `WRITE_ENC` + token when enabled, restrict BLE to own peer, add `secrets.h` to `.gitignore`.
6. **`README.md` contradicts v3.4.2:**
   - Claims no wireless control (24, 130, 147), lock disabled by default (69, 131, 144, actually enabled at 93/1740), and documents `HID_BLE_NAME` (55) instead of `FARM_BLE_NAME`.

---

## P1 — HID Timing, Speeds, BLE Intervals & Protocol

- **BLE Connection Params (line 1868):** Currently `15–30 ms`, latency `0`, supervision `4 s`. Apple R32 (57.6) requires `6–18 s`. **Fix:** Request `(12, 12, 0, 600)` (15 ms, 6 s) with fallback `(12, 24, 0, 600)` and up to 3 retries.
- **HID Report Pacing:** `glide`/`tap` use `9 ms`, `flick` `8 ms` (min `4 ms`); each notify consumes 2 mbufs. **Fix:** Pace 1 report per connection interval with per-peer credit.
- **Text Typing Speed & Safety:** Currently `52 ms/char` (~19 char/s, ~75 chars in 4 s limit, can cut mid-phase leaving key stuck at 1143). **Fix:** `15 ms` hold + `15 ms` gap (~33 char/s), optional rollover, check timeout only between characters.
- **`tap` Homing & Native `drag`:** Homing reports fire back-to-back without pause (1208–1216) and default `pin=0`. **Fix:** Space homing by 1 interval, default `pin=4`, add native `drag` with `100–150 ms` pre-release dwell.
- **TX Power (line 1682):** `setPower(ESP_PWR_LVL_P9)` expects dBm (gives +12 dBm on S3, +6 on ESP32). **Fix:** `setPower(9)`.
- **BLE Response Fragmentation (864, 1023):** Truncated at 512 B / MTU-3 (367 B). Fragment responses and track sender in queue.
- **Serial UART & Queue:** Lines > 1024 B silently split (1795); TX buffer `0` blocks `status`. **Fix:** TX buffer `4096`, `460800` baud, cap commands per `loop()` tick; preserve `id` `0`/negative/string and include `id` on `bad json`.
- **Other P1:** `wol` (738) blocks up to 12 s under 5 s watchdog; `allow` (1410–1412) ignores errors & doesn't restart advertising; `pair_window` doesn't auto-close after first pair; `onDisconnect` (479) always reassigns `activePeer`; host CLI timeout/id/boolean coercion fixes.

---

## P2 — Polish & Modularity

- Advertising `20 ms` for 30 s then `152.5 ms` (`0xF4`), restarting adv to apply.
- `readyFor` requires encryption; ghost-slot reconciliation.
- `WiFi.persistent(false)` + write NVS only on change.
- Validate HID usage against `0x65` / `0x3FF`, bump `kVersion` (`0x0302`).
- Split `.ino` into modules + shared protocol schema test in CI.
