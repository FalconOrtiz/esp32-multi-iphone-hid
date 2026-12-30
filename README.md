# ESP32 multi-iPhone HID

Turn one ESP32 into a Bluetooth keyboard and pointer for **up to three iPhones at the same time**. You control it from a computer over USB, with one JSON object per line. The iPhones need no app and no jailbreak.

This README describes firmware **v3.5.0** (`"firmware":"falcon-hid-dongle/3.5.0"` in the `status` reply).

*[Resumen en español](#resumen-en-español)*

## What it solves

A stock NimBLE HID sketch handles one iPhone well and becomes unstable with two or three. These are the causes we found and how this firmware handles them:

| Symptom | Cause | Fix |
|---|---|---|
| The first iPhone drops when another one pairs | The NimBLE subscription store overflows and evicts a bond | Room for 6 bonds and 48 CCCDs in `build_opt.h`. A full store refuses the new record instead of evicting a bond; `storeOverflows` in `status` shows whether it happens |
| A phone reconnects but receives nothing | A bonded iPhone can encrypt and resubscribe *before* `onConnect` arrives, and those events were lost | The first event creates the slot, whichever event it is |
| One phone waits for another | Key holds and swipes used `delay()` | Every timed order is a job advanced with `millis()` |
| A phone's address keeps changing | iOS rotates its Bluetooth address | Orders can target the resolved identity address, which stays the same |
| The pointer falls short or a key stays held | The phones share one Bluetooth queue, and reports were dropped when it was full | 48 msys buffer blocks. The firmware waits for room and repeats the step; if it cannot send, the reply says so, and a failed release is retried until it goes out |
| Corrupted JSON on the serial port | Bluetooth callbacks printed from the other core | Callbacks queue events and only `loop()` prints |
| No reply, or input on the wrong phone, after a disconnect | A Bluetooth callback cleared the slot while `loop()` was using it | Only `loop()` changes phone state. An interrupted order answers `"peer dropped"` and never passes to the next phone in that slot |

## Status

- The multi-phone core was tested on a classic ESP32 (ESP32-D0WD-V3) with three iPhones connected. Two-second orders sent to all three finished in about 2.1 s in total, and phones reconnected after Bluetooth was turned off and on.
- The lock was tested on that same original firmware: an unknown computer could not pair and was disconnected in 5 to 8 seconds, while the paired iPhones stayed connected.
- v3.5.0 is **compile-tested** for ESP32 and ESP32-S3, but this build has not been run on hardware yet. Reports are welcome.

## Hardware

- A classic ESP32 or an ESP32-S3 board with 4 MB of flash.
- A USB data cable.

## Build and flash

Install [arduino-cli](https://arduino.github.io/arduino-cli/), then:

```bash
export ARDUINO_BOARD_MANAGER_ADDITIONAL_URLS=https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32@3.3.7
arduino-cli lib install NimBLE-Arduino@2.5.1 ArduinoJson@7.4.2

# Classic ESP32
FQBN="esp32:esp32:esp32:FlashSize=4M,PartitionScheme=huge_app"
# ESP32-S3 with native USB
# FQBN="esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,PartitionScheme=huge_app"

arduino-cli compile --clean --fqbn "$FQBN" firmware/multi_iphone_hid
arduino-cli upload --fqbn "$FQBN" -p YOUR_PORT firmware/multi_iphone_hid
```

Use `--clean` whenever you change `build_opt.h`. Without it, the cached NimBLE build keeps the old limits. Do not add comments to that file.

### Bluetooth limits

`build_opt.h` sets these NimBLE limits. The build fails if the bond and CCCD limits are not applied, and `status` reports the values in use:

| Limit | Value | Field in `status` |
|---|---|---|
| Stored pairings (bonds) | 6 | `maxBonds` |
| Stored subscriptions (CCCDs) | 48 | `maxCccds` |
| Buffer blocks for small packets (`msys_1`) | 48 | `msysBlocks` |

Up to three phones can still be connected at once. On the ESP32-S3, NimBLE-Arduino 2.5.1 ignores the compile-time buffer count, so the firmware grows that pool to 48 blocks at startup.

### Bluetooth name

To change the Bluetooth name, create `firmware/multi_iphone_hid/ble_name.h`:

```c
#define FARM_BLE_NAME "My Keyboard"
```

The old macro `HID_BLE_NAME` is ignored.

The firmware adds a suffix from the board's own address, so you can tell several boards apart, for example `My Keyboard-92fe76`. Keep the name to 11 characters or fewer: a longer one is replaced by `FarmKB`. That includes the default, `Farm Keyboard`, so a default build appears as `FarmKB-` plus the suffix.

## Prepare each iPhone

The lock is on by default, so a new board accepts no pairings until you open a pairing window. Install the host client once:

```bash
pip install -r host/requirements.txt
```

1. Open a pairing window (see [Lock and pairing](#lock-and-pairing)):

   ```bash
   python host/hid_client.py YOUR_PORT pair_window --set seconds=120
   ```

2. In **Settings → Bluetooth**, select the keyboard and pair it. Each window admits one phone, so repeat both steps for every phone.
3. For the pointer, turn on **Settings → Accessibility → Touch → AssistiveTouch**.
4. In **Settings → General → Keyboard → Hardware Keyboard**, choose the **U.S.** layout.
5. Turn off auto-correction for hardware keyboards. Otherwise iOS changes the text you send.

## Lock and pairing

The lock is **on by default**. Unknown devices cannot pair, and any device that does not prove it is a paired phone is disconnected. To pair a phone, open a pairing window over USB:

```bash
python host/hid_client.py YOUR_PORT pair_window --set seconds=120
```

- `seconds` defaults to 120 and is capped at 300. `0` closes the window.
- The window **closes automatically** as soon as one pairing completes, and the firmware emits a `pair-window-closed` event with that phone's address. A known phone reconnecting does not close it.
- If nobody pairs, the window closes when the time runs out, without an event. `pairWindow` in `status` shows whether it is open.

You can turn the lock off and back on over USB:

```bash
python host/hid_client.py YOUR_PORT lock --set enabled=false
python host/hid_client.py YOUR_PORT lock
```

The setting is saved and survives a restart. A board that saved an unlocked setting under older firmware stays unlocked until you send `lock`, so check `locked` in `status`.

## Try it

```bash
python host/hid_client.py YOUR_PORT status
python host/hid_client.py YOUR_PORT text --peer aa:bb:cc:dd:ee:ff --set text="Hello"
```

`status` lists the connected phones in `peers`. Use the `peer` value of a phone as the `--peer` option.

## Connection parameters

Following the Apple Accessory Design Guidelines R32 (section 57.6), the firmware asks each phone, 1.5 seconds after it connects, for:

- a fixed **15 ms** connection interval,
- zero peripheral latency,
- a **6 s** supervision timeout.

If the phone does not accept, the firmware retries up to three times with a 15–30 ms interval. The values actually in use appear for each phone in `status` as `connIntervalMs` and `connTimeoutMs`.

## Protocol

115200 baud, one JSON object per line, up to 1024 characters. Add an `id` (a number or a string) and the reply repeats it. Add `peer` to choose the phone. That phone stays selected for later orders without `peer`, so send `peer` every time if you use several phones.

| Order | Example |
|---|---|
| State | `{"op":"status"}` |
| Choose a phone | `{"op":"select","peer":"aa:bb:cc:dd:ee:ff"}` |
| One key | `{"op":"key","usage":4,"mods":2,"holdMs":40}` |
| Key combination | `{"op":"keys","usages":[4,5],"mods":0}` |
| Hold / let go | `{"op":"press","usage":4}` · `{"op":"release"}` |
| Text (US ASCII) | `{"op":"text","text":"Hello"}` |
| Move the pointer | `{"op":"mouse","dx":-5,"dy":10,"wheel":0}` |
| Smooth move | `{"op":"glide","dx":200,"dy":0}` |
| Swipe | `{"op":"flick","dx":0,"dy":-400}` |
| Tap at an offset from the top-left corner | `{"op":"tap","dx":200,"dy":400}` |
| Drag | `{"op":"drag","dx":0,"dy":-400}` |
| Click | `{"op":"click","button":1,"holdMs":60}` |
| Hold / release button | `{"op":"down","button":1}` · `{"op":"up"}` |
| Timed press | `{"op":"press_for","button":1,"ms":1000}` |
| Media key | `{"op":"consumer","usage":233}` |
| Show or hide the iOS keyboard | `{"op":"eject"}` |
| Abort the running order and release everything | `{"op":"reset"}` |
| Accept only known phones / any phone (unlocked only) | `{"op":"allow","peer":"aa:bb:cc:dd:ee:ff"}` · `{"op":"allow"}` |
| Lock / unlock (saved) | `{"op":"lock"}` · `{"op":"lock","enabled":false}` |
| Allow one new pairing (default 120 s, up to 300 s, 0 closes it) | `{"op":"pair_window","seconds":120}` |
| Delete one pairing, even if that phone is not connected | `{"op":"forget","peer":"aa:bb:cc:dd:ee:ff"}` |
| Name this board's group (saved, up to 32 characters) | `{"op":"group","name":"Group A"}` |
| Start advertising | `{"op":"advertise"}` |
| Disconnect the selected phone | `{"op":"disconnect"}` |
| Delete all pairings (unlocked only) | `{"op":"unpair"}` |
| Restart | `{"op":"reboot"}` |

`usage` values come from the USB HID usage tables. `mods` is a bit mask: 1 Control, 2 Shift, 4 Option, 8 Command.

- For the first 7 seconds after a phone connects, input orders return `"peer settling"` with the remaining `waitMs`.
- While a phone is busy, another input order for it returns `"peer busy"`. Wait for the reply before you send the next one. `reset` stops the running order, which answers `"aborted"`.
- If the phone disconnects during an order, the reply is `"peer dropped"`.
- Lines with `event` instead of `id` are notifications, such as `connected`, `subscribed`, `disconnected` or `pair-window-closed`.

### Typing text

By default `text` holds each key for **15 ms** and waits **15 ms** before the next one: about 30 ms per character, or 33 characters per second. You can change `holdMs` (8–40) and `gapMs` (0–250).

- A `text` order types for up to 4 seconds, roughly 130 characters at the default speed. After that it stops between characters and answers `"text budget exceeded"`. Compare `n` in the reply with the length you sent, and split long text.
- Characters outside US ASCII are skipped and listed in `skipped`.

### Drag and tap

`drag` runs a whole drag in one order: it presses the left button, waits `holdMs`, moves by `dx`/`dy`, stays still for `dwellMs` so the content does not keep scrolling, and releases. By default it starts where the pointer is. `status` reports `"dragOnce":1` when the firmware supports it.

| Field | Default | Range | Meaning |
|---|---|---|---|
| `dx`, `dy` | 0 | ±32767 | Distance to drag, in mouse counts |
| `holdMs` | 60 | 60–5000 | Pause after pressing, before moving |
| `dwellMs` | 120 | 100–150 | Pause after moving, before releasing |
| `step` | 16 | 4–24 | Largest move per report |
| `delayMs` | 15 | 8–100 | Time between reports |
| `pin` | 0 | 0–16 | Number of reports that push the pointer to the top-left corner first |
| `pinCounts` | 4000 | 1–32767 | Size of each of those reports |
| `settleMs` | 45 | 0–500 | Pause in the corner |
| `fromDx`, `fromDy` | 0 | ±32767 | Move to the starting point before pressing |

To start from a known point:

```json
{"op":"drag","pin":4,"fromDx":200,"fromDy":600,"dx":0,"dy":-400}
```

The reply includes `dx`, `dy`, `steps`, `dwellMs` and `touched`. If the move to the starting point fails, the button is not pressed.

`tap` (`"tapOnce":1` in `status`) takes `dx`, `dy`, `holdMs`, `step`, `delayMs`, `pin`, `pinCounts` and `settleMs`. It moves by `dx`/`dy` and then clicks. Its defaults differ in two places: `pin` is 4, and `delayMs` is 9 (range 4–25).

To make a retry safe, add a unique increasing `order` number and the `boot` value from `status` to `tap`, `drag`, `click` or `flick`. Each number runs at most once per boot, and repeating it returns the stored result. With more than one phone connected, a numbered order sent over USB also needs `peer`.

## Security

- By default only the USB serial port accepts orders. The Bluetooth and Wi-Fi control channels are left out of the build (see [Remote control](#remote-control-optional)). The only extra Bluetooth service is a read-only keepalive that sends a heartbeat once per second.
- Pairing uses "Just Works", so any nearby device can pair while pairing is allowed. The lock is **on** by default. During a pairing window any nearby device can take the one available pairing, so keep it short.
- While locked, `unpair`, `allow` and `wifi_set` are refused, and remote control is off even if it was built in. `status` counts the attempts in `rejectedPairings`, `rejectedStrangers` and `rejectedCommands`.
- The USB vendor and product IDs are placeholders. Do not ship products with them.

Use it only with devices you own or have permission to control, and follow the terms of the apps you use.

### Remote control (optional)

Control over Bluetooth GATT and Wi-Fi TCP is **compiled out by default**. Whoever can send orders can type on your phones, so enable it only if you need it. Create `firmware/multi_iphone_hid/secrets.h`, which git ignores, and rebuild:

```c
#define FARM_ENABLE_REMOTE_CONTROL
#define FARM_REMOTE_TOKEN "REPLACE-WITH-A-RANDOM-TOKEN"
```

The build fails if `FARM_REMOTE_TOKEN` is missing or shorter than 16 characters.

Even when built in, remote control works only while the board is **unlocked** (`{"op":"lock","enabled":false}` over USB). Unlocking also lets any nearby device pair. Locking again turns remote control off.

- **Token.** Send `{"op":"auth","token":"YOUR_TOKEN"}` once per connection, or include `token` in every order. A missing or wrong token gets `"unauthorized"`.
- **GATT.** Write one JSON order (up to 1024 bytes) to `f41c0003-7e52-4b1a-9a40-10e500000000` and subscribe to `f41c0004-7e52-4b1a-9a40-10e500000000` for replies, both in service `f41c0001-7e52-4b1a-9a40-10e500000000`. The command characteristic uses `WRITE_ENC`, and the firmware also requires an encrypted, bonded link. Input goes only to the phone that sent the order; naming another phone returns `"own peer only"`. Each reply is a single notification, so a long one such as `status` can be cut off.
- **TCP.** Turn Wi-Fi on with `{"op":"wifi_set","ssid":"YOUR_SSID","password":"YOUR_PASSWORD"}`, find the address with `{"op":"wifi_status"}`, and connect to port 7300. It serves one client at a time and drops a client that has not used `auth` within 10 seconds. TCP traffic, including the token, is not encrypted, so use it only on a trusted network.
- `lock`, `pair_window`, `forget` and `group` work only over USB. Other orders, including `unpair`, `allow`, `wifi_set` and `reboot`, are accepted remotely.

## Resumen en español

Convierte un ESP32 en teclado y puntero Bluetooth para **hasta tres iPhones a la vez**, sin app ni jailbreak. Se controla desde el ordenador por USB, con un JSON por línea. Esta guía corresponde al firmware **v3.5.0**.

1. Compila y graba el firmware con los comandos de [Build and flash](#build-and-flash). El nombre Bluetooth se cambia con `FARM_BLE_NAME` en `ble_name.h`, con 11 caracteres como máximo; por defecto aparece como `FarmKB-` más un sufijo.
2. El candado viene **activado por defecto**. Para cada iPhone, abre una ventana con `python host/hid_client.py TU_PUERTO pair_window --set seconds=120` y emparéjalo en **Ajustes → Bluetooth**. La ventana se cierra sola tras un emparejamiento.
3. Activa **AssistiveTouch**, elige el teclado físico **EE. UU.** y desactiva la autocorrección del teclado físico.
4. Prueba con `python host/hid_client.py TU_PUERTO status`.

La v3.5.0 admite 6 emparejamientos guardados, 48 CCCDs y 48 bloques msys. Pide una conexión de 15 ms con 6 s de supervisión (Apple R32), escribe con 15 ms de pulsación y 15 ms de pausa, y añade la orden `drag` para arrastrar.

Por defecto solo acepta órdenes por USB. El control remoto por GATT y TCP queda fuera de la compilación salvo que definas `FARM_ENABLE_REMOTE_CONTROL` y un `FARM_REMOTE_TOKEN` de al menos 16 caracteres en `secrets.h`. GATT exige un enlace cifrado (`WRITE_ENC`), y ambos canales exigen el token y el candado desactivado.

El núcleo se probó con tres iPhones; la v3.5.0 compila para ESP32 y ESP32-S3, pero aún no se ha probado en una placa.

## License

[MIT](LICENSE). The build uses [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) (Apache-2.0), [ArduinoJson](https://github.com/bblanchon/ArduinoJson) (MIT) and [arduino-esp32](https://github.com/espressif/arduino-esp32) (LGPL-2.1), each under its own license.
