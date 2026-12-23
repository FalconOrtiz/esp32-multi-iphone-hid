# ESP32 multi-iPhone HID

Turn one ESP32 into a Bluetooth keyboard and pointer for **up to three iPhones at the same time**. You control it from a computer over USB, with one JSON object per line. The iPhones need no app and no jailbreak.

*[Resumen en español](#resumen-en-español)*

## What it solves

A stock NimBLE HID sketch handles one iPhone well and becomes unstable with two or three. These are the causes we found and how this firmware handles them:

| Symptom | Cause | Fix |
|---|---|---|
| The first iPhone drops when another one pairs | The NimBLE subscription store overflows and evicts a bond | Larger limits in `build_opt.h`; `storeOverflows` in `status` shows whether it happens |
| A phone reconnects but receives nothing | A bonded iPhone can encrypt and resubscribe *before* `onConnect` arrives, and those events were lost | The first event creates the slot, whichever event it is |
| One phone waits for another | Key holds and swipes used `delay()` | Every timed order is a job advanced with `millis()` |
| A phone's address keeps changing | iOS rotates its Bluetooth address | Orders can target the resolved identity address, which stays the same |
| The pointer falls short or a key stays held | The phones share one Bluetooth queue, and reports were dropped when it was full | The firmware waits for room and repeats the step; if it cannot send, the reply says so |
| Corrupted JSON on the serial port | Bluetooth callbacks printed from the other core | Callbacks queue events and only `loop()` prints |

## Status

- The multi-phone core was tested on a classic ESP32 (ESP32-D0WD-V3) with three iPhones connected. Two-second orders sent to all three finished in about 2.1 s in total, and phones reconnected after Bluetooth was turned off and on.
- The lock was tested on that same original firmware: an unknown computer could not pair and was disconnected in 5 to 8 seconds, while the paired iPhones stayed connected.
- This public version removes the wireless control features of the original firmware. It is **compile-tested** for ESP32 and ESP32-S3, but this exact build has not been run on hardware yet. Reports are welcome.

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

To change the Bluetooth name, create `firmware/multi_iphone_hid/ble_name.h`:

```c
#define HID_BLE_NAME "My Keyboard"
```

The firmware adds a suffix from the board's own address, so you can tell several boards apart.

## Prepare each iPhone

1. In **Settings → Bluetooth**, select the keyboard and pair it. Pair the phones one at a time.
2. For the pointer, turn on **Settings → Accessibility → Touch → AssistiveTouch**.
3. In **Settings → General → Keyboard → Hardware Keyboard**, choose the **U.S.** layout.
4. Turn off auto-correction for hardware keyboards. Otherwise iOS changes the text you send.

## Lock it

Pair all your phones first, then turn the lock on:

```bash
python host/hid_client.py YOUR_PORT lock
```

Unknown devices can no longer pair, and any device that does not prove it is a paired phone is disconnected. The lock is saved and survives a restart. To add a phone later, open a pairing window for two minutes:

```bash
python host/hid_client.py YOUR_PORT pair_window --set seconds=120
```

## Try it

```bash
pip install -r host/requirements.txt
python host/hid_client.py YOUR_PORT status
python host/hid_client.py YOUR_PORT text --peer aa:bb:cc:dd:ee:ff --set text="Hello"
```

`status` lists the connected phones in `peers`. Use the `peer` value of a phone as the `--peer` option.

## Protocol

115200 baud, one JSON object per line. Add an `id` (a positive integer) and the reply repeats it. Add `peer` to choose the phone. That phone stays selected for later orders without `peer`, so send `peer` every time if you use several phones.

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
| Click | `{"op":"click","button":1,"holdMs":60}` |
| Hold / release button | `{"op":"down","button":1}` · `{"op":"up"}` |
| Timed press | `{"op":"press_for","button":1,"ms":1000}` |
| Media key | `{"op":"consumer","usage":233}` |
| Show or hide the iOS keyboard | `{"op":"eject"}` |
| Release everything | `{"op":"reset"}` |
| Accept only known phones / any phone | `{"op":"allow","peer":"aa:bb:cc:dd:ee:ff"}` · `{"op":"allow"}` |
| Lock / unlock (saved) | `{"op":"lock"}` · `{"op":"lock","enabled":false}` |
| Allow new pairings for a while (up to 300 s, 0 closes it) | `{"op":"pair_window","seconds":120}` |
| Delete one pairing | `{"op":"forget","peer":"aa:bb:cc:dd:ee:ff"}` |
| Start advertising | `{"op":"advertise"}` |
| Disconnect the selected phone | `{"op":"disconnect"}` |
| Delete all pairings | `{"op":"unpair"}` |
| Restart | `{"op":"reboot"}` |

`usage` values come from the USB HID usage tables. `mods` is a bit mask: 1 Control, 2 Shift, 4 Option, 8 Command.

- While a phone is busy, another timed order for it returns `"peer busy"`. Wait for the reply before you send the next one.
- A `text` order types for up to 4 seconds. Compare `n` in the reply with the length you sent, and split long text.
- Characters outside US ASCII are skipped and listed in `skipped`.
- Lines with `event` instead of `id` are notifications, such as `connected`, `subscribed` or `disconnected`.

## Security

- Only the USB serial port accepts orders. There is no Wi-Fi or Bluetooth control channel. If you add one, require authentication: whoever can send orders can type on every paired phone.
- Pairing uses "Just Works", so any nearby device can pair while a slot is free. The lock is **off** on a new board: pair your phones, then send `lock`. During a pairing window any nearby device can pair, so keep it short.
- While locked, `unpair` and `allow` are refused. `status` counts the attempts in `rejectedPairings` and `rejectedStrangers`.
- The USB vendor and product IDs are placeholders. Do not ship products with them.

Use it only with devices you own or have permission to control, and follow the terms of the apps you use.

## Resumen en español

Convierte un ESP32 en teclado y puntero Bluetooth para **hasta tres iPhones a la vez**, sin app ni jailbreak. Se controla desde el ordenador por USB, con un JSON por línea.

1. Compila y graba el firmware con los comandos de [Build and flash](#build-and-flash).
2. Empareja cada iPhone en **Ajustes → Bluetooth**, de uno en uno.
3. Activa **AssistiveTouch**, elige el teclado físico **EE. UU.** y desactiva la autocorrección del teclado físico.
4. Cierra el candado con `python host/hid_client.py TU_PUERTO lock`: desde entonces solo entran los teléfonos ya emparejados. Para añadir otro, usa `pair_window`.
5. Prueba con `python host/hid_client.py TU_PUERTO status`.

Solo acepta órdenes por USB. El núcleo se probó con tres iPhones; esta versión pública compila para ESP32 y ESP32-S3, pero aún no se ha probado en una placa.

## License

[MIT](LICENSE). The build uses [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) (Apache-2.0), [ArduinoJson](https://github.com/bblanchon/ArduinoJson) (MIT) and [arduino-esp32](https://github.com/espressif/arduino-esp32) (LGPL-2.1), each under its own license.
