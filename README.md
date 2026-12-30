# J1850_CAN_Bridge_BLE

C5 Corvette J1850 VPW to CAN bridge for an AIM MXG, set up from a phone. You choose the channels to read, watch them live, and record data logs on the board. It runs on the bridge board (ESP32-WROOM-32E-N8 + STM32G031K8), like `J1850_CAN_Bridge_ESP32`, with the same pins (`main/board.h`).

**Status (2026-12-29): runs on the board in the car, ignition on and engine off.** Live PCM data, CAN output without errors, and Bluetooth pairing and commands from a phone (Bluefruit Connect) work. Not tested yet: a running engine, data logs, and long Bluetooth connections.

## Connect from an iPhone
1. Power the board and open the serial console on J3 (115200 baud). At start it prints the Wi-Fi password and Bluetooth PIN. Both are made up on the first start and kept. Type `pin` to see them again.
2. On the iPhone, join the Wi-Fi network **C5 Bridge**. It has no internet, so if iOS asks, choose to stay connected.
3. Open **http://192.168.4.1** in Safari.

Safari cannot use Bluetooth, which is why the page comes over Wi-Fi. Bluetooth works for:
- **Any phone:** a Bluetooth serial app that supports the Nordic UART Service, with the text commands below. Pair with the PIN. Apps that only support HM-10 modules (service FFE0) do not work.
- **Android, Windows, Mac:** `web/index.html` opened in Chrome or Edge.

### Bluetooth with Bluefruit Connect
1. Connect to **C5 Bridge** in the app, not in the phone's Bluetooth settings.
2. Enter the PIN when the phone asks, **within about 30 seconds**. The phone remembers the pairing.
3. Open **UART** and send `status`. The reply starts with `st,`. `live 1` streams values, `live 0` stops them.

If nothing comes back, pairing did not finish: the board ignores everything until it does. Disconnect, forget **C5 Bridge** in the phone's Bluetooth settings, and connect again. The console prints `Bluetooth connected` once the PIN is accepted.

## Channels
| Setting | What it does |
|---|---|
| Off | Not requested. Its CAN bytes are 0 |
| 1 Hz | Asked for on its own about once a second. Good for temperatures |
| Fast | PCM channels are packed into DPIDs and updated every cycle |

- Changes take effect, and are saved, when you press **Apply**. Values drop out for a second or two while the DPIDs are defined again.
- A DPID holds 6 bytes and there are at most 6. Only FE and FD have been used on the car. More DPIDs mean fewer updates: in the simulation about 13 a second for the standard set (2 DPIDs; 5 to 6 on the car) and 7 with everything on (6 DPIDs).
- Fast channels that do not fit, or that the PCM refuses in a DPID, are polled one at a time.
- Six custom channels take any PCM PID (hex, 1 or 2 bytes) and are sent raw. **Scan** lists the Mode 22 PIDs the PCM answers.
- "Not tried on the car yet" marks PIDs taken from the OBD-II standard or from notes for other C5s.

The bridge can only send read requests to the car. No command can send anything else.

## CAN output
500 kbit/s, 20 Hz, all frames always sent. Load `c5_ble.dbc` in Race Studio once; it does not depend on which channels are on.

| ID | Contents |
|---|---|
| 0x600-0x603 | Engine, chassis, powertrain, airflow: same layout as `J1850_CAN_Bridge_ESP32` |
| 0x604 | Load, spark, fuel trims, knock retard |
| 0x605 | O2 sensors, accelerator pedal |
| 0x606, 0x607 | Custom 1-3, Custom 4-6 (16 bits each) |
| 0x608 | Status: channels on, DPID state, update rate, flags |

An empty channel is raw 0, so those with an offset read their lowest value (temperatures -40, fuel trims -100). The frames also carry a valid bit per channel, but `c5_ble.dbc` leaves these out.

## Data logs
- Ten rows a second with every channel that is on, stored in 6 MB of the board's flash. That is roughly 4 hours with the standard set; then the oldest logs are overwritten.
- By default a log starts when the engine runs (RPM over 300) and ends 5 seconds after it stops. **Start log** and **Stop log** work at any time.
- Changing channels starts a new log. Cutting the power loses at most the last row.
- **Download CSV** saves to Files on the iPhone. Downloads need Wi-Fi.
- The board has no clock: a log is dated only if the page was opened since power-on, before the log ended.
- **Clear all logs** hides them; the data itself stays in flash until it is overwritten.

## Commands
The same over Bluetooth, the page's WebSocket and the console, one per line: `help`, `list`, `set <key> off|slow|fast`, `set c1 fast 12B0 1`, `apply`, `cancel`, `defaults`, `get`, `live 1`, `status`, `log start|stop`, `log auto on|off`, `logs`, `logs clear`, `scan 1100 13FF`, `stop`, `pin <6 digits>`, `wifi <password>`. On the console also `pin`, `can`, `frames`, `print on|off`, `mark`.

## Build and flash
ESP-IDF v6.1.1, target esp32: `idf.py build`, then `idf.py -p COM5 flash`. The partition table differs from the other firmware, so flash everything, not only the app.

If automatic reset does not work: hold SW2 (boot), tap SW1 (reset), release SW2, flash, then tap SW1.

The STM32 must run `J1850_CAN_Bridge_STM32_UART` (device id `0x4B`).

## Tests
`test/bridge_test.cpp` runs the real main loop against a simulated car, phone and flash, and checks every CAN byte. The build line is at the top of the file. `test/test_logic.c` checks the STM32 protocol. Wi-Fi, Bluetooth, CAN hardware and flash timing are not covered.
