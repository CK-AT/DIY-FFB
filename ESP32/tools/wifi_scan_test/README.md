# WiFi scan test (PCB 13)

Bisects "WiFi OTA can't find any network" on PCB 13: a bare WiFi scan loop, no
FFB firmware. It prints every network it sees (signal, channel, security, BSSID,
SSID) on UART0 every 5 s. The first 3 scans use the stack's default country
setting; then it switches to AT (channels 1–13).

| Result | Meaning |
|---|---|
| `s3-core3` sees many networks incl. a 2.4 GHz hotspot next to the board | core + hardware fine → the problem is how the FFB firmware runs WiFi |
| `s3-core3` sees few/none, `s3-core2` sees many | the arduino-esp32 3.3.12 core (or its config) |
| both see few/none | the board (antenna path, supply) |
| networks appear only after the switch to AT | channels 12/13 → set the country in the FFB firmware |

## Flash (over the CH343; its DTR/RTS auto-program wiring needs no button)

```sh
cd ESP32/tools/wifi_scan_test
pio run -e s3-core3 -t upload --upload-port COMx   # COMx = the CH343 port
pio device monitor -p COMx -b 115200
```

Same board, flash and partition settings as `ESP32/[env:a6-ffb-v10-ck-at]`, so
the board's stored config (NVS) survives. Afterwards flash the FFB firmware back
(USB Flash dialog → CH343 option, "Update" = keep config).

`s3-core2` (arduino-esp32 2.0.17): building it replaces the shared framework
package (~1 GB download), and the next 3.3.12 build downloads it back.
