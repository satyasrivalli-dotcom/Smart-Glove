# SmartGlove – SPARKLE Project (BITS Pilani Dubai)

Wrist hub for the SmartGlove: ESP32 reads flex + force sensors and two IMUs,
drives 5 vibration motors, and sends data over BLE.

Mentor: Mr. Mithun Mukherjee
Haptics & PCB team: Abhilasya, Srivalli

## Folders
- firmware/ – ESP32 Arduino code (.ino)
- pcb/      – KiCad project (schematic + layout)
- docs/     – PDFs, wiring guides, 3D view
- reports/  – weekly reports

## Main ESP32 pins
| Part | Pins |
|---|---|
| Flex mux SIG | GPIO34 |
| FSR mux SIG | GPIO35 |
| Mux S0–S3 | GPIO18, 19, 23, 5 |
| I2C (IMUs 0x68, 0x69) | SDA 21, SCL 22 |
| Motors via ULN2803A (1B–5B) | GPIO25, 26, 27, 14, 13 |
| Status LED | GPIO2 |

## Status
PCB design done (DRC clean). Hardware testing on breadboard in progress.
