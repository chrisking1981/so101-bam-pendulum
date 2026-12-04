# Biped v4 servo tools (Seeed bus servo boards, 1 Mbaud)

Run with `uv run --no-project --python 3.12 --with feetech-servo-sdk --with pyserial python <script> ...`.

- `scan.py PORT` — read-only: ID, position, voltage, temperature, torque, homing offset of IDs 0–20.
- `watch.py PORT SECONDS` — read-only: prints which of IDs 1, 3, 4, 5 move while you move a joint by hand (edit `ids` for the 12 V bus).
- `zero_all.py PORT 1,2,3` — EEPROM write: sets each servo's homing offset (reg 31, sign bit 11) so the current pose reads 2048. Torque must be off. Every write is retried and read back.

2026-12-04 as built: 12 V board (STS3215 hip roll / knee / ankle) IDs 1–6; 5 V board: left yaw ID 5, left hip pitch ID 3, right yaw ID 4, right hip pitch ID 1. All zeroed with the robot standing straight.
