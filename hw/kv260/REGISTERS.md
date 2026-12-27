# NightCross registers

Base address `0xA0000000`, 32-bit access only.

| Offset | Name | Access | Bits |
|---|---|---|---|
| 0x00 | ID | R | `0x4E430001` |
| 0x04 | CONTROL | W | 0 apply camera frame, 1 heartbeat, 2 fault reset |
| 0x08 | CONFIG | RW | 15:0 focal px, 16 mirror, 17 night, 18 radar from relay |
| 0x0C, 0x10 | WAITING | RW | x_min 15:0, x_max 31:16; then y_min, y_max (mm) |
| 0x14, 0x18 | CROSSING | RW | same layout as WAITING |
| 0x1C | CAMERA_FLAGS | W | 0 pedestrian request, 1 person on crossing |
| 0x20 | VALID | W | 7:0 person boxes, 15:8 vehicles |
| 0x40-0x5C | BOX[8] | W | 10:0 left, 21:11 right, 31:24 confidence |
| 0x60-0x7C | VEHICLE[8] | W | 15:0 distance mm, 31:16 speed mm/s |
| 0x80 | RADAR_RELAY | RW | write one radar byte; read FIFO level (512 deep) |
| 0x84 | STATUS | R | 5:0 lamps, 8:6 phase, 11:9 mode, 12 pending, 16:13 fault, 18:17 level, 22:19 vehicles, 26:23 queue, 29:27 tracks |
| 0x88 | ERRORS | R | 15:0 fault count, 31:16 radar errors |
| 0x8C | RADAR_FRAMES | R | good radar frames |
| 0x90 | PERSONS | R | 5:0 source, 14:6 box index, 22:15 camera-only mask |
| 0x94 | CONFIDENCE | R | 8 bits per track |
| 0x98-0xA0 | TRACK_POS[3] | R | 15:0 x mm, 31:16 y mm |
| 0xA4-0xAC | TRACK_SPEED[3] | R | 15:0 speed cm/s, 31:16 person distance mm |
| 0xB0 | FUSION_COUNT | R | completed fusion runs |

CAMERA_FLAGS, VALID, BOX and VEHICLE take effect together when CONTROL bit 0 is written.
