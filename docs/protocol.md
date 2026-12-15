# Link protocol (plant and firmware)

All multi-byte numbers are big-endian (most significant byte first). Floats are IEEE 754 32-bit.

## Frame

| Field | Size | Meaning |
|-------|------|---------|
| Sync | 1 | Always 0xA6 |
| Type | 1 | 0x01 sensor sample, 0x02 command |
| Sequence | 2 | Counter, wraps at 65535 |
| Length | 1 | Payload bytes, at most 24 |
| Payload | 0 to 24 | See below |
| CRC | 2 | CRC-16/CCITT-FALSE (polynomial 0x1021, start 0xFFFF) over all bytes before it |

## Payloads

- Sensor (plant to firmware), 12 bytes: Bx, By, Bz as float32, tesla, body frame.
- Command (firmware to plant), 17 bytes: mx, my, mz as float32 (A m^2), status (uint8: 0 ok, 1 first sample, 2 bad data), frame overruns (uint16), maximum frame jitter in ms (uint16).

## Exchange

The plant sends a sensor frame with sequence n. The firmware answers with a command frame that carries the same n.

## Receiver rules

- Ignore bytes until the sync byte.
- Drop a frame whose length field is above 24 or whose CRC is wrong.
- The C parser consumes a bad frame completely. The Python parser skips one byte and searches again, so it recovers better when bytes are lost inside a frame. A lossy link would need the C parser to do the same.