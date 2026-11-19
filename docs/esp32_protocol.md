# ESP32 Binary Serial Protocol Specification

## Packet Framing
`[0xAA] [MSG_ID] [LEN] [PAYLOAD (LEN bytes)] [CHECKSUM]`

- **0xAA**: Start byte sentinel.
- **MSG_ID**: 1 byte message identifier.
- **LEN**: 1 byte payload size in bytes.
- **PAYLOAD**: Binary data (Little-Endian IEEE-754 floats and standard integers).
- **CHECKSUM**: 1 byte XOR checksum = `MSG_ID ^ LEN ^ PAYLOAD[0] ^ ... ^ PAYLOAD[LEN-1]`.
