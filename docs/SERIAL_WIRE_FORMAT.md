# MEIC BR USART wire contract (200 Hz)
Based on the user's original usart.zip: Linux termios, nonblocking open/read/write and reconnect. The included usart.h references a missing ../../TRT/include/types.h; old SendData/ReceiveData bytes cannot be reconstructed exactly.

Four **literal bytes** 'M' 'E' 'I' 'C', not a 16-bit magic integer. Then uint8 version=1, uint8 type (1 telemetry, 2 feedback), little-endian uint16 payload length, payload. **NO CRC, checksum or tail.** All numeric values explicitly serialized little-endian to avoid memcpy struct padding. See nvwa_common/serial_protocol.hpp.
Telemetry is 352 bytes total (8 header + 344 payload), 200 frames/sec => 70,400 bytes/sec, requiring at least 704,000 baud for 8N1. **115200 and 460800 are inadequate**. Choose 1,500,000 or 2,000,000 if both USB UART and microcontroller support this. No guaranteed hard real-time delivery on standard Linux.
Feedback is 20 bytes total. Feedback parser resynchronizes on MEIC and validates version/type/length/booleans/operation, but **without checksum a plausible corrupted payload may be accepted**. Require matching active command sequence, measured physical stop and healthy state before acknowledging safety.
Linux node must not block on tcdrain() each frame. Use nonblocking read/write and bounded buffering; stop on disconnect and never falsely acknowledge safe stop.
