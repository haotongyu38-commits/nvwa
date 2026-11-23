# BR ↔ STM32 serial bridge (temporary configurable protocol)
Only UART/USB serial connection is supported. No CAN, Ethernet or invented register map.
Source of truth: `nvwa_common/include/nvwa_common/serial_protocol.hpp`.
One logical C++ Telemetry struct with 8 Tower entries, valid bits and declared SI units. Explicit little-endian wire writer avoids compiler padding/architecture-dependent raw struct layouts.
Packet framing: 0x5A 0xA5, version 1, type 1 telemetry or 2 feedback, uint16 little-endian payload length, payload, CRC16-Modbus of header+payload. This is **provisional** framing for local integration; firmware author may replace it before live use.
Telemetry fields: desired vx/vy/wz (not allowed to command hardware unless separately armed), odom, current highest-quality cuboid pose + class/confidence, MEIC LOGO pose, localization status/uncertainty, task state, target pose/id and eight tower snapshots. All positions metres, angles radians, velocity m/s.
Feedback: command sequence, operation STOP_HOLD(1) or REPAIR_TOWER(2), command receipt, stopped, healthy, complete, physically verified and fault_code. A random valid CRC is NEVER sufficient to claim physical safety; the STM32 implementation must report actual measured stop/health.
Model engine: `models/br/tower_pose/best.engine`.
IMPORTANT: This defines the packet format only. A typed ROS bridge that subscribes to real topics and transmits via a configurable /dev/tty* port must be enabled separately; default is disabled. Strong recommendation: add wire version field whenever you reorder, delete or comment fields, otherwise STM32 decoding offsets will silently change.
