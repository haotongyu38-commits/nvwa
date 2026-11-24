# MEIC BR ↔ STM32 single UART telemetry bridge
The user's earlier usart.zip was inspected (usart.h, usart.cpp); it references an external TRT/include/types.h not provided in the ZIP. Original SendData/ReceiveData layout is therefore unknown and is not silently inferred.
The old UART code uses O_NONBLOCK/termios and retries, which is retained conceptually, but old receive code reads sizeof(ReceiveData) without header synchronization, old send invokes tcdrain after every message and old device is /dev/ttyUSB0. The new parser solves resynchronization, partial reads and non-blocking writes.
**Requested wire format:** four successive ASCII character bytes 'M','E','I','C' (0x4D,0x45,0x49,0x43); version uint8; type uint8; payload_length uint16 little endian; fixed binary payload; NO CRC, checksum or CAN frames. Full data packet currently 352 bytes including the 8-byte header. This is binary NOT a printed ASCII word, quoted C string, or string terminator. Rate: 5ms (200 Hz). Required approx 352*200*10 = 704,000 bits/s with 8N1, so configure **921600 baud or higher**, not 115200.
The ROS2 node nvwa_br_serial subscribes odom, velocity request, cuboid pose, MEIC LOGO, localization health, target, mission, tower states and controller commands; sends one flattened Telemetry structure per tick; listens for 20-byte feedback frame and publishes /br/controller/feedback. Uses valid bit flags and TTL to mark stale readings; does not invent values for invalid inputs.
The serial node defaults to `enable_serial=false` and `send_velocity=false`; it does not enable physical motion simply by connecting. For local hardware:
```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to nvwa_br_serial
source install/setup.bash
ros2 launch nvwa_br_serial br_meic_serial.launch.xml enable_serial:=true serial_device:=/dev/serial/by-id/YOUR_DEVICE
```
The feedback frame requires a real STM32 sender that uses the same version/type/byte offsets. CRC was explicitly declined. Consequently corrupted frames are not detectable by checksum: maintain command sequence, liveness, physical safety interlocks and firmware-side watchdog; neither the four-byte header nor length alone guarantees uncorrupted content.
NOTE: 200 Hz is a ROS wall-timer **target**, not a hard real-time delivery guarantee under Linux scheduling and serial buffering. Record actual UART bytes and jitter in hardware acceptance tests.
