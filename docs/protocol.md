# Control protocol, version 2

The control interface is a HID interface with usage page `0xFF00` and usage `0x01`. The USB ID is `1209:0001`, a test ID for private use.

- Each frame has 64 bytes in each direction. There is no report ID. With hidapi, write a `0` byte before the frame.
- Each value is little-endian. Unused bytes are 0.
- `i16` and `i32` are signed. `u8`, `u16` and `u32` are not signed.

## Header

| Byte | Type | Value |
|---|---|---|
| 0 | u8 | Protocol version, `2` |
| 1 | u8 | Message type |
| 2 | u8 | Sequence. A reply has the sequence of its request. |
| 3 | u8 | 0 |

The payload starts at byte 4.

## Connection

The motors are on only while a host is connected. Send any frame at least once each second, for example GetInfo. If the stick gets no frame for 3 s, it stops the motors. The next frame starts them again, but not after a Stop command or a fault.

## Units

| Quantity | Value 10000 is |
|---|---|
| Position, centre | Full joystick scale, about 20 degrees at the stick. The end stop is at about 12500. |
| Torque, centre force, friction, shake | The torque limit |
| Stiffness | The torque limit at full scale from the centre |
| Damping | The torque limit at a speed of one full scale each second |

The sum of all effects cannot exceed the torque limit. A soft stop starts at full scale.

## Host to stick

### `0x01` SetEffects

Send this 20 to 100 times each second. If the stick gets none for 0.5 s, it changes slowly to the default spring. The stick replies only if there is an error.

The payload has the pitch effect and then the roll effect. Each effect has 16 bytes:

| Offset | Type | Field |
|---|---|---|
| 0 | u16 | Stiffness |
| 2 | i16 | Centre |
| 4 | u16 | Damping |
| 6 | u16 | Friction |
| 8 | i16 | Constant torque |
| 10 | u16 | Shake amplitude |
| 12 | u16 | Shake frequency, in 0.1 Hz |
| 14 | u16 | Centre force. It pushes the stick to the centre and is full at 2% from it. |

The stick makes each change smooth, with a time constant of about 50 ms.

### `0x02` Command

The payload is one u8. The reply is a Result.

| Code | Command | Condition |
|---|---|---|
| 1 | Start the motors | |
| 2 | Stop the motors | |
| 3 | Calibrate | Motors off. The host must send a frame at least once each second. |
| 4 | Save the settings to flash | Motors off |
| 5 | Restart in BOOTSEL mode | Motors off |

### `0x03` GetSetting and `0x04` SetSetting

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | Setting ID |
| 1 | u8[3] | 0 |
| 4 | i32 | Value. GetSetting ignores it. |

GetSetting replies with a Setting. SetSetting replies with a Result.

| ID | Setting | Unit |
|---|---|---|
| 0 | Torque limit | mV at the coil |
| 1 | Back-EMF compensation | mV for one motor turn each second |
| 2 | Dead time compensation | ns |
| 3 | Calibration and motor check voltage | mV |
| 4 | Pitch inverted | 0 or 1, motors off |
| 5 | Roll inverted | 0 or 1, motors off |
| 6 | Default spring stiffness | As in SetEffects |
| 7 | Default spring damping | As in SetEffects |
| 8 | Default spring friction | As in SetEffects |

### `0x05` GetInfo

No payload. The reply is an Info.

### `0x06` GetRipple and `0x07` SetRipple

The ripple correction cancels the torque ripple of the motor and its driver. It has two parts for each axis. Each part has 64 points for one electrical cycle, and one step is 4 mV.

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | Axis: 0 pitch, 1 roll |
| 1 | u8 | Part: 0 constant, 1 with torque. The stick changes the sign of part 1 with the torque direction. |
| 2 | u8 | First point: 0 or 32 |
| 3 | u8 | 0 |
| 4 | i8[32] | Points. GetRipple ignores them. |

GetRipple replies with a Ripple. SetRipple replies with a Result. A positive value turns the encoder up.

## Stick to host

### `0x81` State

The stick sends this 100 times each second.

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | State |
| 1 | u8 | Fault |
| 2 | u8 | 1 if the stick uses the host effects |
| 3 | u8 | Sequence of the last SetEffects |
| 4 | 12 bytes | Pitch axis |
| 16 | 12 bytes | Roll axis |
| 28 | u16 | Raw buttons, top PCB, one bit for each channel |
| 30 | u16 | Raw buttons, bottom PCB |
| 32 | u16 | Longest control tick in the last 0.1 s, in µs |
| 34 | u16 | Number of late control ticks since start |
| 36 | u16 | Pitch electrical angle. 65536 is one cycle. |
| 38 | u16 | Roll electrical angle |

Each axis:

| Offset | Type | Field |
|---|---|---|
| 0 | i16 | Position |
| 2 | i16 | Speed. 1000 is one full scale each second. |
| 4 | i16 | Torque |
| 6 | u16 | Raw encoder value, 0 to 16383 |
| 8 | u32 | Number of encoder errors since start |

States: 0 motors off, 1 not calibrated, 2 motor check, 3 active, 4 calibrating, 5 calibration done, 6 fault.

Faults: 0 none, 1 encoder lost, 2 loop late, 3 not used, 4 outside travel, 5 motor does not respond, 6 motor is misaligned, 7 calibration has no motion, 8 calibration has no end stop, 9 calibration motion is not consistent, 10 host stopped during calibration.

### `0x82` Info

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | Firmware major version |
| 1 | u8 | Firmware minor version |
| 2 | u16 | Torque limit, in mV |
| 4 | u16 | Maximum torque limit, in mV |
| 6 | 4 bytes | Pitch axis |
| 10 | 4 bytes | Roll axis |

Each axis: u8 has a motor, u8 is calibrated, u16 half travel at the motor in 0.01 degrees.

### `0x83` Setting

u8 ID, u8[3] 0, i32 value, i32 minimum, i32 maximum.

### `0x85` Ripple

The same payload as SetRipple.

### `0x84` Result

u8 type of the request, u8 result: 0 ok, 1 wrong protocol version, 2 unknown message, 3 invalid value, 4 motors are on, 5 busy.

## Example

The files in `host/internal/protocol/testdata` have one example of each frame. The firmware and the host tool are both tested against them.
