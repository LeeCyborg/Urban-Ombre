# Urban Ombre Disc Controller

##

## ESP-NOW Velocity Commands

The controller accepts velocity setpoints over ESP-NOW (ESP32 only).

- Channel is locked to `1` on both devices.
- Packets are broadcast (no MAC pairing / no configuration).
- Packet is exactly 4 bytes (little-endian):
	- `int16_t velocity_deg_s_x10` (velocity in 0.1 deg/s units)
	- `uint16_t seq`
- If no packet is received for ~1s, the controller commands `0 deg/s`.

## Motor Configuration

Using the online programmer: https://docs.researchanddesire.com/ossm/tools/gold-motor-programming
Gold motor register values Modified for speed control:

```
MODBUS_ENABLE (0x0): 0
DRIVE_OUTPUT_ENABLE (0x1): 15
MOTOR_TARGET_SPEED (0x2): 1500
MOTOR_ACCELERATION (0x3): 1000
WEAK_MAGNETIC_ANGLE (0x4): 495
SPEED_RING_PROPORTIONAL_RATIO_COEFFICIENT (0x5): 3000
SPEED_LOOP_INTEGRATION_TIME (0x6): 2000
POSITION_RING_PROPORTIONAL_COEFFICIENT (0x7): 1000
SPEED_FEED (0x8): 3900
DIR_POLARITY (0x9): 1
ELECTRONIC_GEAR_MOLECULES (0xa): 32768
ELECTRONIC_GEAR_DENOMINATOR (0xb): 800
TARGET_LOCATION_IS_16_BITS_LOWER (0xc): 65179
TARGET_POSITION_IS_16_BITS_HIGH (0xd): 65535
ALARM_CODE (0xe): 0
SYSTEM_CURRENT (0xf): 8
MOTOR_CURRENT_SPEED (0x10): 0
SYSTEM_VOLTAGE (0x11): 7987
SYSTEM_TEMPERATURE (0x12): 32
THE_PWM_OF_THE_SYSTEM_OUTPUT (0x13): 64887
PARAMETER_SAVING_FLAG (0x14): 2
DEVICE_ADDRESS (0x15): 1
ABSOLUTE_POSITION_IS_16_BITS_LOWER (0x16): 9059
ABSOLUTE_POSITION_IS_16_BITS_HIGHER (0x17): 65477
STILL_MAXIMUM_ALLOWED_OUTPUT (0x18): 600
SPECIFIC_FUNCTION (0x19): 0
```

