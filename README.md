## ROSRider Python Toolkit

### Python code to send commands to ROSRider Board

Stop `rosrider_node` before changing parameters with these.

- `read_status.py`: battery, current, PWM, speed, and the status bits by name.
- `set_float.py`, `set_bool.py`, `set_int16.py`, `set_uint8.py`, `set_uint16.py`, `set_uint32.py`:
  `INDEX VALUE` writes one board parameter; without arguments they list the indices (firmware 0x02).
  They print the board's answer: 0 changed, 16 unchanged, 33 EEPROM error, 34 checksum, 48 denied, 64 float error.
  `param_write.py` is their shared part.
- `send_sysctl.py CODE`: board commands; without arguments it lists them. `0x01` resets the board, which
  also clears an `INA219_FAULT`.
- `profiler_motor.py`: measures the motor constant and dead zones.

Copyright (c) 2026 ACADA Robotics
Author: Can Altineller <can@acada.dev>
