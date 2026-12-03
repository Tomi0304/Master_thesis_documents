# TRMS — MATLAB ↔ Raspberry Pi link

Minimal set of files to drive the TRMS from MATLAB/Simulink: send PWM commands
to both ESCs and receive the sensor data (IMU, pitch and yaw encoders).

No control law runs on the Pi. It samples the sensors, applies the PWM
requested by MATLAB and enforces the safety interlocks. The controller lives
on the PC.

```
MATLAB/Simulink (TRMSLink.m) <-- USB-C, CDC serial --> Raspberry Pi 4 (trms_io_daemon.py)
                                                        ├── BNO085, UART-RVC
                                                        ├── HEDS-5540 encoders (pitch, yaw)
                                                        └── ESC PWM (main, tail)
```

## Files

| File | Runs on | Role |
|---|---|---|
| `raspberry_pi/trms_io_daemon.py` | Pi | I/O server: encoders, IMU, PWM, serial protocol, safety |
| `raspberry_pi/pivot_imu_rvc.py` | Pi | BNO085 driver (UART-RVC) and pivot-plane calibration |
| `raspberry_pi/pivot_imu.py` | Pi | Calibration geometry and status flags, imported by the two files above |
| `raspberry_pi/pivot_calib.json` | Pi | IMU calibration of this bench (redo it if the IMU is moved) |
| `matlab/TRMSLink.m` | PC | MATLAB System object: opens the port, sends commands, decodes telemetry |

The four Pi files must sit in the same folder.

## Raspberry Pi setup

- **USB gadget**: the Pi is powered by and talks to the PC through its USB-C
  port (`dtoverlay=dwc2,dr_mode=peripheral` and the `g_serial` module). The
  link appears as `/dev/ttyGS0` on the Pi and as a COM port on the PC.
- **IMU in UART-RVC**: sensor SDA → Pi RX (GPIO 15), P0 → 3.3 V, plus Vin and
  GND. Free the UART with `raspi-config` (login shell over serial: No,
  serial hardware: Yes). The sensor then streams on `/dev/serial0` at
  115 200 baud, 100 Hz.
- **Encoders**: pitch A/B on GPIO 27/17, yaw A/B on GPIO 22/23, 2000 counts/rev.
- **ESCs**: main on GPIO 12, tail on GPIO 13, 200 Hz, neutral 1500 µs.
- **Python packages**: `pigpio`, `pyserial`, and `numpy` for the calibration.

## Usage

On the Pi:

```bash
sudo systemctl start pigpiod
python3 trms_io_daemon.py
```

If the IMU has been moved, recalibrate first (sweep the arm by hand when asked):

```bash
python3 pivot_imu_rvc.py calibrate
```

In MATLAB, with `TRMSLink.m` on the path. Start the daemon first:

```matlab
h = TRMSLink('Port','auto');                 % or 'COM9'
[tlm, status, ok] = h(1500, 1500, false);    % pwmMain [µs], pwmTail [µs], arm
release(h)
```

In Simulink, use a **MATLAB System** block with `TRMSLink` as the System
object, a fixed-step discrete solver, a 0.02 s step, and Normal mode.

### Telemetry `tlm` (8 × single)

| # | Signal | Unit |
|---|---|---|
| 1 | Pitch, encoder | deg |
| 2 | Pitch rate, encoder | deg/s |
| 3 | Yaw, encoder | deg |
| 4 | Yaw rate, encoder | deg/s |
| 5 | Pitch, IMU (calibrated pivot plane) | deg |
| 6 | Yaw, IMU (raw RVC) | deg |
| 7 | Pitch rate, IMU (estimated from the angle) | deg/s |
| 8 | Spare | — |

### `status` bits

| Bit | Value | Meaning |
|---|---|---|
| 0 | 1 | Armed |
| 1 | 2 | Watchdog: no valid command for 100 ms |
| 2 | 4 | Angle limit reached |
| 3 | 8 | IMU OK |
| 4 | 16 | CRC error on the last command |
| 5 | 32 | Slew limiter active |
| 6 | 64 | Pi undervoltage (latched until daemon restart) |
| 7 | 128 | IMU zero not acquired |

At rest and disarmed, `status = 8` is the expected value.

## Protocol

- Serial over USB, 921 600 baud, little-endian, header `A5 5A`, CRC16 at the end of each frame.
- Command PC → Pi: 12 bytes (arm flag, PWM main, PWM tail).
- Telemetry Pi → PC: 42 bytes (status, sequence, acquisition counter, 8 floats).
- Pi acquisition at 100 Hz, one telemetry frame per host step at 50 Hz.

## Safety, enforced on the Pi

- Watchdog: no valid command for 100 ms → disarm, PWM back to neutral.
- A corrupted command (bad CRC) disarms immediately.
- PWM clamped to 1110–1890 µs, slew rate limited.
- Angle limits: pitch ±120° (IMU), yaw ±65° (encoder).
- Undervoltage latches the bench disarmed.

The encoder-based limits are only active when `ENC_PITCH_PRESENT` /
`ENC_YAW_PRESENT` are set to `True` in `trms_io_daemon.py`. They are `False` by
default, so the yaw axis is not limited until they are enabled. The encoders
are read and sent to MATLAB either way.
