# IMU Flight Software: Requirements

## System requirements

| ID | The system shall... |
|---|---|
| SYS-001 | Measure rotation and acceleration on 3 axes at a fixed rate |
| SYS-002 | Let the operator start, stop and configure it in flight |
| SYS-003 | Detect and report a failed or disconnected sensor |
| SYS-004 | Recover from a sensor fault without a restart |
| SYS-005 | Never report data from a failed read, and stop reporting frozen data within 2 s |
| SYS-006 | Estimate roll and pitch |
| SYS-007 | Warn the operator when rotation is too fast |

## ImuManager

| ID | ImuManager shall... | From | Verified by |
|---|---|---|---|
| IMU-001 | Read rotation and acceleration on 3 axes at 10 Hz while RUNNING | SYS-001 | Unit test, system test |
| IMU-002 | Report rotation in deg/s and acceleration in g as telemetry | SYS-001 | Unit test |
| IMU-003 | Be OFF at power-up, begin SETUP on a START command, and return to OFF from any state on a STOP command | SYS-002 | Unit test |
| IMU-004 | Store the gyro and accelerometer ranges as parameters | SYS-002 | Unit test |
| IMU-005 | Emit one warning event for each failed read while CALIBRATING or RUNNING | SYS-003 | Unit test |
| IMU-006 | Enter FAULT and emit one FAULT event after 5 failed reads in a row | SYS-003 | Unit test |
| IMU-007 | Leave SETUP only if the chip's ID register reads 0x68 | SYS-003 | Unit test |
| IMU-008 | Enter FAULT after 20 identical samples in a row | SYS-005 | Unit test |
| IMU-009 | Retry SETUP every 1 s while in FAULT | SYS-004 | Unit test, system test |
| IMU-010 | Emit an event when it returns to RUNNING after a fault | SYS-004 | Unit test, system test |
| IMU-011 | Not update measurement telemetry after a failed read | SYS-005 | Unit test |
| IMU-012 | Report its state as telemetry: OFF, SETUP, CALIBRATING, RUNNING or FAULT | SYS-003 | Unit test |
| IMU-013 | Enter FAULT when more than 10 of the last 50 reads failed | SYS-003 | Unit test |
| IMU-014 | On first start, average 50 samples to find the gyro offset, and start again if any axis changed by more than 5 deg/s | SYS-001 | Unit test |
| IMU-015 | Reuse the saved gyro offset after a fault | SYS-004 | Unit test |
| IMU-016 | Wake the chip and apply the range parameters during SETUP | SYS-001, SYS-002 | Unit test |
| IMU-017 | Put the chip to sleep when a STOP command is received | SYS-002 | Unit test |

A failed read is one where the I2C driver returns any status except I2C_OK.

## AttitudeEstimator

| ID | AttitudeEstimator shall... | From | Verified by |
|---|---|---|---|
| ATT-001 | Calculate roll and pitch from each valid sample | SYS-006 | Unit test |
| ATT-002 | Not update roll and pitch when there is no valid sample | SYS-005 | Unit test |
| ATT-003 | Emit a warning event when rotation on any axis passes a limit, stored as a parameter with a default of 200 deg/s | SYS-007 | Unit test |

## ImuSimulator (test tool)

| ID | ImuSimulator shall... | Needed to test |
|---|---|---|
| SIM-001 | Accept I2C reads and writes through the same port types as the F Prime Linux I2C driver | All IMU requirements |
| SIM-002 | Return 0x68 from the ID register, or a wrong ID on command | IMU-007 |
| SIM-003 | Return rotation and acceleration set by command, with small random noise | IMU-001, IMU-002, IMU-014, ATT-001, ATT-003 |
| SIM-004 | Fail a chosen percentage of reads on command | IMU-005, IMU-006, IMU-011, IMU-013 |
| SIM-005 | Return frozen samples on command | IMU-008 |
| SIM-006 | Return to normal on command | IMU-009, IMU-010, IMU-015 |

## State machine

```
 OFF --START--> SETUP --> CALIBRATING --> RUNNING
                 ^  |                      ^   |
        every 1 s|  | offset already saved |   | fault
                 |  +----------------------+   |
               FAULT <-------------------------+

 STOP returns to OFF from any state.
 A failure in SETUP or CALIBRATING also goes to FAULT.
```


## Imu Manager
                 ┌───────────── ImuManager ─────────────┐
 tick ─────────► │ run                         i2cWrite │ ──► ImuSimulator
 START, STOP ──► │ commands                i2cWriteRead │ ──► (later: the real driver)
                 │                                      │
                 │ StateChanged, SetupFailed,           │ ──► events
                 │ WrongChipId                          │
                 │ CurrentState, Rotation, Acceleration │ ──► telemetry
                 └──────────────────────────────────────┘