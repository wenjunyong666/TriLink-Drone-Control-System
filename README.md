# TriLink Drone Control System

TriLink Drone Control System is a three-terminal UAV communication and control project composed of:

- a flight-controller firmware project
- a remote-controller firmware project
- a Python/Qt ground station

## Repository Structure

- [REMOTE_F401_V3.2](./REMOTE_F401_V3.2)
  Remote-controller STM32 project, including OLED UI, joystick input, USB CDC bridge, NRF communication, and configuration menus.
- [DRONE_F401-V4.4](./DRONE_F401-V4.4)
  Flight-controller STM32 project, including remote data parsing, telemetry upload, PID handling, ACK response, and FC idle auto-lock logic.
- [ground-station](./ground-station)
  Python/Qt ground station source project, including ANO protocol parsing, serial/USB CDC communication, PID UI, and link probe scripts.
- [docs](./docs)
  Project documentation for architecture, protocol, wiring, and integration.

## Communication Overview

### Upstream

```text
Flight Controller -> NRF24L01 -> Remote Controller -> USB CDC -> Ground Station
```

### Downstream

```text
Ground Station -> USB CDC -> Remote Controller -> NRF24L01 -> Flight Controller
```

## Main Features

- Remote controller OLED Chinese UI and configuration menus
- Remote lock/unlock, calibration, FC calibration, RF reset/pair
- Remote USB CDC bridge for telemetry and commands
- Ground station PID read/write/reset/save
- Flight-controller telemetry upload:
  - `0x01` status
  - `0x02` sensor
  - `0x05` power
  - `0x10~0x15` PID
  - `0xEF` ACK
- FC idle auto-lock timeout linked from remote menu `FC SLEEP`

## Important Notes

- The remote and flight-controller projects are Keil/CubeMX based STM32 projects.
- The ground station is Python based and should be installed with the dependencies listed in [requirements.txt](./ground-station/requirements.txt).
- Build artifacts, PyInstaller outputs, and local cache files are intentionally excluded by `.gitignore`.

## Key Documents

- [最新三端通讯详细说明.md](./docs/最新三端通讯详细说明.md)
- [遥控器到地面站通信帧说明.md](./docs/遥控器到地面站通信帧说明.md)
- [三端通信联调说明.md](./docs/三端通信联调说明.md)

## Local Paths Used During Development

Original local development paths were:

- `D:\keshe\REMOTE_F401_V3.2`
- `D:\keshe\DRONE_F401-V4.4`
- `D:\地面站`

This repository contains the latest organized source snapshot only.
