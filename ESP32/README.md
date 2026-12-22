# ESP32 firmware

The ESP32-S3 firmware bridges the RPLidar C1 UART to TCP, controls the drive
motors, and exposes encoder and battery telemetry.

## Hardware

- ESP32-S3-N16R8
- RPLidar C1 connected to UART1 at 460800 baud

### LiDAR wiring

| RPLidar C1 | ESP32-S3 |
|---|---|
| TX | GPIO 44 (UART RX) |
| RX | GPIO 43 (UART TX) |
| GND | GND |
| 5 V | Board 5 V pin |

TX and RX must be crossed. Check the board pinout and voltage requirements before
connecting hardware.

### Drive motor GPIOs

| Function | ESP32-S3 GPIO |
|---|---:|
| Left motor PWM1 / PWM2 | 4 / 5 |
| Left encoder | 47 |
| Right motor PWM1 / PWM2 | 8 / 18 |
| Right encoder | 1 |

Battery monitoring uses I2C0 on SDA GPIO 10 and SCL GPIO 9.

## Wi-Fi configuration

Set the network name and password with `idf.py menuconfig` under
**Robot Configuration**. The values have no source-code defaults; keep local
credentials in the ignored `sdkconfig` file and do not commit them.

## Build and flash

```bash
idf.py set-target esp32s3
idf.py menuconfig
idf.py build
idf.py -p /dev/tty.usbmodemXXXX flash
```

Replace `/dev/tty.usbmodemXXXX` with the board's serial port.

## TCP services

| Port | Service | Protocol |
|---:|---|---|
| `8888` | LiDAR UART bridge | Bidirectional raw bytes |
| `8889` | Motor commands | Newline-terminated text commands |
| `8890` | Encoder telemetry | JSON line every 100 ms |
| `8891` | Battery telemetry | JSON line every 5 seconds |
| `8892` | Error log stream | Text lines for `ESP_LOGE` messages |

Connect to port `8892` to receive recent and future `ESP_LOGE` messages. The
server keeps a bounded queue while no client is connected; messages may be
dropped if that queue fills. Logs continue to be printed to the serial console.
For example, use `nc <ESP32_IP> 8892` to watch the error stream.

Motor commands on port `8889`:

- `MOVE 150 FORWARD` or `MOVE 150 REVERSE` sets a speed from 0 to 255.
- `ROTATE 90` or `ROTATE -90` requests a rotation from -360 to 360 degrees.
- `STOP` stops both drive motors.

The command server handles one navigation client at a time. Closing that client's
connection stops remote control; local rescue navigation can then take over when
enabled and configured.

## Rescue navigation

Rescue navigation is disabled by default. Enable it in `idf.py menuconfig` under
**Robot Configuration**, then set distinct GPIOs for the front-left and
front-right limit switches. The mode remains stopped if either GPIO is unset or
invalid. Configure the active level to match the actual switch wiring; active-low
is the default and enables the GPIO pull-ups.

With the feature enabled and both inputs configured, the ESP32 advances while no
navigation client is connected. When either front switch is active, it reverses
for 300 ms, turns by a random angle between 45 and 135 degrees in a random
direction, then resumes advancing. The turn uses encoder feedback. Confirm the
GPIO assignments, electrical levels, and motor behavior on the robot before
relying on this mode. Additional obstacle sensors can be added to the navigation
sensor interface.

To keep rescue navigation off, leave `CONFIG_ROBOT_RESCUE_NAVIGATION` disabled.
This is an ESP-IDF Kconfig option rather than a CMake variable so it is stored with
the normal project configuration.

## Firmware structure

- `main/network/` contains the shared `TcpServer` base class and TCP protocol
  servers.
- `main/robot/` contains drive, navigation, and battery functionality.
- `main/` contains the ESP-IDF entry point and service startup.

The LiDAR and battery tools under `tools/` are standalone diagnostics and are not
part of the main firmware component.

## Host unit tests

The host test suite runs pure firmware logic without an ESP32 or ESP-IDF
installation. GitHub Actions runs this suite on each push and pull request.
The same workflow also builds the ESP32-S3 firmware with ESP-IDF 6.1.
To block merging, make both the `Host unit tests` and `Firmware build` checks
required in the repository's branch protection rules or ruleset.

```bash
cmake -S tests/host -B build/host-tests
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

It currently covers PID behavior, motor-command parsing, battery telemetry
formatting, and rescue-navigation state transitions. GPIO, I2C, motor hardware,
Wi-Fi, and live TCP behavior require ESP-IDF integration tests and hardware.

## Diagnostics

Use the serial monitor to inspect Wi-Fi, service startup, and hardware errors:

```bash
idf.py -p /dev/tty.usbmodemXXXX monitor
```

The ESP32 IP address is printed after the Wi-Fi connection is established.
