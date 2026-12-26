# ESP32 diagnostic tools

These tools are optional diagnostics and are not part of the normal firmware
build. The TCP tools expect the ESP32 and host computer to be on the same
network. Run the Python commands below from the `ESP32/` project directory.
The ESP32 IP address appears in the serial log after Wi-Fi connects.

## Python environment

Create and activate a virtual environment, then install the tools' requirements:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r tools/requirements.txt
```

The Python tools currently use only the standard library, so the requirements
file has no third-party packages. The graphical motor client additionally
requires Tkinter, which must be available in the base Python installation used
to create the environment.

## Motor speed and PID tuning

Run the graphical client:

```bash
python tools/motor_pid_tuner.py --host <ESP32_IP>
```

Tkinter must be available in the Python installation. The client sends `MOVE`
commands to TCP port `8889` and plots the requested speed against the left and
right encoder speeds received from port `8890`. Choose a speed with the slider,
then click **Avancer** or **Reculer**; **STOP** requests zero speed. Closing the
client also attempts to send `STOP`. Use **Pause** to freeze the chart while
telemetry continues to be collected, and the time slider to inspect a moment in
the session. Enter an exact time in seconds and click **Aller** for precise
navigation. **En direct** returns to the newest data; **Zoom +** and **Zoom −**
adjust the displayed interval from 5 seconds to 10 minutes. Up to one hour of
telemetry is kept in memory for review. The current encoder pulse counters are
shown above the chart. Enter an angle from -360 to 360 degrees and click
**Rotate** to issue a rotation; positive and negative angles select opposite
directions. During rotation, the chart uses the firmware's fixed speed target
of 100 until the encoder pulse count reaches the requested angle.

The firmware reports filtered speed on a scale from 0 to 255, calculated from
encoder pulse frequency (360 pulses/second maps to 255). This is a relative
speed value, not RPM or linear velocity; those require encoder resolution and
wheel/gearing measurements. The reported speed does not include direction.
Compare both wheels against the setpoint at several command levels before
changing PID gains, with the robot safely lifted or otherwise secured.

## Battery telemetry monitor

Edit `HOST` in `battery_monitoring.py` to the ESP32 IP address, then run:

```bash
python tools/battery_monitoring.py
```

The script connects to TCP port `8891`, prints battery readings, and checks cell
voltages, cell balance, temperature, and missing/zero values. It reconnects
after connection failures and uses macOS notifications and sound for alerts.
Press Ctrl+C to stop it.

## Standalone SMBus test

`battery_smbus_test.cpp` scans the I2C bus and reads battery voltage, charge,
temperature, and cell voltages every five seconds. It is a standalone ESP-IDF
test, not a host program. `CMakeLists.txt` contains the component configuration
for building this test in place of the regular firmware component; restore the
normal `main/CMakeLists.txt` after using the diagnostic before building the
firmware again.
