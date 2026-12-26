#!/usr/bin/env python3
"""Monitor the ESP32 TCP battery stream and alert on macOS."""
import json
import socket
import subprocess
import time

# Configure the ESP32 connection.
HOST = "192.168.129.32"
PORT = 8891

CELL_MAX_MV = 4220
CELL_MIN_MV = 3000
SPREAD_MAX_MV = 100
TEMP_MAX_C = 45.0
TEMP_MIN_C = 0.0
TIMEOUT_S = 10
COOLDOWN_S = 30

FIELDS = ["temperature_c", "voltage_mv", "charge_percent",
          "cell1_mv", "cell2_mv", "cell3_mv", "cell4_mv"]
CELL_FIELDS = ["cell1_mv", "cell2_mv", "cell3_mv", "cell4_mv"]

last_alert = {}


def alert(key, message):
    """Send a macOS notification and sound, with duplicate alert suppression."""
    now = time.time()
    if now - last_alert.get(key, 0) < COOLDOWN_S:
        return
    last_alert[key] = now
    print(f"ALERT: {message}")
    text = message.replace("\\", "").replace('"', "'")
    script = (f'display notification "{text}" '
              f'with title "Neato battery" sound name "Sosumi"')
    subprocess.run(["osascript", "-e", script], check=False)


def validate_reading(reading):
    """Check battery telemetry for invalid or out-of-range values."""
    missing = [field for field in FIELDS if reading.get(field) is None]
    if missing:
        alert("null", "Missing values; check data wiring and pull-up resistors")
        return

    zeros = [field for field in FIELDS
             if reading[field] == 0 and field != "charge_percent"]
    if zeros:
        alert("zero", f"Zero values: {', '.join(zeros)} (check wiring)")
        return

    cells = [reading[field] for field in CELL_FIELDS]
    if max(cells) > CELL_MAX_MV:
        alert("cell_max", f"Cell voltage too high: {max(cells)} mV "
                          f"(maximum {CELL_MAX_MV}); stop charging")
    if min(cells) < CELL_MIN_MV:
        alert("cell_min", f"Cell voltage too low: {min(cells)} mV")

    spread = max(cells) - min(cells)
    if spread > SPREAD_MAX_MV:
        alert("spread", f"Cell voltage spread: {spread} mV "
                        f"(maximum {SPREAD_MAX_MV})")

    temperature = reading["temperature_c"]
    if temperature >= TEMP_MAX_C:
        alert("temp_max", f"Temperature too high: {temperature} C; stop charging")
    elif temperature <= TEMP_MIN_C:
        alert("temp_min", f"Temperature too low: {temperature} C")


def read_stream(sock):
    """Yield JSON objects received as newline-delimited or concatenated data."""
    decoder = json.JSONDecoder()
    buffer = ""
    while True:
        data = sock.recv(4096)
        if not data:
            raise ConnectionError("connection closed by ESP32")
        buffer += data.decode("utf-8", errors="ignore")
        while True:
            buffer = buffer.lstrip()
            if not buffer:
                break
            try:
                item, end = decoder.raw_decode(buffer)
            except json.JSONDecodeError:
                break
            buffer = buffer[end:]
            yield item


def main():
    while True:
        try:
            print(f"Connecting to {HOST}:{PORT}...")
            with socket.create_connection((HOST, PORT), timeout=5) as connection:
                connection.settimeout(TIMEOUT_S)
                print("Connected. Monitoring battery (Ctrl+C to exit).")
                for reading in read_stream(connection):
                    cells = [reading.get(field) for field in CELL_FIELDS]
                    print(f"{reading.get('charge_percent')}% | "
                          f"{reading.get('temperature_c')} C | "
                          f"{reading.get('voltage_mv')} mV | {cells}")
                    validate_reading(reading)
        except socket.timeout:
            alert("timeout", f"No data received for {TIMEOUT_S} seconds")
        except (ConnectionError, OSError) as error:
            alert("connection", f"Connection lost: {error}")
        except KeyboardInterrupt:
            print("Stopped.")
            break
        time.sleep(3)


if __name__ == "__main__":
    main()
