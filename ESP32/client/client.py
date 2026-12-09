import argparse
import socket


START_SCAN = bytes((0xA5, 0x20))
STOP_SCAN = bytes((0xA5, 0x25))
DEFAULT_HOST = "192.168.129.32"
DEFAULT_PORT = 8888


def main():
	parser = argparse.ArgumentParser(description="RPLIDAR TCP client")
	parser.add_argument("--host", default=DEFAULT_HOST, help="ESP32 IP address")
	parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="ESP32 TCP port")
	arguments = parser.parse_args()

	print(f"Connecting to {arguments.host}:{arguments.port}...")

	with socket.create_connection((arguments.host, arguments.port)) as connection:
		connection.sendall(START_SCAN)
		print("START_SCAN sent. Press Ctrl+C to stop.")

		try:
			while True:
				received_data = connection.recv(4096)
				if not received_data:
					print("The ESP32 closed the connection.")
					break
				print(received_data.hex(" "))
		except KeyboardInterrupt:
			print("Stopping scan...")
			connection.sendall(STOP_SCAN)


if __name__ == "__main__":
	main()