import argparse
import json
import math
import queue
import socket
import threading
import time
from collections import deque


DEFAULT_HOST = "192.168.129.32"
DEFAULT_COMMAND_PORT = 8889
DEFAULT_TELEMETRY_PORT = 8890
MIN_CHART_SECONDS = 5
MAX_CHART_SECONDS = 600
CHART_HISTORY_SECONDS = 3600
CHART_SAMPLES_PER_SECOND = 10
ROTATION_SPEED = 100
MAX_ROTATION_DEGREES = 360
MAX_TELEMETRY_LINE = 4096
NO_COMMAND = object()


def load_tkinter():
    try:
        import tkinter as tk_module
        from tkinter import messagebox as messagebox_module
        from tkinter import ttk as ttk_module
    except ModuleNotFoundError as error:
        raise RuntimeError(
            "Tkinter est requis pour l'interface graphique. "
            "Installez une version de Python incluant Tk."
        ) from error

    global tk, messagebox, ttk
    tk = tk_module
    messagebox = messagebox_module
    ttk = ttk_module


def parse_telemetry_line(line):
    telemetry = json.loads(line)
    if not isinstance(telemetry, dict):
        raise ValueError("La télémétrie doit être un objet JSON.")

    values = {}
    for key, maximum in (
        ("left_pulses", 0xFFFFFFFF),
        ("left_speed", 255),
        ("right_pulses", 0xFFFFFFFF),
        ("right_speed", 255),
    ):
        value = telemetry.get(key)
        if type(value) is not int or not 0 <= value <= maximum:
            raise ValueError(f"Valeur de télémétrie invalide pour {key}.")
        values[key] = value
    return values


def chart_window_bounds(samples, live, view_end, window_seconds):
    if not samples:
        return 0.0, 0.0

    oldest = samples[0][0]
    latest = samples[-1][0]
    end = latest if live else min(max(view_end, oldest), latest)
    return max(oldest, end - window_seconds), end


def format_rotate_command(angle):
    if type(angle) is not int or not -MAX_ROTATION_DEGREES <= angle <= MAX_ROTATION_DEGREES:
        raise ValueError("L'angle doit être un entier entre -360 et 360 degrés.")
    return f"ROTATE {angle}"


def rotation_completed(start_pulses, current_pulses, target_pulses):
    if start_pulses is None or target_pulses <= 0:
        return False
    left_progress = (current_pulses[0] - start_pulses[0]) & 0xFFFFFFFF
    right_progress = (current_pulses[1] - start_pulses[1]) & 0xFFFFFFFF
    return (left_progress + right_progress) // 2 >= target_pulses


def read_command_response(connection):
    response = bytearray()
    while len(response) < 512:
        chunk = connection.recv(1)
        if not chunk:
            raise ConnectionError("Connexion de commande fermée par l'ESP32.")
        if chunk == b"\n":
            return response.decode("utf-8", errors="replace").rstrip("\r")
        response.extend(chunk)
    raise ValueError("Réponse de commande trop longue.")


def emit_event(events, event, value=None):
    events.put((event, value))


def network_worker(host, command_port, telemetry_port, commands, events):
    command_socket = None
    telemetry_socket = None
    stop_sent = False
    try:
        command_socket = socket.create_connection((host, command_port), timeout=3)
        telemetry_socket = socket.create_connection((host, telemetry_port), timeout=3)
        telemetry_socket.settimeout(0.1)
        emit_event(events, "connected")

        buffer = bytearray()
        while True:
            try:
                command = commands.get_nowait()
            except queue.Empty:
                command = NO_COMMAND

            if command is None:
                break
            if command is not NO_COMMAND:
                command_socket.sendall(command.encode("ascii") + b"\n")
                response = read_command_response(command_socket)
                emit_event(events, "command", (command, response))
                if command == "STOP" and response.startswith("OK"):
                    stop_sent = True
                if not response.startswith("OK"):
                    emit_event(events, "warning", response)

            try:
                chunk = telemetry_socket.recv(1024)
            except socket.timeout:
                continue
            if not chunk:
                raise ConnectionError("Connexion de télémétrie fermée par l'ESP32.")

            buffer.extend(chunk)
            if len(buffer) > MAX_TELEMETRY_LINE and b"\n" not in buffer:
                raise ValueError("Ligne de télémétrie trop longue.")
            while b"\n" in buffer:
                line, _, remainder = buffer.partition(b"\n")
                buffer = bytearray(remainder)
                if len(line) > MAX_TELEMETRY_LINE:
                    emit_event(events, "warning", "Ligne de télémétrie trop longue, ignorée.")
                    continue
                try:
                    telemetry = parse_telemetry_line(line.decode("utf-8"))
                except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as error:
                    emit_event(events, "warning", f"Télémétrie ignorée : {error}")
                    continue
                emit_event(events, "telemetry", telemetry)
    except (OSError, ValueError) as error:
        emit_event(events, "error", str(error))
    finally:
        if command_socket is not None and not stop_sent:
            try:
                command_socket.sendall(b"STOP\n")
                response = read_command_response(command_socket)
                if not response.startswith("OK"):
                    emit_event(events, "warning", f"Arrêt demandé sans confirmation : {response}")
            except (OSError, ValueError) as error:
                emit_event(events, "warning", f"Arrêt de sécurité non confirmé : {error}")
        if telemetry_socket is not None:
            telemetry_socket.close()
        if command_socket is not None:
            command_socket.close()
        emit_event(events, "disconnected")


class MotorPidTuner:
    def __init__(self, root, host, command_port, telemetry_port):
        self.root = root
        self.events = queue.Queue()
        self.commands = queue.Queue()
        self.worker = None
        self.connected = False
        self.setpoint = 0
        self.latest_pulses = None
        self.rotation_start_pulses = None
        self.rotation_target_pulses = None
        self.samples = deque(
            maxlen=CHART_HISTORY_SECONDS * CHART_SAMPLES_PER_SECOND
        )
        self.live_view = True
        self.view_end = 0.0
        self.window_seconds = 30
        self.updating_timeline = False
        self.started_at = time.monotonic()

        root.title("Réglage PID moteurs — ESP32")
        root.geometry("980x620")
        root.minsize(720, 480)
        root.protocol("WM_DELETE_WINDOW", self.close)

        connection_frame = ttk.LabelFrame(root, text="Connexion ESP32", padding=8)
        connection_frame.pack(fill=tk.X, padx=10, pady=(10, 4))
        self.host_var = tk.StringVar(value=host)
        self.command_port_var = tk.StringVar(value=str(command_port))
        self.telemetry_port_var = tk.StringVar(value=str(telemetry_port))
        self.connect_button = ttk.Button(connection_frame, text="Connecter",
                                         command=self.connect)
        self.connect_button.pack(side=tk.RIGHT, padx=(8, 0))
        self._add_entry(connection_frame, "Télémétrie", self.telemetry_port_var, 7)
        self._add_entry(connection_frame, "Commandes", self.command_port_var, 7)
        self._add_entry(connection_frame, "Adresse IP", self.host_var, 18)

        control_frame = ttk.LabelFrame(root, text="Consigne moteur (0–255)", padding=8)
        control_frame.pack(fill=tk.X, padx=10, pady=4)
        self.speed_var = tk.IntVar(value=120)
        self.speed_scale = tk.Scale(
            control_frame, from_=0, to=255, orient=tk.HORIZONTAL,
            variable=self.speed_var, showvalue=True, resolution=1,
        )
        self.speed_scale.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 12))
        self.forward_button = ttk.Button(
            control_frame, text="Avancer", command=lambda: self.move("FORWARD"),
            state=tk.DISABLED,
        )
        self.forward_button.pack(side=tk.LEFT, padx=3)
        self.reverse_button = ttk.Button(
            control_frame, text="Reculer", command=lambda: self.move("REVERSE"),
            state=tk.DISABLED,
        )
        self.reverse_button.pack(side=tk.LEFT, padx=3)
        self.stop_button = ttk.Button(
            control_frame, text="STOP", command=self.stop, state=tk.DISABLED,
        )
        self.stop_button.pack(side=tk.LEFT, padx=3)
        self.rotation_angle_var = tk.StringVar(value="90")
        self.rotation_angle = ttk.Spinbox(
            control_frame,
            from_=-MAX_ROTATION_DEGREES,
            to=MAX_ROTATION_DEGREES,
            increment=1,
            textvariable=self.rotation_angle_var,
            width=7,
        )
        self.rotation_angle.pack(side=tk.LEFT, padx=(12, 3))
        self.rotate_button = ttk.Button(
            control_frame, text="Rotate", command=self.rotate,
            state=tk.DISABLED,
        )
        self.rotate_button.pack(side=tk.LEFT, padx=3)

        self.status_var = tk.StringVar(value="Déconnecté")
        ttk.Label(root, textvariable=self.status_var, anchor=tk.W).pack(
            fill=tk.X, padx=12, pady=4
        )
        self.readings_var = tk.StringVar(
            value="Consigne : 0   |   Gauche : —   |   Droite : —"
        )
        ttk.Label(root, textvariable=self.readings_var, anchor=tk.W).pack(
            fill=tk.X, padx=12, pady=(0, 4)
        )
        chart_controls = ttk.Frame(root, padding=(10, 2))
        chart_controls.pack(fill=tk.X)
        self.pause_button = ttk.Button(
            chart_controls, text="Pause", command=self.pause_chart
        )
        self.pause_button.pack(side=tk.LEFT, padx=(0, 4))
        self.live_button = ttk.Button(
            chart_controls, text="En direct", command=self.resume_live
        )
        self.live_button.pack(side=tk.LEFT, padx=4)
        ttk.Button(chart_controls, text="Zoom −", command=self.zoom_out).pack(
            side=tk.LEFT, padx=(12, 3)
        )
        ttk.Button(chart_controls, text="Zoom +", command=self.zoom_in).pack(
            side=tk.LEFT, padx=3
        )
        self.chart_window_var = tk.StringVar(value="Fenêtre : 30 s")
        ttk.Label(chart_controls, textvariable=self.chart_window_var).pack(
            side=tk.RIGHT, padx=4
        )
        self.timeline_var = tk.DoubleVar(value=0)
        timeline_frame = ttk.Frame(root, padding=(10, 2))
        timeline_frame.pack(fill=tk.X)
        ttk.Label(timeline_frame, text="Se déplacer dans le temps").pack(
            side=tk.LEFT, padx=(0, 8)
        )
        self.timeline_scale = ttk.Scale(
            timeline_frame,
            from_=0,
            to=1,
            orient=tk.HORIZONTAL,
            variable=self.timeline_var,
            command=self.on_timeline_changed,
            state=tk.DISABLED,
        )
        self.timeline_scale.pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=12, pady=(0, 4)
        )
        self.selected_time_var = tk.StringVar(value="0.0")
        self.selected_time_entry = ttk.Entry(
            timeline_frame, textvariable=self.selected_time_var, width=9
        )
        self.selected_time_entry.pack(side=tk.LEFT, padx=4)
        ttk.Button(timeline_frame, text="Aller", command=self.seek_chart).pack(
            side=tk.LEFT, padx=(0, 4)
        )
        self.canvas = tk.Canvas(root, background="white", highlightthickness=1,
                                highlightbackground="#aaaaaa")
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))
        self.canvas.bind("<Configure>", lambda _event: self.draw_chart())

        self.update_chart_controls()
        self.root.after(50, self.process_events)

    @staticmethod
    def _add_entry(parent, label, variable, width):
        ttk.Label(parent, text=label).pack(side=tk.LEFT, padx=(6, 3))
        ttk.Entry(parent, textvariable=variable, width=width).pack(side=tk.LEFT)

    def connect(self):
        if self.worker is not None and self.worker.is_alive():
            return
        try:
            host = self.host_var.get().strip()
            command_port = int(self.command_port_var.get())
            telemetry_port = int(self.telemetry_port_var.get())
            if not host or not 1 <= command_port <= 65535 or not 1 <= telemetry_port <= 65535:
                raise ValueError
        except ValueError:
            messagebox.showerror("Connexion invalide", "Vérifiez l'adresse IP et les ports.")
            return

        self.commands = queue.Queue()
        self.samples.clear()
        self.setpoint = 0
        self.latest_pulses = None
        self.rotation_start_pulses = None
        self.rotation_target_pulses = None
        self.live_view = True
        self.view_end = 0.0
        self.update_chart_controls()
        self.started_at = time.monotonic()
        self.status_var.set(f"Connexion à {host}…")
        self.connect_button.configure(state=tk.DISABLED)
        self.worker = threading.Thread(
            target=network_worker,
            args=(host, command_port, telemetry_port, self.commands, self.events),
            daemon=True,
        )
        self.worker.start()

    def move(self, direction):
        speed = self.speed_var.get()
        self.commands.put(f"MOVE {speed} {direction}")
        self.status_var.set(f"Commande envoyée : {direction.lower()} à {speed}")

    def stop(self):
        self.commands.put("STOP")
        self.status_var.set("Arrêt demandé…")

    def rotate(self):
        try:
            command = format_rotate_command(int(self.rotation_angle_var.get()))
        except ValueError as error:
            messagebox.showerror("Angle invalide", str(error))
            return
        self.commands.put(command)
        self.status_var.set(f"Rotation demandée : {command.split()[1]}°")

    def process_events(self):
        chart_changed = False
        while True:
            try:
                event, value = self.events.get_nowait()
            except queue.Empty:
                break

            if event == "connected":
                self.connected = True
                self.status_var.set("Connecté — choisissez une consigne puis Avancer ou Reculer.")
                self.set_controls(True)
            elif event == "telemetry":
                elapsed = time.monotonic() - self.started_at
                self.latest_pulses = (
                    value["left_pulses"],
                    value["right_pulses"],
                )
                if self.rotation_target_pulses is not None:
                    if self.rotation_start_pulses is None:
                        self.rotation_start_pulses = self.latest_pulses
                    elif rotation_completed(
                        self.rotation_start_pulses,
                        self.latest_pulses,
                        self.rotation_target_pulses,
                    ):
                        self.setpoint = 0
                        self.rotation_start_pulses = None
                        self.rotation_target_pulses = None
                self.samples.append((
                    elapsed,
                    self.setpoint,
                    value["left_speed"],
                    value["right_speed"],
                ))
                chart_changed = True
                self.readings_var.set(
                    f"Consigne : {self.setpoint}   |   "
                    f"Gauche : {value['left_speed']} ({value['left_pulses']} impulsions)   |   "
                    f"Droite : {value['right_speed']} ({value['right_pulses']} impulsions)"
                )
            elif event == "command":
                command, response = value
                if response.startswith("OK"):
                    if command == "STOP":
                        self.setpoint = 0
                        self.rotation_start_pulses = None
                        self.rotation_target_pulses = None
                    elif command.startswith("MOVE "):
                        self.setpoint = int(command.split()[1])
                        self.rotation_start_pulses = None
                        self.rotation_target_pulses = None
                    elif command.startswith("ROTATE "):
                        angle = int(command.split()[1])
                        self.rotation_start_pulses = self.latest_pulses
                        self.rotation_target_pulses = abs(angle) if angle else None
                        self.setpoint = ROTATION_SPEED if angle else 0
                    self.status_var.set(f"{response.strip()} — consigne {self.setpoint}")
            elif event == "warning":
                self.status_var.set(value)
            elif event == "error":
                self.status_var.set(f"Erreur : {value}")
            elif event == "disconnected":
                self.connected = False
                self.set_controls(False)
                if not self.status_var.get().startswith("Erreur :"):
                    self.status_var.set("Déconnecté.")
                self.root.after(50, self.enable_connect_button)

        if chart_changed:
            self.update_chart_controls()
            self.draw_chart()
        self.root.after(50, self.process_events)

    def pause_chart(self):
        self.live_view = False
        if self.samples:
            self.view_end = self.samples[-1][0]
        self.selected_time_var.set(f"{self.view_end:.1f}")
        self.update_chart_controls()
        self.draw_chart()

    def resume_live(self):
        self.live_view = True
        self.update_chart_controls()
        self.draw_chart()

    def zoom_in(self):
        self.window_seconds = max(MIN_CHART_SECONDS, self.window_seconds / 2)
        self.update_chart_controls()
        self.draw_chart()

    def zoom_out(self):
        self.window_seconds = min(MAX_CHART_SECONDS, self.window_seconds * 2)
        self.update_chart_controls()
        self.draw_chart()

    def on_timeline_changed(self, value):
        if self.updating_timeline or self.live_view:
            return
        self.view_end = float(value)
        self.selected_time_var.set(f"{self.view_end:.1f}")
        self.draw_chart()

    def seek_chart(self):
        if not self.samples:
            messagebox.showerror("Aucune télémétrie", "Aucun échantillon à afficher.")
            return
        try:
            selected_time = float(self.selected_time_var.get())
        except ValueError:
            messagebox.showerror("Temps invalide", "Saisissez un temps en secondes.")
            return

        oldest = self.samples[0][0]
        latest = self.samples[-1][0]
        if not math.isfinite(selected_time) or not oldest <= selected_time <= latest:
            messagebox.showerror(
                "Temps hors historique",
                f"Choisissez un temps entre {oldest:.1f} et {latest:.1f} secondes.",
            )
            return

        self.live_view = False
        self.view_end = selected_time
        self.update_chart_controls()
        self.draw_chart()

    def update_chart_controls(self):
        self.pause_button.configure(
            state=tk.DISABLED if not self.live_view else tk.NORMAL
        )
        self.live_button.configure(
            state=tk.NORMAL if not self.live_view else tk.DISABLED
        )
        self.selected_time_entry.configure(
            state=tk.DISABLED if self.live_view else tk.NORMAL
        )
        if self.samples:
            oldest = self.samples[0][0]
            latest = self.samples[-1][0]
            previous_view_end = self.view_end
            self.view_end = latest if self.live_view else min(
                max(self.view_end, oldest), latest
            )
            if self.live_view or self.view_end != previous_view_end:
                self.selected_time_var.set(f"{self.view_end:.1f}")
            self.updating_timeline = True
            self.timeline_scale.configure(from_=oldest, to=max(oldest, latest))
            self.timeline_scale.set(self.view_end)
            self.timeline_scale.configure(
                state=tk.DISABLED if self.live_view else tk.NORMAL
            )
            self.updating_timeline = False
        else:
            self.timeline_scale.configure(state=tk.DISABLED)
        self.chart_window_var.set(
            f"Fenêtre : {self.window_seconds:g} s"
        )

    def set_controls(self, enabled):
        state = tk.NORMAL if enabled else tk.DISABLED
        self.forward_button.configure(state=state)
        self.reverse_button.configure(state=state)
        self.stop_button.configure(state=state)
        self.rotation_angle.configure(state="normal" if enabled else "disabled")
        self.rotate_button.configure(state=state)
        self.connect_button.configure(text="Déconnecter" if enabled else "Connecter",
                                      state=state)
        self.connect_button.configure(command=self.disconnect if enabled else self.connect)

    def enable_connect_button(self):
        if self.worker is None or not self.worker.is_alive():
            self.connect_button.configure(state=tk.NORMAL)
        else:
            self.root.after(50, self.enable_connect_button)

    def disconnect(self):
        if self.connected:
            self.status_var.set("Déconnexion — envoi de STOP…")
            self.commands.put("STOP")
            self.commands.put(None)
            self.set_controls(False)

    def draw_chart(self):
        canvas = self.canvas
        canvas.delete("all")
        width = canvas.winfo_width()
        height = canvas.winfo_height()
        if width < 120 or height < 120:
            return

        left, right, top, bottom = 58, width - 18, 20, height - 38
        chart_width = right - left
        chart_height = bottom - top
        start_time, end_time = chart_window_bounds(
            self.samples, self.live_view, self.view_end, self.window_seconds
        )
        time_span = max(end_time - start_time, 0.001)
        for value in range(0, 256, 64):
            y = bottom - value / 255 * chart_height
            canvas.create_line(left, y, right, y, fill="#dddddd")
            canvas.create_text(left - 8, y, text=str(value), anchor=tk.E, fill="#555555")
        canvas.create_text(13, top + chart_height / 2, text="Vitesse (0–255)",
                           angle=90, fill="#555555")
        for fraction in (0, 1 / 3, 2 / 3, 1):
            x = left + fraction * chart_width
            canvas.create_line(x, top, x, bottom, fill="#eeeeee")
            canvas.create_text(
                x, bottom + 16,
                text=f"{start_time + fraction * time_span:.1f}s",
                anchor=tk.CENTER, fill="#555555",
            )

        visible = [
            sample for sample in self.samples
            if start_time <= sample[0] <= end_time
        ]
        self.chart_window_var.set(
            f"{'En direct' if self.live_view else 'Pause'} — "
            f"{start_time:.1f} à {end_time:.1f} s "
            f"(fenêtre {self.window_seconds:g} s)"
        )
        series = (
            (1, "#333333", "Consigne"),
            (2, "#1976d2", "Moteur gauche"),
            (3, "#e67e22", "Moteur droit"),
        )
        for index, color, _label in series:
            points = []
            for sample in visible:
                x = left + (sample[0] - start_time) / time_span * chart_width
                y = bottom - sample[index] / 255 * chart_height
                points.extend((x, y))
            if len(points) >= 4:
                canvas.create_line(*points, fill=color, width=2)

        legend_x = left + 8
        for _index, color, label in series:
            canvas.create_line(legend_x, top + 8, legend_x + 22, top + 8,
                               fill=color, width=2)
            canvas.create_text(legend_x + 27, top + 8, text=label,
                               anchor=tk.W, fill="#333333")
            legend_x += 140

    def close(self):
        if self.worker is not None and self.worker.is_alive():
            if self.connected:
                self.commands.put("STOP")
            self.commands.put(None)
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(
        description="Affiche les consignes et vitesses des moteurs depuis l'ESP32."
    )
    parser.add_argument("--host", default=DEFAULT_HOST, help="Adresse IP de l'ESP32")
    parser.add_argument("--command-port", type=int, default=DEFAULT_COMMAND_PORT)
    parser.add_argument("--telemetry-port", type=int, default=DEFAULT_TELEMETRY_PORT)
    arguments = parser.parse_args()

    try:
        load_tkinter()
    except RuntimeError as error:
        parser.error(str(error))

    root = tk.Tk()
    MotorPidTuner(root, arguments.host, arguments.command_port,
                  arguments.telemetry_port)
    root.mainloop()


if __name__ == "__main__":
    main()
