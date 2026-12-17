import gc
import math
import os
import queue
import threading
import time
from collections import deque
import tkinter as tk
from tkinter import ttk

import serial
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

# Initial settings
DEFAULT_PORT = "COM10"
BAUD_RATE = 9600
CSV_FILE = "sensor_measurements.csv"
MAX_POINTS = 100
CSV_FLUSH_BATCH = 25
CSV_FLUSH_INTERVAL = 2.0

# Sensor matrix dimensions
NUM_ROWS = 4
NUM_COLS = 5
NUM_CHANNELS = 8


class BluetoothMonitorApp:
    """Bidirectional GUI application to control, monitor, plot, and log a 4x5 sensor matrix over Bluetooth."""

    def __init__(self, root):
        self.root = root
        self.root.title("Resistance Monitor - 4x5 Matrix (160 Sensors)")
        self.root.geometry("1260x780")

        # Thread-safe command queue and synchronization control
        self.tx_queue = queue.Queue()
        self.read_thread = None
        self.stop_event = threading.Event()
        self.lock = threading.Lock()

        # Shared state updated by worker thread and consumed strictly by main UI thread
        self.matrix_coords = [
            (r, c) for r in range(NUM_ROWS) for c in range(NUM_COLS)
        ]
        self.matrix_data = self._create_matrix_structure()
        self.selected_cell = (0, 0)
        self.last_received_coord = None
        self.pinned_sensors = []  # List of tuples (row, col, channel)
        self.has_new_data = False

        self.status_state = ("Serial: Disconnected", "black")
        self.arduino_mode_state = ("Arduino Mode: Waiting...", "#1d4ed8")
        self.raw_log_text = "Waiting for data..."

        # Cache last rendered UI states to avoid redundant Tk/Matplotlib work
        self._rendered_status = None
        self._rendered_mode = None
        self._rendered_raw = None
        self._last_legend_labels = None
        self._btn_render_cache = {}
        self._last_coord_info_text = None
        self._channel_text_cache = [None] * NUM_CHANNELS
        self._pin_text_cache = [None] * NUM_CHANNELS
        self._last_frame_title = None
        self._last_plot_signature = None
        self._redraw_counter = 0

        # Open 160-column CSV file (one column per channel of each matrix coordinate)
        self.csv_file = self._init_csv_file()

        self._build_ui()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        # Start initial serial connection and UI refresh loop
        self.restart_connection()
        self.update_ui()

    def _init_csv_file(self):
        """Opens the CSV file with 160 dedicated columns M(r,c)_CHx, backing up incompatible headers."""
        header_cols = [
            f"M({r},{c})_CH{ch}"
            for (r, c) in self.matrix_coords
            for ch in range(NUM_CHANNELS)
        ]
        expected_header = ",".join(header_cols)

        if os.path.exists(CSV_FILE) and os.path.getsize(CSV_FILE) > 0:
            with open(CSV_FILE, "r", encoding="utf-8", errors="ignore") as f:
                first_line = f.readline().strip()
            if first_line != expected_header:
                backup_name = f"sensor_measurements_backup_{int(time.time())}.csv"
                os.replace(CSV_FILE, backup_name)

        file_exists = os.path.exists(CSV_FILE) and os.path.getsize(CSV_FILE) > 0
        csv_handle = open(CSV_FILE, "a", newline="", encoding="utf-8")
        if not file_exists:
            csv_handle.write(expected_header + "\n")
            csv_handle.flush()
        return csv_handle

    def _create_matrix_structure(self):
        """Creates an isolated storage dictionary for every (row, col) coordinate in the matrix."""
        structure = {}
        for r, c in self.matrix_coords:
            structure[(r, c)] = {
                "current": [None] * NUM_CHANNELS,
                "history": [deque(maxlen=MAX_POINTS) for _ in range(NUM_CHANNELS)],
                "has_data": False,
            }
        return structure

    def _build_ui(self):
        """Builds all Tkinter widgets and embeds the Matplotlib figure."""
        # --- Top Bar: Connection, Hardware Target Control & Plot Options ---
        top_container = ttk.Frame(self.root, padding=(10, 8, 10, 6))
        top_container.pack(side=tk.TOP, fill=tk.X)

        # Row 1: Serial Connection & Status
        row1 = ttk.Frame(top_container)
        row1.pack(side=tk.TOP, fill=tk.X, pady=(0, 6))

        ttk.Label(row1, text="COM Port:").pack(side=tk.LEFT, padx=(0, 5))
        self.entry_port = ttk.Entry(row1, width=10)
        self.entry_port.insert(0, DEFAULT_PORT)
        self.entry_port.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_reconnect = ttk.Button(
            row1, text="Restart Connection", command=self.restart_connection
        )
        self.btn_reconnect.pack(side=tk.LEFT, padx=(0, 16))

        self.lbl_status = ttk.Label(
            row1, text="Serial: Disconnected", font=("Segoe UI", 10, "bold")
        )
        self.lbl_status.pack(side=tk.LEFT, padx=(0, 20))

        self.lbl_arduino_mode = ttk.Label(
            row1,
            text="Arduino Mode: Waiting...",
            font=("Segoe UI", 10, "bold"),
            foreground="#1d4ed8",
        )
        self.lbl_arduino_mode.pack(side=tk.LEFT)

        # Row 2: Hardware Measurement Target Dropdown & Plot Controls
        row2 = ttk.Frame(top_container)
        row2.pack(side=tk.TOP, fill=tk.X)

        ttk.Label(
            row2, text="Arduino Measure Target:", font=("Segoe UI", 9, "bold")
        ).pack(side=tk.LEFT, padx=(0, 6))

        col_options = [f"Column {c + 1} (C{c})" for c in range(NUM_COLS)]
        cell_options = [f"M({r},{c})" for (r, c) in self.matrix_coords]
        target_options = ["Sweep (All Cells)"] + col_options + cell_options

        self.combo_target = ttk.Combobox(
            row2,
            values=target_options,
            state="readonly",
            width=18,
            font=("Consolas", 9),
        )
        self.combo_target.set("Sweep (All Cells)")
        self.combo_target.pack(side=tk.LEFT, padx=(0, 6))
        self.combo_target.bind("<<ComboboxSelected>>", self.on_target_selected)

        self.btn_apply_target = ttk.Button(
            row2, text="Apply", width=7, command=self.on_target_selected
        )
        self.btn_apply_target.pack(side=tk.LEFT, padx=(0, 14))

        self.btn_recalibrate = ttk.Button(
            row2, text="Recalibrate DPots", command=self.trigger_recalibration
        )
        self.btn_recalibrate.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_clear = ttk.Button(
            row2, text="Clear History", command=self.clear_history
        )
        self.btn_clear.pack(side=tk.LEFT, padx=(0, 15))

        self.var_auto_follow = tk.BooleanVar(value=True)
        self.chk_auto_follow = ttk.Checkbutton(
            row2,
            text="Auto-follow active cell",
            variable=self.var_auto_follow,
        )
        self.chk_auto_follow.pack(side=tk.LEFT)

        # --- Main Body ---
        body_frame = ttk.Frame(self.root, padding=(10, 0, 10, 10))
        body_frame.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # Left Panel: 4x5 View Grid + Active Cell Channels + Cross-Cell Comparison
        side_frame = ttk.Frame(body_frame)
        side_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))

        # 1) 4x5 View-Only Selector Grid
        matrix_frame = ttk.LabelFrame(
            side_frame, text="View Matrix Cell (Display Only)", padding=8
        )
        matrix_frame.pack(fill=tk.X, pady=(0, 8))

        grid_container = ttk.Frame(matrix_frame)
        grid_container.pack()

        for c in range(NUM_COLS):
            ttk.Label(
                grid_container, text=f"C{c}", font=("Segoe UI", 8, "bold")
            ).grid(row=0, column=c + 1, pady=(0, 2))

        self.matrix_buttons = {}
        for r in range(NUM_ROWS):
            ttk.Label(
                grid_container, text=f"R{r}", font=("Segoe UI", 8, "bold")
            ).grid(row=r + 1, column=0, padx=(0, 4))

            for c in range(NUM_COLS):
                btn = tk.Button(
                    grid_container,
                    text=f"({r},{c})",
                    width=6,
                    font=("Consolas", 9, "bold"),
                    relief=tk.GROOVE,
                    bd=2,
                    cursor="hand2",
                    command=lambda row=r, col=c: self.select_view_cell(row, col, manual=True),
                )
                btn.grid(row=r + 1, column=c + 1, padx=2, pady=2)
                self.matrix_buttons[(r, c)] = btn

        self.lbl_coord_info = ttk.Label(
            matrix_frame,
            text="Viewing: M(0,0) | Last read: (-, -)",
            font=("Segoe UI", 8),
        )
        self.lbl_coord_info.pack(pady=(6, 0))

        # 2) Current Readings for the 8 Channels of the Viewed Cell
        self.channels_frame = ttk.LabelFrame(
            side_frame, text="Cell Resistors M(0,0)", padding=8
        )
        self.channels_frame.pack(fill=tk.X, pady=(0, 8))

        self.visibility_vars = []
        self.value_labels = []
        self.pin_buttons = []
        self.colors = [
            "#1f77b4", "#ff7f0e", "#2ca02c", "#d62728",
            "#9467bd", "#8c564b", "#e377c2", "#17becf",
            "#bcbd22", "#393b79", "#637939", "#8c6d31",
        ]

        for i in range(NUM_CHANNELS):
            row_frame = ttk.Frame(self.channels_frame)
            row_frame.pack(fill=tk.X, pady=2)

            vis_var = tk.BooleanVar(value=True)
            self.visibility_vars.append(vis_var)

            chk = ttk.Checkbutton(
                row_frame,
                text=f"CH{i}:",
                variable=vis_var,
                command=self.request_redraw,
            )
            chk.pack(side=tk.LEFT)

            btn_pin = ttk.Button(
                row_frame,
                text="📌",
                width=3,
                command=lambda ch=i: self.toggle_pin_sensor(ch),
            )
            btn_pin.pack(side=tk.RIGHT, padx=(4, 0))
            self.pin_buttons.append(btn_pin)

            lbl_val = tk.Label(
                row_frame,
                text="--",
                font=("Consolas", 11, "bold"),
                fg=self.colors[i],
                width=11,
                anchor="e",
            )
            lbl_val.pack(side=tk.RIGHT)
            self.value_labels.append(lbl_val)

        # 3) Pinned Sensors Panel for Cross-Cell Comparison
        comp_frame = ttk.LabelFrame(
            side_frame, text="Cross-Cell Comparison (Pinned)", padding=8
        )
        comp_frame.pack(fill=tk.BOTH, expand=True)

        comp_top = ttk.Frame(comp_frame)
        comp_top.pack(fill=tk.X, pady=(0, 4))

        ttk.Label(
            comp_top,
            text="Use 📌 above to pin sensors:",
            font=("Segoe UI", 8),
        ).pack(side=tk.LEFT)

        ttk.Button(
            comp_top, text="Clear", width=7, command=self.clear_pinned
        ).pack(side=tk.RIGHT)

        self.pinned_listbox = tk.Listbox(
            comp_frame, height=5, font=("Consolas", 9), selectmode=tk.SINGLE
        )
        self.pinned_listbox.pack(fill=tk.BOTH, expand=True)
        self.pinned_listbox.bind("<Double-Button-1>", self.remove_selected_pinned)

        # Right Panel: Real-Time Matplotlib Chart
        plot_frame = ttk.Frame(body_frame)
        plot_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self.fig = Figure(figsize=(7, 5), dpi=100)
        self.ax = self.fig.add_subplot(111)
        self.ax.set_title("Resistance Variation - Cell M(0,0)")
        self.ax.set_xlabel("Recent samples")
        self.ax.set_ylabel("Resistance (Ω)")
        self.ax.grid(True, linestyle="--", alpha=0.5)

        self.lines = []
        for idx in range(12):
            (line,) = self.ax.plot(
                [], [], color=self.colors[idx % len(self.colors)], linewidth=1.8
            )
            line.set_visible(False)
            self.lines.append(line)

        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # --- Bottom Bar: Raw Serial Diagnostics ---
        log_frame = ttk.LabelFrame(
            self.root, text="Last Raw Serial Data (Diagnostics)", padding=6
        )
        log_frame.pack(side=tk.BOTTOM, fill=tk.X, padx=10, pady=(0, 10))

        self.lbl_raw = ttk.Label(
            log_frame, text="Waiting for data...", font=("Consolas", 9)
        )
        self.lbl_raw.pack(side=tk.LEFT, fill=tk.X)

        self._update_matrix_appearance()

    # ===============================
    # THREAD-SAFE STATE SETTERS
    # ===============================

    def _set_status_state(self, text, color="black"):
        with self.lock:
            self.status_state = (text, color)

    def _set_arduino_mode_state(self, text, color="#1d4ed8"):
        with self.lock:
            self.arduino_mode_state = (text, color)

    def _set_raw_log_state(self, text):
        with self.lock:
            self.raw_log_text = text

    # ===============================
    # HARDWARE TARGET CONTROL (TX QUEUE)
    # ===============================

    def enqueue_serial_command(self, command):
        """Queues an ASCII command to be sent safely by the serial worker thread."""
        self.tx_queue.put(command)

    def on_target_selected(self, _event=None):
        """Handles dropdown selection to switch Arduino between full sweep, single column, or single cell."""
        selection = self.combo_target.get().strip()

        if selection == "Sweep (All Cells)":
            self.enqueue_serial_command("S\n")
            self.var_auto_follow.set(True)
            self._set_arduino_mode_state("Arduino Mode: Full Sweep (Requested)", "#1d4ed8")
        elif selection.startswith("Column ") and "(C" in selection and selection.endswith(")"):
            try:
                col_str = selection.split("(C")[1][:-1]
                col = int(col_str)
                if 0 <= col < NUM_COLS:
                    self.enqueue_serial_command(f"B,{col}\n")
                    self.var_auto_follow.set(True)
                    self.select_view_cell(0, col, manual=False)
                    self._set_arduino_mode_state(
                        f"Arduino Mode: Column {col + 1} (C{col}) (Requested)",
                        "#0f766e",
                    )
            except ValueError:
                pass
        elif selection.startswith("M(") and selection.endswith(")"):
            coords = selection[2:-1].split(",")
            if len(coords) == 2:
                try:
                    row = int(coords[0])
                    col = int(coords[1])
                    self.enqueue_serial_command(f"M,{row},{col}\n")
                    self.var_auto_follow.set(False)
                    self.select_view_cell(row, col, manual=False)
                    self._set_arduino_mode_state(
                        f"Arduino Mode: Single Cell M({row},{col}) (Requested)",
                        "#15803d",
                    )
                except ValueError:
                    pass

    def trigger_recalibration(self):
        """Queues a recalibration command ('C') for the Arduino DPots."""
        self.enqueue_serial_command("C\n")
        self._set_arduino_mode_state("Arduino Mode: Calibrating (Requested)...", "#d97706")

    # ===============================
    # VIEW-ONLY CELL SELECTION & PINS
    # ===============================

    def select_view_cell(self, row, col, manual=False):
        """Changes which matrix cell is displayed on the UI without sending serial commands."""
        if manual:
            self.var_auto_follow.set(False)
        with self.lock:
            self.selected_cell = (row, col)
            self.has_new_data = True

    def toggle_pin_sensor(self, channel):
        """Pins or unpins a specific sensor M(row, col)-CHx for cross-cell comparison."""
        with self.lock:
            r, c = self.selected_cell
            sensor_id = (r, c, channel)
            if sensor_id in self.pinned_sensors:
                self.pinned_sensors.remove(sensor_id)
            elif len(self.pinned_sensors) < len(self.lines):
                self.pinned_sensors.append(sensor_id)
            self.has_new_data = True

    def remove_selected_pinned(self, _event=None):
        """Removes the double-clicked sensor from the pinned comparison list."""
        selection = self.pinned_listbox.curselection()
        if not selection:
            return
        idx = selection[0]
        with self.lock:
            if 0 <= idx < len(self.pinned_sensors):
                self.pinned_sensors.pop(idx)
                self.has_new_data = True

    def clear_pinned(self):
        """Clears all pinned sensors and returns the plot to single-cell view."""
        with self.lock:
            self.pinned_sensors.clear()
            self.has_new_data = True

    def _update_matrix_appearance(self):
        """Updates only the matrix buttons whose text or colors actually changed."""
        with self.lock:
            sel = self.selected_cell
            last = self.last_received_coord
            states = {
                coord: info["has_data"] for coord, info in self.matrix_data.items()
            }

        for (r, c), btn in self.matrix_buttons.items():
            is_selected = (r, c) == sel
            is_active = (r, c) == last
            has_data = states.get((r, c), False)

            label = f"[{r},{c}]" if is_active else f"({r},{c})"
            if is_selected and is_active:
                visual = (label, "#1d4ed8", "white")
            elif is_selected:
                visual = (label, "#2563eb", "white")
            elif is_active:
                visual = (label, "#16a34a", "white")
            elif has_data:
                visual = (label, "#dbeafe", "#1e3a8a")
            else:
                visual = (label, "#f3f4f6", "#374151")

            if self._btn_render_cache.get((r, c)) != visual:
                btn.config(text=visual[0], bg=visual[1], fg=visual[2])
                self._btn_render_cache[(r, c)] = visual

        last_str = f"({last[0]}, {last[1]})" if last else "(-, -)"
        info_text = f"Viewing: M({sel[0]},{sel[1]}) | Last read: {last_str}"
        if info_text != self._last_coord_info_text:
            self.lbl_coord_info.config(text=info_text)
            self._last_coord_info_text = info_text

    # ===============================
    # SERIAL PACKET PARSING & LOOP
    # ===============================

    def _handle_status_packet(self, parts):
        """Updates shared state indicators based on STATUS messages sent by the Arduino."""
        if len(parts) < 2:
            return
        code = parts[1].upper()
        if code in ("INICIANDO_CALIBRACAO", "RECALIBRANDO"):
            self._set_arduino_mode_state("Arduino Mode: Calibrating DPots...", "#d97706")
        elif code == "CALIBRACAO_CONCLUIDA":
            self._set_arduino_mode_state("Arduino Mode: Measurement Ready", "#15803d")
        elif code == "MODO_SWEEP":
            self._set_arduino_mode_state("Arduino Mode: Full Sweep", "#1d4ed8")
        elif code == "MODO_COLUNA" and len(parts) >= 3:
            try:
                col_idx = int(parts[2])
                self._set_arduino_mode_state(
                    f"Arduino Mode: Column {col_idx + 1} (C{col_idx})", "#0f766e"
                )
            except ValueError:
                self._set_arduino_mode_state(
                    f"Arduino Mode: Column C{parts[2]}", "#0f766e"
                )
        elif code == "MODO_FIXO" and len(parts) >= 4:
            self._set_arduino_mode_state(
                f"Arduino Mode: Single Cell M({parts[2]},{parts[3]})", "#15803d"
            )

    def _parse_data_line(self, line):
        """
        Parses incoming Arduino packets strictly on the worker thread:
        - STATUS,...
        - CALIB,Row,Col,CH0..CH7
        - MEDID,Row,Col,CH0..CH7
        """
        parts = [p.strip() for p in line.split(",")]
        if not parts:
            return None

        header = parts[0].upper()
        if header == "STATUS":
            self._handle_status_packet(parts)
            return None

        if header not in ("MEDID", "CALIB") or len(parts) < 11:
            return None

        try:
            row = int(float(parts[1]))
            col = int(float(parts[2]))
            values = [float(parts[i]) for i in range(3, 11)]
            # Reject NaN or Inf values produced by serial line noise
            if not all(math.isfinite(v) for v in values):
                return None
            return header, row, col, values
        except ValueError:
            return None

    def _drain_tx_queue(self, ser):
        """
        Sends queued commands on the serial worker thread, coalescing rapid mode
        changes so only the latest target command is transmitted.
        """
        latest_mode_cmd = None
        recalibrate_cmd = False

        while True:
            try:
                cmd = self.tx_queue.get_nowait()
                if cmd.strip().upper() == "C":
                    recalibrate_cmd = True
                else:
                    latest_mode_cmd = cmd
            except queue.Empty:
                break

        if latest_mode_cmd is not None:
            ser.write(latest_mode_cmd.encode("utf-8"))
            ser.flush()
            self._set_raw_log_state(f"Sent command: {latest_mode_cmd.strip()}")

        if recalibrate_cmd:
            ser.write(b"C\n")
            ser.flush()
            self._set_raw_log_state("Sent command: C")

    def _flush_csv_buffer(self, csv_buffer):
        """Writes accumulated 160-column rows to disk in a single batch."""
        if not csv_buffer:
            return
        try:
            self.csv_file.write("\n".join(csv_buffer) + "\n")
            self.csv_file.flush()
        except Exception:
            pass
        csv_buffer.clear()

    def close_current_connection(self):
        """Signals the background reader thread to stop and waits for it to release the port."""
        self.stop_event.set()
        if self.read_thread is not None and self.read_thread.is_alive():
            self.read_thread.join(timeout=1.5)

    def restart_connection(self):
        """Closes any active Bluetooth serial session and opens a fresh connection."""
        port = self.entry_port.get().strip()
        if not port:
            self._set_status_state("Serial: Enter a valid COM port", "red")
            return

        self.close_current_connection()
        self.stop_event.clear()

        # Discard stale commands from previous session
        while not self.tx_queue.empty():
            try:
                self.tx_queue.get_nowait()
            except queue.Empty:
                break

        self._set_status_state(f"Serial: Connecting to {port}...", "#d97706")
        self._set_raw_log_state("Opening serial port...")

        self.read_thread = threading.Thread(
            target=self._serial_loop, args=(port,), daemon=True
        )
        self.read_thread.start()

    def _serial_loop(self, port):
        """Single-owner serial worker with batch RX draining and buffered CSV logging."""
        ser = None
        csv_buffer = []
        last_csv_flush = time.monotonic()

        try:
            ser = serial.Serial(port, BAUD_RATE, timeout=0.03)
            time.sleep(0.2)
            ser.reset_input_buffer()

            if self.stop_event.is_set():
                return

            self._set_status_state(f"Serial: Connected ({port})", "green")
            self._set_raw_log_state("Connected. Waiting for Arduino packets...")

            while not self.stop_event.is_set():
                # 1. Flush any pending TX commands safely on this thread
                self._drain_tx_queue(ser)

                # 2. Drain up to 50 buffered RX lines per cycle to prevent OS COM backlog
                lines_read = 0
                while not self.stop_event.is_set() and lines_read < 50:
                    if lines_read > 0 and ser.in_waiting == 0:
                        break

                    raw = ser.readline()
                    if not raw:
                        break

                    lines_read += 1
                    line = raw.decode("utf-8", errors="ignore").strip()
                    if not line:
                        continue

                    self._set_raw_log_state(f"Received: {line}")

                    parsed = self._parse_data_line(line)
                    if parsed is not None:
                        pkt_type, row, col, values = parsed
                        coord = (row, col)

                        if pkt_type == "CALIB":
                            with self.lock:
                                self.last_received_coord = coord
                                self.arduino_mode_state = (
                                    f"Arduino Mode: Calibrating M({row},{col})...",
                                    "#d97706",
                                )
                                self.has_new_data = True
                            continue

                        with self.lock:
                            self.last_received_coord = coord

                            if coord in self.matrix_data:
                                cell = self.matrix_data[coord]
                                cell["has_data"] = True
                                for i, val in enumerate(values):
                                    cell["current"][i] = val
                                    cell["history"][i].append(val)

                                if self.var_auto_follow.get():
                                    self.selected_cell = coord

                                csv_row = [
                                    f"{val:.2f}" if val is not None else ""
                                    for rc in self.matrix_coords
                                    for val in self.matrix_data[rc]["current"]
                                ]
                                csv_buffer.append(",".join(csv_row))

                            self.has_new_data = True

                # 3. Flush accumulated CSV rows periodically rather than every packet
                now = time.monotonic()
                if len(csv_buffer) >= CSV_FLUSH_BATCH or (
                    csv_buffer and (now - last_csv_flush) >= CSV_FLUSH_INTERVAL
                ):
                    self._flush_csv_buffer(csv_buffer)
                    last_csv_flush = now

        except serial.SerialException as e:
            if not self.stop_event.is_set():
                self._set_status_state(f"Serial: Failed to connect to {port}", "red")
                self._set_raw_log_state(f"Serial Error: {e}")
        except Exception as e:
            if not self.stop_event.is_set():
                self._set_status_state(f"Serial: Error ({e})", "red")
                self._set_raw_log_state(f"Error: {e}")
        finally:
            self._flush_csv_buffer(csv_buffer)
            if ser is not None and ser.is_open:
                try:
                    ser.close()
                except Exception:
                    pass

    def request_redraw(self):
        """Flags the UI loop to redraw the chart on the next frame."""
        with self.lock:
            self.has_new_data = True

    def clear_history(self):
        """Resets all stored measurements across the entire 4x5 matrix."""
        with self.lock:
            self.matrix_data = self._create_matrix_structure()
            self.last_received_coord = None
            self.has_new_data = True

    def update_ui(self):
        """Main-thread periodic callback with caching and synchronous drawing to avoid TkAgg leaks."""
        try:
            with self.lock:
                status_info = self.status_state
                mode_info = self.arduino_mode_state
                raw_text = self.raw_log_text
                needs_refresh = self.has_new_data

                if needs_refresh:
                    sel_r, sel_c = self.selected_cell
                    cell = self.matrix_data[(sel_r, sel_c)]
                    sel_current = list(cell["current"])
                    sel_series = [list(buf) for buf in cell["history"]]

                    pinned = list(self.pinned_sensors)
                    pinned_series = [
                        (
                            r,
                            c,
                            ch,
                            list(self.matrix_data[(r, c)]["history"][ch]),
                            self.matrix_data[(r, c)]["current"][ch],
                        )
                        for (r, c, ch) in pinned
                    ]
                    self.has_new_data = False

            if status_info != self._rendered_status:
                self.lbl_status.config(text=status_info[0], foreground=status_info[1])
                self._rendered_status = status_info

            if mode_info != self._rendered_mode:
                self.lbl_arduino_mode.config(text=mode_info[0], foreground=mode_info[1])
                self._rendered_mode = mode_info

            if raw_text != self._rendered_raw:
                self.lbl_raw.config(text=raw_text)
                self._rendered_raw = raw_text

            if needs_refresh:
                self._update_matrix_appearance()

                frame_title = f"Cell Resistors M({sel_r},{sel_c})"
                if frame_title != self._last_frame_title:
                    self.channels_frame.config(text=frame_title)
                    self._last_frame_title = frame_title

                for i in range(NUM_CHANNELS):
                    val = sel_current[i]
                    val_text = f"{val:.2f}" if val is not None else "--"
                    if val_text != self._channel_text_cache[i]:
                        self.value_labels[i].config(text=val_text)
                        self._channel_text_cache[i] = val_text

                    pin_text = "✓" if (sel_r, sel_c, i) in pinned else "📌"
                    if pin_text != self._pin_text_cache[i]:
                        self.pin_buttons[i].config(text=pin_text)
                        self._pin_text_cache[i] = pin_text

                vis_mask = tuple(v.get() for v in self.visibility_vars)
                if pinned_series:
                    plot_sig = (
                        "PINNED",
                        tuple(
                            (r, c, ch, len(s), s[-1] if s else None)
                            for r, c, ch, s, _ in pinned_series
                        ),
                    )
                else:
                    plot_sig = (
                        "CELL",
                        sel_r,
                        sel_c,
                        vis_mask,
                        tuple((len(s), s[-1] if s else None) for s in sel_series),
                    )

                if plot_sig != self._last_plot_signature and self.root.state() != "iconic":
                    self._last_plot_signature = plot_sig

                    for line in self.lines:
                        line.set_visible(False)
                        line.set_data([], [])

                    legend_handles = []
                    legend_labels = []
                    self.pinned_listbox.delete(0, tk.END)

                    if pinned_series:
                        self.ax.set_title("Comparison of Pinned Matrix Resistors")
                        for idx, (r, c, ch, series, curr_val) in enumerate(pinned_series):
                            val_str = f"{curr_val:.2f}" if curr_val is not None else "--"
                            name = f"M({r},{c})-CH{ch}"
                            self.pinned_listbox.insert(tk.END, f"{name}: {val_str}")

                            if series:
                                line = self.lines[idx]
                                line.set_data(range(len(series)), series)
                                line.set_visible(True)
                                legend_handles.append(line)
                                legend_labels.append(name)
                    else:
                        self.ax.set_title(f"Resistance Variation — Cell M({sel_r},{sel_c})")
                        for i in range(NUM_CHANNELS):
                            if sel_series[i] and vis_mask[i]:
                                name = f"M({sel_r},{sel_c})-CH{i}"
                                line = self.lines[i]
                                line.set_data(range(len(sel_series[i])), sel_series[i])
                                line.set_visible(True)
                                legend_handles.append(line)
                                legend_labels.append(name)

                    if legend_labels != self._last_legend_labels:
                        if legend_handles:
                            self.ax.legend(
                                legend_handles,
                                legend_labels,
                                loc="upper left",
                                ncol=3,
                                fontsize=8,
                            )
                        elif self.ax.get_legend() is not None:
                            self.ax.get_legend().remove()
                        self._last_legend_labels = list(legend_labels)

                    self.ax.relim(visible_only=True)
                    self.ax.autoscale_view()
                    self.canvas.draw()

                    self._redraw_counter += 1
                    if self._redraw_counter >= 250:
                        self._redraw_counter = 0
                        gc.collect()
        finally:
            self.root.after(400, self.update_ui)

    def on_close(self):
        """Gracefully closes the serial port and CSV file when exiting the window."""
        self.close_current_connection()
        try:
            self.csv_file.close()
        except Exception:
            pass
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = BluetoothMonitorApp(root)
    root.mainloop()
