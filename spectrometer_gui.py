import atexit
import csv
import queue
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
import numpy as np
import serial
import serial.tools.list_ports

# ==============================================================================
# Configuration Defaults
# ==============================================================================
BAUD = 115200
MOTOR_STEPS_PER_REV = 2048
EXTERNAL_GEAR_RATIO = 2.0
ACTIVE_CHANNEL = "stage2"   # "stage2" or "stage1"
DEFAULT_PASSES = 3
AGG_METHOD = "median"       # "median" or "mean"
SATURATION_WARN_V = 3.20


# ==============================================================================
# Pico 2 Hardware Driver
# ==============================================================================
def list_serial_ports():
    return [p.device for p in serial.tools.list_ports.comports()]


def find_pico_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        desc = (p.description or "").lower()
        if p.vid == 0x2E8A or "pico" in desc or "rp2" in desc or "usb serial" in desc:
            return p.device
    if len(ports) == 1:
        return ports[0].device
    raise RuntimeError("Could not auto-detect Pico 2. Select a COM port manually.")


class PicoSpectrometer:
    def __init__(self, port=None, baud=BAUD, timeout=1.0, motor_steps_per_rev=MOTOR_STEPS_PER_REV, gear_ratio=EXTERNAL_GEAR_RATIO):
        self.port = port or find_pico_port()
        self.baud = baud
        self.motor_steps_per_rev = int(motor_steps_per_rev)
        self.gear_ratio = float(gear_ratio)
        self.steps_per_rev = int(round(self.motor_steps_per_rev * self.gear_ratio))
        self.ser = serial.Serial(self.port, self.baud, timeout=timeout)
        time.sleep(0.4)

        self._drain_lines(wait_s=0.3)
        self.dark_cal = None
        self.ref_cal = None
        self._closed = False
        atexit.register(self._safe_atexit)

    def step_to_mirror_deg(self, steps):
        return (steps * 360.0) / float(self.steps_per_rev)

    def _drain_lines(self, wait_s=0.2):
        lines = []
        deadline = time.time() + wait_s
        while time.time() < deadline:
            if self.ser.in_waiting:
                raw = self.ser.readline().decode("utf-8", errors="replace").strip()
                if raw:
                    lines.append(raw)
                deadline = time.time() + 0.05
            else:
                time.sleep(0.01)
        return lines

    def _readline(self, timeout_s=15.0):
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            raw = self.ser.readline().decode("utf-8", errors="replace").strip()
            if raw:
                return raw
        raise TimeoutError(f"Timed out after {timeout_s:.1f}s waiting for Pico 2 response.")

    def send_command(self, cmd, expect_prefixes=("OK,", "ERR,", "STATUS,"), timeout_s=20.0):
        self.ser.reset_input_buffer()
        self.ser.write((cmd.strip() + "\n").encode("utf-8"))
        self.ser.flush()

        lines = []
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            line = self._readline(timeout_s=max(0.5, deadline - time.time()))
            lines.append(line)
            if line.startswith(expect_prefixes):
                return lines
        raise TimeoutError(f"Command '{cmd}' timed out after {timeout_s}s.")

    def status(self):
        lines = self.send_command("STATUS", expect_prefixes=("STATUS,", "ERR,"), timeout_s=5.0)
        last = lines[-1]
        if not last.startswith("STATUS,"):
            raise RuntimeError(f"Unexpected STATUS reply: {lines}")
        parsed = {}
        for token in last.split(",")[1:]:
            if "=" in token:
                k, v = token.split("=", 1)
                try:
                    parsed[k] = int(v)
                except ValueError:
                    try:
                        parsed[k] = float(v)
                    except ValueError:
                        parsed[k] = v
        if "step" in parsed:
            parsed["mirror_deg"] = round(self.step_to_mirror_deg(parsed["step"]), 3)
        return parsed

    def led(self, on: bool, settle_s=0.25):
        lines = self.send_command(f"LED {1 if on else 0}", expect_prefixes=("OK,LED,", "ERR,"), timeout_s=5.0)
        if not lines[-1].startswith("OK,LED,"):
            raise RuntimeError(f"LED command failed: {lines}")
        if settle_s > 0:
            time.sleep(settle_s)

    def jog(self, steps: int):
        return self.send_command(f"JOG {int(steps)}", expect_prefixes=("OK,JOG,", "ERR,"), timeout_s=15.0)

    def zero(self):
        return self.send_command("ZERO", expect_prefixes=("OK,ZERO,", "ERR,"), timeout_s=5.0)

    def find_bounds(self, timeout_s=45.0):
        lines = self.send_command("FIND_BOUNDS", expect_prefixes=("OK,BOUNDS,", "ERR,"), timeout_s=timeout_s)
        if lines[-1].startswith("ERR,"):
            raise RuntimeError(f"FIND_BOUNDS failed: {lines[-1]}")
        return lines[-1]

    def scan(self, passes=DEFAULT_PASSES, led_on=True, settle_s=0.3, timeout_per_pass_s=20.0, agg_method=AGG_METHOD):
        self.led(led_on, settle_s=settle_s)
        self.ser.reset_input_buffer()
        self.ser.write(f"SCAN {int(passes)}\n".encode("utf-8"))
        self.ser.flush()

        raw_passes = []
        current_pass = None
        scan_start = scan_end = fw_led = None

        deadline = time.time() + max(15.0, passes * timeout_per_pass_s)
        while time.time() < deadline:
            line = self._readline(timeout_s=max(1.0, deadline - time.time()))
            if line.startswith("ERR,"):
                raise RuntimeError(f"Scan rejected by firmware: {line}")
            elif line.startswith("SCAN_START,"):
                parts = line.split(",")
                scan_start, scan_end, fw_led = int(parts[2]), int(parts[3]), int(parts[4])
                current_pass = {"steps": [], "stage1": [], "stage2": []}
            elif line.startswith("DATA,") and current_pass is not None:
                parts = line.split(",")
                current_pass["steps"].append(int(parts[1]))
                current_pass["stage1"].append(float(parts[3]))
                current_pass["stage2"].append(float(parts[4]))
            elif line.startswith("SCAN_END,") and current_pass is not None:
                raw_passes.append(current_pass)
                current_pass = None
            elif line.startswith("OK,SCAN_COMPLETE"):
                break

        if not raw_passes or scan_start is None or scan_end is None:
            raise RuntimeError("No complete scan passes received from Pico 2.")

        grid_steps = np.arange(scan_start, scan_end + 1, dtype=int)
        grid_deg = self.step_to_mirror_deg(grid_steps)

        s1_list, s2_list = [], []
        for p in raw_passes:
            steps_arr = np.asarray(p["steps"], dtype=float)
            s1_arr = np.asarray(p["stage1"], dtype=float)
            s2_arr = np.asarray(p["stage2"], dtype=float)
            uniq_steps, inv = np.unique(steps_arr, return_inverse=True)
            counts = np.bincount(inv)
            s1_list.append(np.interp(grid_steps, uniq_steps, np.bincount(inv, weights=s1_arr) / counts))
            s2_list.append(np.interp(grid_steps, uniq_steps, np.bincount(inv, weights=s2_arr) / counts))

        s1_passes = np.vstack(s1_list)
        s2_passes = np.vstack(s2_list)

        return {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "passes": len(raw_passes),
            "led": fw_led,
            "scan_start": scan_start,
            "scan_end": scan_end,
            "grid_steps": grid_steps,
            "grid_deg": grid_deg,
            "stage1_mean": np.median(s1_passes, axis=0) if agg_method == "median" else s1_passes.mean(axis=0),
            "stage1_std": s1_passes.std(axis=0),
            "stage2_mean": np.median(s2_passes, axis=0) if agg_method == "median" else s2_passes.mean(axis=0),
            "stage2_std": s2_passes.std(axis=0),
            "stage2_max_V": float(s2_passes.max()),
            "saturated": bool(s2_passes.max() >= SATURATION_WARN_V),
        }

    def park_and_close(self):
        if self._closed:
            return
        try:
            st = self.status()
            if st.get("trusted", 0) == 1:
                self.send_command("PARK", expect_prefixes=("OK,PARKED", "ERR,"), timeout_s=15.0)
            else:
                self.led(False, settle_s=0.0)
        except Exception:
            pass
        finally:
            if self.ser.is_open:
                self.ser.close()
            self._closed = True

    def _safe_atexit(self):
        if not self._closed and self.ser.is_open:
            try:
                self.ser.write(b"LED 0\n")
                self.ser.flush()
            except Exception:
                pass
            self.ser.close()
            self._closed = True


# ==============================================================================
# Desktop GUI Application
# ==============================================================================
class SpectrometerApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Pico 2 Spectrometer")
        self.root.geometry("1120x680")
        self.root.minsize(940, 580)

        self.spec: PicoSpectrometer | None = None
        self.busy = False
        self.ui_queue = queue.Queue()
        self.latest_measurement = None
        self.session_history = []  # List of measurement dicts taken during this session

        self._build_ui()
        self._refresh_ports()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(100, self._poll_queue)

    def _build_ui(self):
        # Main layout: Left sidebar (controls) + Right canvas (live plots)
        sidebar = ttk.Frame(self.root, padding=12, width=320)
        sidebar.pack(side=tk.LEFT, fill=tk.Y)
        sidebar.pack_propagate(False)

        plot_frame = ttk.Frame(self.root, padding=(0, 10, 10, 10))
        plot_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # --- 1. Connection ---
        conn_box = ttk.LabelFrame(sidebar, text="1. Hardware Connection", padding=8)
        conn_box.pack(fill=tk.X, pady=(0, 8))

        port_row = ttk.Frame(port_parent := conn_box)
        port_row.pack(fill=tk.X)
        ttk.Label(port_row, text="Port:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar(value="Auto-detect")
        self.port_combo = ttk.Combobox(port_row, textvariable=self.port_var, width=14, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=4)
        ttk.Button(port_row, text="↻", width=3, command=self._refresh_ports).pack(side=tk.LEFT)

        btn_row = ttk.Frame(conn_box)
        btn_row.pack(fill=tk.X, pady=(6, 0))
        self.connect_btn = ttk.Button(btn_row, text="Connect", command=self._toggle_connect)
        self.connect_btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        self.status_btn = ttk.Button(btn_row, text="Status", command=self._check_status, state=tk.DISABLED)
        self.status_btn.pack(side=tk.LEFT, fill=tk.X, expand=True)

        # Alignment / First-time Setup controls
        align_row = ttk.Frame(conn_box)
        align_row.pack(fill=tk.X, pady=(6, 0))
        self.jog_neg_btn = ttk.Button(align_row, text="Jog -10", width=7, command=lambda: self._run_jog(-10), state=tk.DISABLED)
        self.jog_neg_btn.pack(side=tk.LEFT, padx=(0, 2))
        self.jog_pos_btn = ttk.Button(align_row, text="Jog +10", width=7, command=lambda: self._run_jog(10), state=tk.DISABLED)
        self.jog_pos_btn.pack(side=tk.LEFT, padx=(0, 2))
        self.zero_btn = ttk.Button(align_row, text="Zero", width=6, command=self._run_zero, state=tk.DISABLED)
        self.zero_btn.pack(side=tk.LEFT, padx=(0, 2))
        self.bounds_btn = ttk.Button(align_row, text="Bounds", width=7, command=self._run_bounds, state=tk.DISABLED)
        self.bounds_btn.pack(side=tk.LEFT)

        # --- 2. Scan Settings & Blanking ---
        blank_box = ttk.LabelFrame(sidebar, text="2. Blanking (Dark + Reference)", padding=8)
        blank_box.pack(fill=tk.X, pady=(0, 8))

        opt_row = ttk.Frame(blank_box)
        opt_row.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(opt_row, text="Passes:").pack(side=tk.LEFT)
        self.passes_var = tk.IntVar(value=DEFAULT_PASSES)
        ttk.Spinbox(opt_row, from_=1, to=15, textvariable=self.passes_var, width=4).pack(side=tk.LEFT, padx=(4, 10))

        ttk.Label(opt_row, text="Channel:").pack(side=tk.LEFT)
        self.channel_var = tk.StringVar(value=ACTIVE_CHANNEL)
        ttk.Combobox(opt_row, textvariable=self.channel_var, values=["stage2", "stage1"], width=7, state="readonly").pack(side=tk.LEFT, padx=4)

        self.blank_btn = ttk.Button(blank_box, text="Blank Spectrometer (Insert Blank First)", command=self._run_blank, state=tk.DISABLED)
        self.blank_btn.pack(fill=tk.X)

        self.blank_status_var = tk.StringVar(value="Not blanked yet")
        ttk.Label(blank_box, textvariable=self.blank_status_var, foreground="#555555", font=("Segoe UI", 8)).pack(anchor=tk.W, pady=(4, 0))

        # --- 3. Take Reading ---
        read_box = ttk.LabelFrame(sidebar, text="3. Take Sample Reading", padding=8)
        read_box.pack(fill=tk.X, pady=(0, 8))

        ttk.Label(read_box, text="Sample Name:").pack(anchor=tk.W)
        self.sample_name_var = tk.StringVar(value="Sample_1")
        ttk.Entry(read_box, textvariable=self.sample_name_var).pack(fill=tk.X, pady=(2, 6))

        ttk.Label(read_box, text="Notes (optional):").pack(anchor=tk.W)
        self.notes_var = tk.StringVar(value="")
        ttk.Entry(read_box, textvariable=self.notes_var).pack(fill=tk.X, pady=(2, 8))

        self.read_btn = ttk.Button(read_box, text="Take Reading", command=self._run_reading, state=tk.DISABLED)
        self.read_btn.pack(fill=tk.X)

        # --- 4. Save Spectra ---
        save_box = ttk.LabelFrame(sidebar, text="4. Save Spectra (CSV)", padding=8)
        save_box.pack(fill=tk.X, pady=(0, 8))

        self.autosave_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            save_box,
            text="Auto-append each reading to ./data/",
            variable=self.autosave_var,
        ).pack(anchor=tk.W, pady=(0, 6))

        self.save_one_btn = ttk.Button(save_box, text="Save Current Spectrum As...", command=self._save_current_csv, state=tk.DISABLED)
        self.save_one_btn.pack(fill=tk.X, pady=(0, 4))

        self.save_all_btn = ttk.Button(save_box, text="Export All Session Spectra (0)...", command=self._save_session_csv, state=tk.DISABLED)
        self.save_all_btn.pack(fill=tk.X)

        # --- Log / Status Console ---
        log_box = ttk.LabelFrame(sidebar, text="Activity Log", padding=6)
        log_box.pack(fill=tk.BOTH, expand=True)
        self.log_text = tk.Text(log_box, height=8, wrap=tk.WORD, font=("Consolas", 8), state=tk.DISABLED)
        self.log_text.pack(fill=tk.BOTH, expand=True)

        # --- Matplotlib Figure ---
        self.fig = Figure(figsize=(7.5, 5.5), dpi=100)
        self.ax_raw = self.fig.add_subplot(211)
        self.ax_spec = self.fig.add_subplot(212, sharex=self.ax_raw)
        self.ax_abs = self.ax_spec.twinx()
        self._init_empty_plots()

        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_frame)
        self.canvas.draw()
        toolbar = NavigationToolbar2Tk(self.canvas, plot_frame)
        toolbar.update()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _init_empty_plots(self):
        self.ax_raw.clear()
        self.ax_raw.set_title("Detector Signal (V)")
        self.ax_raw.set_ylabel("Voltage (V)")
        self.ax_raw.grid(True, alpha=0.3)

        self.ax_spec.clear()
        self.ax_abs.clear()
        self.ax_spec.set_title("Transmittance & Absorbance")
        self.ax_spec.set_xlabel("True Mirror Angle (deg)")
        self.ax_spec.set_ylabel("Transmittance (%)", color="tab:green")
        self.ax_abs.set_ylabel("Absorbance (AU)", color="tab:orange")
        self.ax_spec.grid(True, alpha=0.3)
        self.fig.tight_layout()

    def _log(self, msg: str):
        ts = datetime.now().strftime("%H:%M:%S")
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, f"[{ts}] {msg}\n")
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def _refresh_ports(self):
        ports = ["Auto-detect"] + list_serial_ports()
        self.port_combo["values"] = ports
        if self.port_var.get() not in ports:
            self.port_var.set("Auto-detect")

    def _set_controls_state(self):
        connected = self.spec is not None
        blanked = connected and (self.spec.dark_cal is not None) and (self.spec.ref_cal is not None)
        idle = not self.busy

        self.connect_btn.configure(text="Disconnect" if connected else "Connect", state=tk.NORMAL if idle else tk.DISABLED)
        hw_state = tk.NORMAL if (connected and idle) else tk.DISABLED
        for btn in (self.status_btn, self.jog_neg_btn, self.jog_pos_btn, self.zero_btn, self.bounds_btn, self.blank_btn):
            btn.configure(state=hw_state)

        self.read_btn.configure(state=tk.NORMAL if (blanked and idle) else tk.DISABLED)
        self.save_one_btn.configure(state=tk.NORMAL if (self.latest_measurement is not None) else tk.DISABLED)
        self.save_all_btn.configure(
            text=f"Export All Session Spectra ({len(self.session_history)})...",
            state=tk.NORMAL if len(self.session_history) > 0 else tk.DISABLED,
        )

    def _run_worker(self, task_fn, on_success):
        if self.busy:
            return
        self.busy = True
        self._set_controls_state()

        def worker():
            try:
                res = task_fn()
                self.ui_queue.put(("ok", on_success, res))
            except Exception as exc:
                self.ui_queue.put(("err", None, exc))

        threading.Thread(target=worker, daemon=True).start()

    def _poll_queue(self):
        try:
            while True:
                kind, callback, payload = self.ui_queue.get_nowait()
                self.busy = False
                if kind == "err":
                    self._log(f"ERROR: {payload}")
                    messagebox.showerror("Spectrometer Error", str(payload))
                elif callback:
                    callback(payload)
                self._set_controls_state()
        except queue.Empty:
            pass
        self.root.after(100, self._poll_queue)

    # --------------------------------------------------------------------------
    # Hardware Actions
    # --------------------------------------------------------------------------
    def _toggle_connect(self):
        if self.spec is not None:
            self._log("Parking mirror and disconnecting...")
            self.spec.park_and_close()
            self.spec = None
            self.blank_status_var.set("Not blanked yet")
            self._set_controls_state()
            self._log("Disconnected.")
            return

        selected = self.port_var.get()
        port_arg = None if selected == "Auto-detect" else selected
        self._log(f"Connecting ({selected})...")

        def task():
            s = PicoSpectrometer(port=port_arg)
            st = s.status()
            return s, st

        def done(res):
            self.spec, st = res
            self._log(f"Connected on {self.spec.port} | trusted={st.get('trusted')} bounds={st.get('bounds_valid')}")
            if st.get("trusted") != 1:
                self._log("Board LOCKED: align mirror to 0 and click 'Zero', then 'Bounds'.")
            elif st.get("bounds_valid") != 1:
                self._log("Bounds invalid: click 'Bounds' before blanking.")

        self._run_worker(task, done)

    def _check_status(self):
        def task():
            return self.spec.status()

        def done(st):
            self._log(f"Status: step={st.get('step')} ({st.get('mirror_deg')} deg), trusted={st.get('trusted')}, bounds={st.get('bounds_valid')}")

        self._run_worker(task, done)

    def _run_jog(self, steps):
        self._run_worker(
            lambda: self.spec.jog(steps),
            lambda _: self._log(f"Jogged {steps:+d} steps."),
        )

    def _run_zero(self):
        def done(_):
            self.spec.dark_cal = None
            self.spec.ref_cal = None
            self.blank_status_var.set("Re-zeroed — blank required")
            self._log("Zero position set. Click 'Bounds' next.")

        self._run_worker(lambda: self.spec.zero(), done)

    def _run_bounds(self):
        def done(reply):
            self._log(f"Bounds detected: {reply}")

        self._run_worker(lambda: self.spec.find_bounds(), done)

    # --------------------------------------------------------------------------
    # Blanking & Reading
    # --------------------------------------------------------------------------
    def _run_blank(self):
        passes = int(self.passes_var.get())
        channel = self.channel_var.get()
        self._log(f"Blanking ({passes} passes on {channel})... Keep blank in beam.")

        def task():
            dark = self.spec.scan(passes=passes, led_on=False)
            ref = self.spec.scan(passes=passes, led_on=True)
            self.spec.dark_cal = dark
            self.spec.ref_cal = ref
            return dark, ref

        def done(res):
            dark, ref = res
            key = "stage1_mean" if channel == "stage1" else "stage2_mean"
            peak_v = float(ref[key].max())
            now_str = datetime.now().strftime("%H:%M:%S")
            self.blank_status_var.set(f"Blanked at {now_str} (peak {peak_v:.3f} V)")
            self._log(f"Blanking complete. Peak reference = {peak_v:.4f} V.")
            if ref["saturated"] and channel == "stage2":
                self._log("WARNING: Stage 2 saturated (>=3.20V). Switch Channel to 'stage1' and re-blank.")
            self._plot_blank(dark, ref, channel)

        self._run_worker(task, done)

    def _run_reading(self):
        name = self.sample_name_var.get().strip() or "Unnamed_Sample"
        notes = self.notes_var.get().strip()
        passes = int(self.passes_var.get())
        channel = self.channel_var.get()
        self._log(f"Measuring '{name}' ({passes} passes)...")

        def task():
            samp = self.spec.scan(passes=passes, led_on=True)
            if not np.array_equal(samp["grid_steps"], self.spec.ref_cal["grid_steps"]):
                raise RuntimeError("Scan bounds changed. Please re-blank the spectrometer.")

            key = "stage1_mean" if channel == "stage1" else "stage2_mean"
            std_key = "stage1_std" if channel == "stage1" else "stage2_std"

            dark_v = self.spec.dark_cal[key]
            ref_v = self.spec.ref_cal[key]
            samp_v = samp[key]
            samp_std = samp[std_key]

            net_signal = samp_v - dark_v
            denom = ref_v - dark_v
            safe_denom = np.where(np.abs(denom) >= 0.02, denom, np.nan)
            trans = net_signal / safe_denom
            trans_clean = np.nan_to_num(trans, nan=0.0)
            t_clip = np.clip(np.where(np.isnan(trans), 1.0, trans), 1e-4, 2.0)
            absorb = np.where(np.isnan(trans), 0.0, -np.log10(t_clip))

            return {
                "timestamp_utc": samp["timestamp_utc"],
                "sample_name": name,
                "notes": notes,
                "channel": channel,
                "passes": passes,
                "steps": samp["grid_steps"],
                "deg": samp["grid_deg"],
                "dark_v": dark_v,
                "ref_v": ref_v,
                "samp_v": samp_v,
                "samp_std": samp_std,
                "net_signal": net_signal,
                "transmittance": trans_clean,
                "absorbance": absorbance,
            }

        def done(meas):
            self.latest_measurement = meas
            self.session_history.append(meas)
            self._plot_measurement(meas)
            self._log(f"Reading complete: '{meas['sample_name']}' (Max Abs: {meas['absorbance'].max():.3f} AU)")

            if self.autosave_var.get():
                self._auto_append_csv(meas)

            # Auto-increment Sample_N convenience name
            if name.startswith("Sample_") and name[7:].isdigit():
                self.sample_name_var.set(f"Sample_{int(name[7:]) + 1}")

        self._run_worker(task, done)

    # --------------------------------------------------------------------------
    # Plotting
    # --------------------------------------------------------------------------
    def _plot_blank(self, dark, ref, channel):
        key = "stage1_mean" if channel == "stage1" else "stage2_mean"
        deg = ref["grid_deg"]
        self.ax_raw.clear()
        self.ax_raw.plot(deg, ref[key], color="black", lw=2.0, label="Blank (LED ON)")
        self.ax_raw.plot(deg, dark[key], color="crimson", lw=1.5, ls="--", label="Dark (LED OFF)")
        self.ax_raw.plot(deg, ref[key] - dark[key], color="navy", lw=1.5, label="Net Blank")
        self.ax_raw.set_title(f"Blanking Baseline ({channel})")
        self.ax_raw.set_ylabel("Voltage (V)")
        self.ax_raw.grid(True, alpha=0.3)
        self.ax_raw.legend(loc="best", fontsize=8)

        self.ax_spec.clear()
        self.ax_abs.clear()
        self.ax_spec.set_title("Ready — Insert Sample and Click 'Take Reading'")
        self.ax_spec.set_xlabel("True Mirror Angle (deg)")
        self.ax_spec.set_ylabel("Transmittance (%)", color="tab:green")
        self.ax_abs.set_ylabel("Absorbance (AU)", color="tab:orange")
        self.ax_spec.grid(True, alpha=0.3)
        self.fig.tight_layout()
        self.canvas.draw()

    def _plot_measurement(self, m):
        deg = m["deg"]
        self.ax_raw.clear()
        self.ax_raw.plot(deg, m["ref_v"], color="gray", ls="--", lw=1.4, label="Blank")
        self.ax_raw.plot(deg, m["dark_v"], color="crimson", ls=":", lw=1.4, label="Dark")
        self.ax_raw.plot(deg, m["samp_v"], color="tab:blue", lw=2.0, label=m["sample_name"])
        self.ax_raw.fill_between(deg, m["samp_v"] - m["samp_std"], m["samp_v"] + m["samp_std"], color="tab:blue", alpha=0.2)
        self.ax_raw.set_title(f"Raw Detector Signal ({m['channel']})")
        self.ax_raw.set_ylabel("Voltage (V)")
        self.ax_raw.grid(True, alpha=0.3)
        self.ax_raw.legend(loc="best", fontsize=8)

        self.ax_spec.clear()
        self.ax_abs.clear()
        l1 = self.ax_spec.plot(deg, m["transmittance"] * 100.0, color="tab:green", lw=2.0, label="Transmittance (%)")
        l2 = self.ax_abs.plot(deg, m["absorbance"], color="tab:orange", lw=2.0, ls="--", label="Absorbance (AU)")
        self.ax_spec.set_title(f"Spectrum: {m['sample_name']}")
        self.ax_spec.set_xlabel("True Mirror Angle (deg)")
        self.ax_spec.set_ylabel("Transmittance (%)", color="tab:green")
        self.ax_abs.set_ylabel("Absorbance (AU)", color="tab:orange")
        self.ax_spec.grid(True, alpha=0.3)
        lines = l1 + l2
        self.ax_spec.legend(lines, [l.get_label() for l in lines], loc="best", fontsize=8)

        self.fig.tight_layout()
        self.canvas.draw()

    # --------------------------------------------------------------------------
    # Saving CSVs
    # --------------------------------------------------------------------------
    def _auto_append_csv(self, m):
        out_dir = Path("data")
        out_dir.mkdir(exist_ok=True)
        s0, s1 = int(m["steps"][0]), int(m["steps"][-1])
        path = out_dir / f"spectra_log_{s0}_to_{s1}.csv"

        header = (
            ["timestamp_utc", "sample_name", "notes", "channel", "passes", "metric"]
            + [f"deg_{d:.3f}" for d in m["deg"]]
        )
        write_header = not path.exists()
        with open(path, "a", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            if write_header:
                writer.writerow(header)
            for metric_name, arr in [
                ("transmittance", m["transmittance"]),
                ("absorbance", m["absorbance"]),
                ("net_signal_V", m["net_signal"]),
                ("raw_sample_V", m["samp_v"]),
            ]:
                writer.writerow(
                    [m["timestamp_utc"], m["sample_name"], m["notes"], m["channel"], m["passes"], metric_name]
                    + [f"{v:.6f}" for v in arr]
                )
        self._log(f"Auto-saved to {path}")

    def _save_current_csv(self):
        if self.latest_measurement is None:
            return
        m = self.latest_measurement
        safe_name = "".join(c if c.isalnum() or c in "-_" else "_" for c in m["sample_name"])
        filepath = filedialog.asksaveasfilename(
            title="Save Current Spectrum",
            defaultextension=".csv",
            initialfile=f"{safe_name}.csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )
        if not filepath:
            return

        with open(filepath, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([f"# sample_name: {m['sample_name']}"])
            writer.writerow([f"# notes: {m['notes']}"])
            writer.writerow([f"# timestamp_utc: {m['timestamp_utc']}"])
            writer.writerow(["step", "mirror_deg", "transmittance", "absorbance", "net_signal_V", "raw_sample_V", "raw_blank_V", "raw_dark_V"])
            for row in zip(m["steps"], m["deg"], m["transmittance"], m["absorbance"], m["net_signal"], m["samp_v"], m["ref_v"], m["dark_v"]):
                writer.writerow([row[0], f"{row[1]:.4f}"] + [f"{val:.6f}" for val in row[2:]])

        self._log(f"Saved spectrum to {filepath}")

    def _save_session_csv(self):
        if not self.session_history:
            return
        filepath = filedialog.asksaveasfilename(
            title="Export All Session Spectra",
            defaultextension=".csv",
            initialfile=f"spectrometer_session_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )
        if not filepath:
            return

        with open(filepath, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["timestamp_utc", "sample_name", "notes", "step", "mirror_deg", "transmittance", "absorbance", "net_signal_V", "raw_sample_V"])
            for m in self.session_history:
                for row in zip(m["steps"], m["deg"], m["transmittance"], m["absorbance"], m["net_signal"], m["samp_v"]):
                    writer.writerow([m["timestamp_utc"], m["sample_name"], m["notes"], row[0], f"{row[1]:.4f}"] + [f"{val:.6f}" for val in row[2:]])

        self._log(f"Exported {len(self.session_history)} spectra to {filepath}")

    def _on_close(self):
        if self.spec is not None:
            self.spec.park_and_close()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = SpectrometerApp(root)
    root.mainloop()