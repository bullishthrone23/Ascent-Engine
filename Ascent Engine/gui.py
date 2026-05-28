import json
import os
import queue
import subprocess
import threading
import tkinter as tk
import math
from tkinter import filedialog, messagebox, scrolledtext, ttk

ROOT = os.path.dirname(os.path.abspath(__file__))
DEFAULT_EXE = os.path.join(ROOT, "output", "main.exe")
DEFAULT_PROFILE = os.path.join(ROOT, "rocket_profile.json")
DEFAULT_LOSSES = 2000.0
G0 = 9.80665


class RocketGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Rocket Optimization - GUI")
        self.geometry("1100x780")
        self.minsize(980, 700)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

        self._queue = queue.Queue()
        self._worker = None

        self._build_ui()
        self.after(50, self._drain_queue)

    def _build_ui(self):
        container = ttk.Frame(self, padding=10)
        container.pack(fill="both", expand=True)
        container.columnconfigure(0, weight=1)
        container.rowconfigure(4, weight=1)

        # Top row: executable and profile
        top = ttk.LabelFrame(container, text="Setup")
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(1, weight=1)

        self.exe_path = tk.StringVar(value=DEFAULT_EXE)
        self.profile_path = tk.StringVar(value=DEFAULT_PROFILE)

        ttk.Label(top, text="Executable:").grid(row=0, column=0, sticky="w", padx=4, pady=4)
        ttk.Entry(top, textvariable=self.exe_path).grid(row=0, column=1, sticky="ew", padx=4, pady=4)
        ttk.Button(top, text="Browse...", command=self.browse_exe).grid(row=0, column=2, padx=4, pady=4)

        ttk.Label(top, text="Profile:").grid(row=1, column=0, sticky="w", padx=4, pady=4)
        ttk.Entry(top, textvariable=self.profile_path).grid(row=1, column=1, sticky="ew", padx=4, pady=4)
        ttk.Button(top, text="Load", command=self.load_profile).grid(row=1, column=2, padx=4, pady=4)
        ttk.Button(top, text="Save", command=self.save_profile).grid(row=1, column=3, padx=4, pady=4)

        # Mission inputs
        mission = ttk.LabelFrame(container, text="Mission Inputs")
        mission.grid(row=1, column=0, sticky="ew", pady=(10, 0))
        for col in range(8):
            mission.columnconfigure(col, weight=1)

        self.payload_var = tk.StringVar(value="1000")
        self.dv_var = tk.StringVar(value="9400")
        self.losses_var = tk.StringVar(value=str(DEFAULT_LOSSES))
        self.stages_var = tk.IntVar(value=2)
        self.montecarlo_var = tk.IntVar(value=0)
        self.allow_low_twr = tk.BooleanVar(value=False)

        ttk.Label(mission, text="Payload (kg)").grid(row=0, column=0, sticky="w", padx=4, pady=4)
        ttk.Entry(mission, textvariable=self.payload_var, width=12).grid(row=1, column=0, sticky="ew", padx=4)
        ttk.Label(mission, text="Delta-V (m/s)").grid(row=0, column=1, sticky="w", padx=4, pady=4)
        ttk.Entry(mission, textvariable=self.dv_var, width=12).grid(row=1, column=1, sticky="ew", padx=4)
        ttk.Label(mission, text="Losses (m/s)").grid(row=0, column=2, sticky="w", padx=4, pady=4)
        ttk.Entry(mission, textvariable=self.losses_var, width=12).grid(row=1, column=2, sticky="ew", padx=4)
        ttk.Label(mission, text="Number of stages").grid(row=0, column=3, sticky="w", padx=4, pady=4)
        ttk.Spinbox(mission, from_=1, to=5, textvariable=self.stages_var, width=6, command=self.build_stage_rows).grid(row=1, column=3, sticky="w", padx=4)
        ttk.Label(mission, text="Monte Carlo").grid(row=0, column=4, sticky="w", padx=4, pady=4)
        ttk.Entry(mission, textvariable=self.montecarlo_var, width=10).grid(row=1, column=4, sticky="w", padx=4)
        ttk.Checkbutton(mission, text="Allow low T/W", variable=self.allow_low_twr).grid(row=1, column=5, sticky="w", padx=4)
        ttk.Label(mission, text="Stage order: 1=booster, last=upper stage").grid(row=2, column=0, columnspan=6, sticky="w", padx=4, pady=(2, 4))

        self.check_btn = ttk.Button(mission, text="Check T/W", command=self.check_tw)
        self.check_btn.grid(row=1, column=6, sticky="w", padx=4)

        # Stage parameters
        self.stage_frame = ttk.LabelFrame(container, text="Stage Parameters")
        self.stage_frame.grid(row=2, column=0, sticky="ew", pady=(10, 0))
        self.stage_frame.columnconfigure(0, weight=1)
        self.stage_entries = []
        self.build_stage_rows()

        # Buttons
        btns = ttk.Frame(container)
        btns.grid(row=3, column=0, sticky="ew", pady=(10, 0))
        self.run_button = ttk.Button(btns, text="Run", command=self.on_run)
        self.run_button.pack(side="left")
        ttk.Button(btns, text="Open Report", command=self.open_report).pack(side="left", padx=6)
        ttk.Button(btns, text="Save Report As...", command=self.save_report_as).pack(side="left")
        ttk.Button(btns, text="Clear Output", command=self.clear_output).pack(side="right")

        # Output
        outframe = ttk.LabelFrame(container, text="Output")
        outframe.grid(row=4, column=0, sticky="nsew", pady=(10, 0))
        outframe.columnconfigure(0, weight=1)
        outframe.rowconfigure(0, weight=1)
        self.output = scrolledtext.ScrolledText(outframe, wrap="none", height=22)
        self.output.grid(row=0, column=0, sticky="nsew")

        # Status bar
        self.status = tk.StringVar(value="Ready")
        statusbar = ttk.Label(container, textvariable=self.status, anchor="w")
        statusbar.grid(row=5, column=0, sticky="ew", pady=(8, 0))

    def browse_exe(self):
        p = filedialog.askopenfilename(title="Select executable", initialdir=ROOT, filetypes=[("Executables", "*.exe"), ("All files", "*.*")])
        if p:
            self.exe_path.set(p)

    def build_stage_rows(self):
        for child in self.stage_frame.winfo_children():
            child.destroy()
        self.stage_entries = []

        headers = ["Isp (s)", "Epsilon", "Thrust (N)", "Reliability (0-1)"]
        for col, header in enumerate(headers):
            ttk.Label(self.stage_frame, text=header).grid(row=0, column=col, padx=4, pady=(4, 2), sticky="w")

        n = max(1, min(5, int(self.stages_var.get())))
        self.stages_var.set(n)
        defaults = [
            ["285", "0.08", "7600000", "0.995"],
            ["310", "0.10", "950000", "0.99"],
            ["445", "0.12", "120000", "0.99"],
            ["450", "0.12", "90000", "0.99"],
            ["450", "0.12", "120000", "0.99"],
        ]

        for i in range(n):
            row = []
            for col in range(4):
                var = tk.StringVar(value=defaults[i][col])
                ttk.Entry(self.stage_frame, textvariable=var, width=18).grid(row=i + 1, column=col, padx=4, pady=4, sticky="ew")
                row.append(var)
            self.stage_entries.append(row)

    def clear_output(self):
        self.output.delete("1.0", tk.END)

    def append_output(self, text):
        self.output.insert(tk.END, text)
        self.output.see(tk.END)

    def set_status(self, text):
        self.status.set(text)

    def validate_inputs(self):
        try:
            payload = float(self.payload_var.get())
            dv = float(self.dv_var.get())
            losses = float(self.losses_var.get())
            n = int(self.stages_var.get())
            monte = int(self.montecarlo_var.get())
        except Exception as e:
            return False, f"Invalid numeric input: {e}"

        if payload < 0 or dv < 0 or losses < 0:
            return False, "Payload, Delta-V and losses must be non-negative"
        if n < 1 or n > 5:
            return False, "Number of stages out of range (1..5)"
        if monte < 0:
            return False, "Monte Carlo iterations must be >= 0"

        for i in range(n):
            try:
                isp = float(self.stage_entries[i][0].get())
                epsilon = float(self.stage_entries[i][1].get())
                thrust = float(self.stage_entries[i][2].get())
                reliab = float(self.stage_entries[i][3].get())
            except Exception as e:
                return False, f"Invalid parameters in stage {i+1}: {e}"

            if isp <= 0:
                return False, f"Invalid Isp in stage {i+1}"
            if not (0.0001 <= epsilon < 1.0):
                return False, f"Invalid epsilon in stage {i+1}"
            if thrust <= 0:
                return False, f"Invalid thrust in stage {i+1}"
            if not (0.0 <= reliab <= 1.0):
                return False, f"Invalid reliability in stage {i+1}"

        return True, ""

    def estimate_stage_twr(self):
        # Conservative quick check: compare each stage thrust against payload-only mass
        try:
            payload = max(1.0, float(self.payload_var.get()))
        except Exception:
            payload = 1.0
        warnings = []
        for i in range(int(self.stages_var.get())):
            try:
                spinta = float(self.stage_entries[i][2].get())
            except Exception:
                continue
            twr = spinta / (payload * G0)
            if twr < 1.0:
                warnings.append((i + 1, twr))
        return warnings

    def check_tw(self):
        warnings = self.estimate_stage_twr()
        if not warnings:
            messagebox.showinfo("T/W", "No T/W below 1 in conservative estimate based on payload.")
            return
        lines = [f"Stage {idx}: estimated T/W = {twr:.3f}" for idx, twr in warnings]
        messagebox.showwarning("Low T/W", "\n".join(lines))
        # additional diagnostic: estimate minimal thrust per stage using equal Δv split
        try:
            payload = float(self.payload_var.get())
            dv = float(self.dv_var.get())
            losses = float(self.losses_var.get())
            dv_real = dv * 1.05 + losses
            dv_each = dv_real / max(1, int(self.stages_var.get()))
            suggestions = []
            G0 = 9.80665
            STRUCTURAL_MASS_MARGIN = 1.15
            for i in range(int(self.stages_var.get())-1, -1, -1):
                s_isp = float(self.stage_entries[i][0].get())
                s_eps = float(self.stage_entries[i][1].get())
                s_thr = float(self.stage_entries[i][2].get())
                expv = math.exp(dv_each / (s_isp * G0))
                denom = 1.0 - s_eps * (expv - 1.0)
                if denom <= 0:
                    suggestions.append(f"Stage {i+1}: impossible (denom<=0)")
                    break
                m0 = (payload * expv) / denom
                required_thr = m0 * G0 * 1.0
                suggestions.append(f"Stage {i+1}: m0~{m0:.0f} kg -> minimum thrust ~{required_thr:.0f} N")
                payload = m0
            self.append_output("\n[Diagnosis] Estimated minimum thrust per stage (equal Δv):\n")
            for s in reversed(suggestions):
                self.append_output(s + "\n")
        except Exception:
            pass

    def assemble_stdin(self):
        values = [self.payload_var.get(), self.dv_var.get(), self.losses_var.get(), str(self.stages_var.get())]
        for i in range(int(self.stages_var.get())):
            values.extend([self.stage_entries[i][0].get(), self.stage_entries[i][1].get(), self.stage_entries[i][2].get(), self.stage_entries[i][3].get()])
        return "\n".join(values) + "\n"

    def on_run(self):
        ok, msg = self.validate_inputs()
        if not ok:
            messagebox.showerror("Invalid input", msg)
            return

        exe = self.exe_path.get().strip()
        if not os.path.isfile(exe):
            messagebox.showerror("Error", f"Executable not found:\n{exe}")
            return

        warnings = self.estimate_stage_twr()
        if warnings:
            text = "\n".join(f"Stage {idx}: estimated T/W = {twr:.3f}" for idx, twr in warnings)
            if not messagebox.askyesno("Low T/W", f"Conservative estimate indicates T/W < 1 for some stages:\n\n{text}\n\nContinue anyway?"):
                return

        args = [exe, "--no-gui"]
        if self.allow_low_twr.get():
            args.append("--allow-low-twr")
        monte = int(self.montecarlo_var.get())
        if monte > 0:
            args.extend(["--montecarlo", str(monte)])

        stdin_text = self.assemble_stdin()
        self.clear_output()
        self.append_output("Running: " + " ".join(args) + "\n")
        self.append_output("Input sent to main.exe\n")
        self.status.set("Running...")
        self.run_button.configure(state="disabled")

        worker = threading.Thread(target=self._worker_run, args=(args, stdin_text), daemon=True)
        self._worker = worker
        worker.start()

    def _worker_run(self, args, stdin_text):
        proc = None
        try:
            proc = subprocess.Popen(
                args,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                cwd=ROOT,
                text=True,
                bufsize=1,
            )
        except Exception as e:
            self._queue_put(lambda: self._worker_error(f"Process start error: {e}"))
            return

        try:
            if proc.stdin:
                proc.stdin.write(stdin_text)
                proc.stdin.flush()
                proc.stdin.close()
        except Exception:
            pass

        err_chunks = []

        def pump_stream(stream, prefix=""):
            try:
                for line in iter(stream.readline, ""):
                    if not line:
                        break
                    if prefix:
                        err_chunks.append(line)
                    self._queue_put(lambda t=prefix + line: self.append_output(t))
            except Exception as exc:
                self._queue_put(lambda t=f"[stream error] {exc}\n": self.append_output(t))

        t_out = threading.Thread(target=pump_stream, args=(proc.stdout, ""), daemon=True)
        t_err = threading.Thread(target=pump_stream, args=(proc.stderr, "[ERR] "), daemon=True)
        t_out.start()
        t_err.start()

        rc = proc.wait()
        t_out.join(timeout=1.0)
        t_err.join(timeout=1.0)

        self._queue_put(lambda: self.append_output(f"\n--- Process exited (code={rc}) ---\n"))
        self._queue_put(lambda: self.run_button.configure(state="normal"))
        self._queue_put(lambda: self.status.set("Ready"))

        if err_chunks:
            err_text = "".join(err_chunks).strip()
            if err_text:
                self._queue_put(lambda t=err_text: messagebox.showerror("Process error", t))

        report = os.path.join(ROOT, "preliminary_report.txt")
        if os.path.isfile(report):
            self._queue_put(lambda: self.show_report(report))

    def _worker_error(self, text):
        self.append_output(text + "\n")
        self.run_button.configure(state="normal")
        self.status.set("Ready")
        messagebox.showerror("Error", text)

    def _queue_put(self, fn):
        self._queue.put(fn)

    def _drain_queue(self):
        try:
            while True:
                fn = self._queue.get_nowait()
                try:
                    fn()
                except Exception:
                    pass
        except queue.Empty:
            pass
        self.after(50, self._drain_queue)

    def show_report(self, path):
        try:
            with open(path, "r", encoding="utf-8", errors="ignore") as f:
                txt = f.read()
        except Exception:
            return

        win = tk.Toplevel(self)
        win.title("Preliminary Report")
        win.geometry("900x700")
        text = scrolledtext.ScrolledText(win, wrap="none")
        text.pack(fill="both", expand=True)
        text.insert("1.0", txt)

    def open_report(self):
        path = os.path.join(ROOT, "preliminary_report.txt")
        if not os.path.isfile(path):
            messagebox.showinfo("Info", "Report not found. Run a simulation first.")
            return
        try:
            os.startfile(path)
        except Exception:
            self.show_report(path)

    def save_report_as(self):
        src = os.path.join(ROOT, "preliminary_report.txt")
        if not os.path.isfile(src):
            messagebox.showinfo("Info", "Report not found. Run a simulation first.")
            return
        dst = filedialog.asksaveasfilename(title="Save report as", defaultextension=".txt", filetypes=[("Text", "*.txt"), ("All", "*.*")])
        if not dst:
            return
        try:
            with open(src, "rb") as fsrc, open(dst, "wb") as fdst:
                fdst.write(fsrc.read())
            messagebox.showinfo("Saved", "Report saved to: " + dst)
        except Exception as e:
            messagebox.showerror("Error", str(e))

    def load_profile(self):
        path = filedialog.askopenfilename(title="Load profile", initialdir=ROOT, filetypes=[("JSON", "*.json"), ("All", "*.*")])
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            self.profile_path.set(path)
            self.payload_var.set(str(data.get("payload", self.payload_var.get())))
            self.dv_var.set(str(data.get("dv", self.dv_var.get())))
            self.losses_var.set(str(data.get("losses", self.losses_var.get())))
            self.stages_var.set(int(data.get("stages", self.stages_var.get())))
            self.allow_low_twr.set(bool(data.get("allow_low_twr", self.allow_low_twr.get())))
            self.montecarlo_var.set(int(data.get("montecarlo", self.montecarlo_var.get())))
            self.build_stage_rows()
            stages = data.get("stages", [])
            for i, row in enumerate(stages[:len(self.stage_entries)]):
                for j, value in enumerate(row[:4]):
                    self.stage_entries[i][j].set(str(value))
        except Exception as e:
            messagebox.showerror("Error", f"Unable to load profile:\n{e}")

    def save_profile(self):
        path = filedialog.asksaveasfilename(title="Save profile", initialdir=ROOT, defaultextension=".json", filetypes=[("JSON", "*.json"), ("All", "*.*")])
        if not path:
            return
        data = {
            "payload": self.payload_var.get(),
            "dv": self.dv_var.get(),
            "losses": self.losses_var.get(),
            "stages": self.stages_var.get(),
            "allow_low_twr": self.allow_low_twr.get(),
            "montecarlo": self.montecarlo_var.get(),
            "stages": [[v.get() for v in row] for row in self.stage_entries],
        }
        try:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2)
            self.profile_path.set(path)
            messagebox.showinfo("Saved", "Profile saved.")
        except Exception as e:
            messagebox.showerror("Error", f"Unable to save profile:\n{e}")

    def on_close(self):
        self.destroy()


if __name__ == "__main__":
    app = RocketGUI()
    app.mainloop()
