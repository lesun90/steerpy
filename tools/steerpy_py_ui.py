#!/usr/bin/env python3
# SteerPy author, 2026.

"""SteerPy Python UI (runtime viewer, no editors).

- Uses source files under src/ directly.
- Auto-reloads on file save (behavior/model/config/world).
- Provides simulation controls and 2D visualization.
"""

from __future__ import annotations

import math
import pathlib
import re
import sys
import time

try:
    import tkinter as tk
    from tkinter import filedialog, ttk
except ModuleNotFoundError as exc:
    if exc.name == "tkinter":
        sys.stderr.write(
            "Error: tkinter is not installed for this Python interpreter.\n"
            "Install it, then rerun:\n"
            "  Ubuntu/Debian: sudo apt-get install python3-tk\n"
            "  Fedora:        sudo dnf install python3-tkinter\n"
            "  Arch:          sudo pacman -S tk\n"
            "  macOS (brew):  brew install python-tk\n"
        )
        raise SystemExit(1)
    raise

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

from core.reader_code import ReaderError  # noqa: E402
from core.simulation import CAR_MODELS, DT, Simulation, source_path  # noqa: E402

WATCHED = (
    "planner.py",
    "controller.py",
    "simulate_one_step.py",
    "car_config.py",
    "world_config.py",
    "car_models.py",
)
MAX_STEPS_PER_TICK = 8


class SteerPyPyUI:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("SteerPy 1.0 (Python Runtime UI)")
        self.root.geometry("1300x860")

        self.last_tick = time.perf_counter()
        self.pending_time = 0.0
        self.paused = False
        self.time_scale = 1.0
        self.control_mode = "auto"
        self.manual_keys = {"up": False, "down": False, "left": False, "right": False}

        self.logs: list[str] = []
        self.overrides: dict[str, str] = {}
        self.file_mtimes: dict[pathlib.Path, int] = {}
        self.status_var = tk.StringVar(value="Watching source files...")

        self._build_ui()
        self._bind_keys()
        self.sim = Simulation(on_log=lambda message: self.log(f"[py] {message}"))
        self._force_reload_all()
        self._tick()

    def _build_ui(self):
        root_frame = ttk.Frame(self.root)
        root_frame.pack(fill=tk.BOTH, expand=True)

        controls = ttk.Frame(root_frame)
        controls.pack(fill=tk.X, padx=8, pady=8)

        ttk.Button(controls, text="Pause/Resume", command=self._toggle_pause).grid(row=0, column=0, padx=4, pady=4)
        ttk.Button(controls, text="1 Step", command=self._step_once).grid(row=0, column=1, padx=4, pady=4)
        ttk.Button(controls, text="Restart", command=self._restart).grid(row=0, column=2, padx=4, pady=4)
        ttk.Button(controls, text="Mode Auto/Manual", command=self._toggle_mode).grid(row=0, column=3, padx=4, pady=4)
        ttk.Button(controls, text="Reload Now", command=self._force_reload_all).grid(row=0, column=4, padx=4, pady=4)
        ttk.Button(controls, text="Load Planner", command=lambda: self._load_override("planner.py")).grid(row=0, column=5, padx=4, pady=4)
        ttk.Button(controls, text="Load Controller", command=lambda: self._load_override("controller.py")).grid(row=0, column=6, padx=4, pady=4)
        ttk.Button(controls, text="Load SimStep", command=lambda: self._load_override("simulate_one_step.py")).grid(row=0, column=7, padx=4, pady=4)
        ttk.Button(controls, text="Load Car Model", command=lambda: self._load_override("car_models.py")).grid(row=0, column=8, padx=4, pady=4)
        ttk.Button(controls, text="Load Car Config", command=lambda: self._load_override("car_config.py")).grid(row=0, column=9, padx=4, pady=4)
        ttk.Button(controls, text="Load World Config", command=lambda: self._load_override("world_config.py")).grid(row=0, column=10, padx=4, pady=4)

        ttk.Label(controls, text="Model").grid(row=1, column=0, sticky="w", padx=4)
        self.model_var = tk.StringVar(value=CAR_MODELS[0])
        model_combo = ttk.Combobox(controls, width=14, state="readonly", textvariable=self.model_var)
        model_combo["values"] = CAR_MODELS
        model_combo.grid(row=1, column=1, sticky="w", padx=4)
        model_combo.bind("<<ComboboxSelected>>", self._on_model_change)

        ttk.Label(controls, text="Time Scale").grid(row=1, column=2, sticky="w", padx=4)
        self.time_scale_var = tk.DoubleVar(value=1.0)
        ttk.Scale(controls, from_=0.2, to=2.5, variable=self.time_scale_var, command=self._on_time_scale).grid(
            row=1, column=3, columnspan=2, sticky="ew", padx=4
        )

        controls.columnconfigure(10, weight=1)

        self.canvas = tk.Canvas(root_frame, bg="#101419", highlightthickness=1, highlightbackground="#2b3642")
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

        self.log_box = tk.Text(root_frame, height=10, wrap=tk.WORD)
        self.log_box.pack(fill=tk.X, padx=8, pady=(0, 8))

        status = ttk.Label(root_frame, textvariable=self.status_var, anchor="w")
        status.pack(fill=tk.X, padx=8, pady=(0, 8))

    def _bind_keys(self):
        self.root.bind("<KeyPress-Up>", lambda _: self._set_key("up", True))
        self.root.bind("<KeyRelease-Up>", lambda _: self._set_key("up", False))
        self.root.bind("<KeyPress-Down>", lambda _: self._set_key("down", True))
        self.root.bind("<KeyRelease-Down>", lambda _: self._set_key("down", False))
        self.root.bind("<KeyPress-Left>", lambda _: self._set_key("left", True))
        self.root.bind("<KeyRelease-Left>", lambda _: self._set_key("left", False))
        self.root.bind("<KeyPress-Right>", lambda _: self._set_key("right", True))
        self.root.bind("<KeyRelease-Right>", lambda _: self._set_key("right", False))

    def _install_car_callbacks(self):
        def _cb_log(msg):
            self.log(f"[py] {msg}")

        def _draw_line(line, width=0.08, color="rgba(125,249,255,.9)"):
            self._append_draw_line(line, width, color)

        setattr(car_mod, "_cb_log", _cb_log)
        setattr(car_mod, "drawLine", _draw_line)

    def _set_key(self, key: str, val: bool):
        self.manual_keys[key] = val

    def _on_time_scale(self, _=None):
        self.time_scale = float(self.time_scale_var.get())

    def _toggle_pause(self):
        self.paused = not self.paused

    def _step_once(self):
        self.paused = True
        self._try(self._sim_step)

    def _toggle_mode(self):
        self.control_mode = "manual" if self.control_mode == "auto" else "auto"
        self.log(f"mode={self.control_mode}")

    def _restart(self):
        self._try(self.sim.restart)

    def _on_model_change(self, _=None):
        self.overrides.pop("car_models.py", None)
        self._try(self.sim.apply_model, self.model_var.get())

    def _load_override(self, name: str):
        path = filedialog.askopenfilename(
            title=f"Load {name} override",
            filetypes=[("Python files", "*.py"), ("Text files", "*.txt"), ("All files", "*")],
        )
        if path:
            self.overrides[name] = pathlib.Path(path).read_text(encoding="utf-8")
            self._try(self._apply, name, self.overrides[name])
            self.log(f"override loaded for {name}: {path}")

    # ---- source files

    def _source_path(self, name: str) -> pathlib.Path:
        return source_path(name, self.sim.model)

    def _apply(self, name: str, source: str):
        if name == "world_config.py":
            self.sim.apply_world(source)
        elif name == "car_config.py":
            self.sim.apply_car_config(source)
        elif name == "car_models.py":
            self.sim.apply_model(self.sim.model, source)
        else:
            self.sim.apply_code({name: source})

    def _force_reload_all(self):
        self.file_mtimes.clear()
        self._reload_if_needed()

    def _reload_if_needed(self):
        for name in WATCHED:
            if name in self.overrides:
                continue
            path = self._source_path(name)
            modified = path.stat().st_mtime_ns
            if self.file_mtimes.get(path) != modified:
                self.file_mtimes[path] = modified
                if self._try(self._apply, name, path.read_text(encoding="utf-8")):
                    self.log(f"reloaded {name}")

    def _try(self, action, *args) -> bool:
        """Run something that executes reader code. On an error, show it and pause."""
        try:
            action(*args)
        except ReaderError as error:
            self.paused = True
            self.log(str(error))
            self.status_var.set(f"Stopped: {error}")
            return False
        self.status_var.set("Watching source files...")
        return True

    # ---- running

    def _tick(self):
        now = time.perf_counter()
        elapsed, self.last_tick = now - self.last_tick, now

        self._reload_if_needed()
        if not self.paused:
            self.pending_time += elapsed * self.time_scale
            steps = int(self.pending_time / DT)
            self.pending_time -= steps * DT
            # a slow computer runs slower than real time; the step never changes
            for _ in range(min(steps, MAX_STEPS_PER_TICK)):
                if not self._try(self._sim_step):
                    break

        self._draw_canvas()
        self.root.after(16, self._tick)

    def _sim_step(self):
        keys = self.manual_keys
        self.sim.manual = None if self.control_mode == "auto" else (
            float(keys["up"] - keys["down"]),
            float(keys["right"] - keys["left"]),
        )
        self.sim.step()

    def _canvas_color(self, color: str) -> str:
        """Tk does not know rgba(), and reader code can pass anything."""
        match = re.fullmatch(r"rgba?\(\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+).*\)", color.strip())
        if match:
            return "#" + "".join(f"{min(255, int(value)):02x}" for value in match.groups())
        try:
            self.canvas.winfo_rgb(color)
        except tk.TclError:
            return "#66d9ef"
        return color

    def _draw_canvas(self):
        c = self.canvas
        c.delete("all")
        car, world = self.sim.car, self.sim.world_model
        path = self.sim.road.path
        if self.sim.road.closed:
            path = path + path[:1]

        w = max(1, c.winfo_width())
        h = max(1, c.winfo_height())
        scale = 7.0

        def to_px(x: float, y: float):
            return w * 0.5 + x * scale, h * 0.5 - y * scale

        def build_road_edges(path_pts, road_width):
            if len(path_pts) < 2:
                return [], []
            hw = max(0.1, float(road_width) * 0.5)
            left = []
            right = []
            n = len(path_pts)
            for i in range(n):
                x, y = path_pts[i]
                if i == 0:
                    x0, y0 = path_pts[i]
                    x1, y1 = path_pts[i + 1]
                elif i == n - 1:
                    x0, y0 = path_pts[i - 1]
                    x1, y1 = path_pts[i]
                else:
                    x0, y0 = path_pts[i - 1]
                    x1, y1 = path_pts[i + 1]
                dx = x1 - x0
                dy = y1 - y0
                norm = math.hypot(dx, dy)
                if norm < 1e-9:
                    nx, ny = 0.0, 1.0
                else:
                    nx, ny = -dy / norm, dx / norm
                left.append((x + nx * hw, y + ny * hw))
                right.append((x - nx * hw, y - ny * hw))
            return left, right

        road_width = float(world.road_data.get("width", 9.0))
        left_edge, right_edge = build_road_edges(path, road_width)

        # Road boundaries
        if len(left_edge) >= 2:
            for i in range(len(left_edge) - 1):
                p1 = to_px(*left_edge[i])
                p2 = to_px(*left_edge[i + 1])
                c.create_line(*p1, *p2, fill="#4b5563", width=2)
        if len(right_edge) >= 2:
            for i in range(len(right_edge) - 1):
                p1 = to_px(*right_edge[i])
                p2 = to_px(*right_edge[i + 1])
                c.create_line(*p1, *p2, fill="#4b5563", width=2)

        # Center line
        for i in range(len(path) - 1):
            x1, y1 = path[i]
            x2, y2 = path[i + 1]
            p1 = to_px(x1, y1)
            p2 = to_px(x2, y2)
            c.create_line(*p1, *p2, fill="#7c8793", width=1, dash=(4, 4))

        for ob in world.obstacles:
            x = float(ob.get("x", 0.0))
            y = float(ob.get("y", 0.0))
            l = float(ob.get("length", 2.0))
            ww = float(ob.get("width", 1.0))
            p1 = to_px(x - l * 0.5, y - ww * 0.5)
            p2 = to_px(x + l * 0.5, y + ww * 0.5)
            c.create_rectangle(*p1, *p2, outline="#eab308", fill="")

        for line in self.sim.lines:
            pts_src = line.get("points", [])
            if len(pts_src) < 2:
                continue
            pts = []
            for x, y, *_ in pts_src:
                pts.extend(to_px(x, y))
            c.create_line(*pts, fill=self._canvas_color(line["color"]), width=max(1, round(line["width"] * 8)))

        cx, cy = to_px(car.x, car.y)
        ang = math.radians(car.angle)
        dx = math.cos(ang) * car.length * 0.5 * scale
        dy = -math.sin(ang) * car.length * 0.5 * scale
        wx = math.sin(ang) * car.width * 0.5 * scale
        wy = math.cos(ang) * car.width * 0.5 * scale

        p1 = (cx - dx - wx, cy - dy - wy)
        p2 = (cx + dx - wx, cy + dy - wy)
        p3 = (cx + dx + wx, cy + dy + wy)
        p4 = (cx - dx + wx, cy - dy + wy)
        c.create_polygon(*p1, *p2, *p3, *p4, outline="#34d399", fill="", width=2)

        def draw_wheel(center_x, center_y, heading_rad, wheel_len, wheel_wid, color="#e5e7eb"):
            lx = math.cos(heading_rad) * wheel_len * 0.5
            ly = -math.sin(heading_rad) * wheel_len * 0.5
            wxv = math.sin(heading_rad) * wheel_wid * 0.5
            wyv = math.cos(heading_rad) * wheel_wid * 0.5
            q1 = (center_x - lx - wxv, center_y - ly - wyv)
            q2 = (center_x + lx - wxv, center_y + ly - wyv)
            q3 = (center_x + lx + wxv, center_y + ly + wyv)
            q4 = (center_x - lx + wxv, center_y - ly + wyv)
            c.create_polygon(*q1, *q2, *q3, *q4, outline=color, fill="", width=2)

        # Wheel visualization
        half_track_px = car.width * 0.35 * scale
        axle_half_px = car.wheelbase * 0.5 * scale
        wheel_len_px = max(8.0, car.length * 0.22 * scale)
        wheel_wid_px = max(4.0, car.width * 0.12 * scale)
        # unit vectors for body frame in canvas coords
        fx, fy = math.cos(ang), -math.sin(ang)  # forward
        lx, ly = math.sin(ang), math.cos(ang)   # left

        rear_axle_x = cx - fx * axle_half_px
        rear_axle_y = cy - fy * axle_half_px
        front_axle_x = cx + fx * axle_half_px
        front_axle_y = cy + fy * axle_half_px

        rl_x = rear_axle_x + lx * half_track_px
        rl_y = rear_axle_y + ly * half_track_px
        rr_x = rear_axle_x - lx * half_track_px
        rr_y = rear_axle_y - ly * half_track_px
        fl_x = front_axle_x + lx * half_track_px
        fl_y = front_axle_y + ly * half_track_px
        fr_x = front_axle_x - lx * half_track_px
        fr_y = front_axle_y - ly * half_track_px

        steer_heading = math.radians(car.angle - car.steer_angle)
        draw_wheel(rl_x, rl_y, ang, wheel_len_px, wheel_wid_px, color="#94a3b8")
        draw_wheel(rr_x, rr_y, ang, wheel_len_px, wheel_wid_px, color="#94a3b8")
        draw_wheel(fl_x, fl_y, steer_heading, wheel_len_px, wheel_wid_px, color="#fbbf24")
        draw_wheel(fr_x, fr_y, steer_heading, wheel_len_px, wheel_wid_px, color="#fbbf24")

        # Heading indicator (green)
        hx = cx + math.cos(ang) * car.length * 0.8 * scale
        hy = cy - math.sin(ang) * car.length * 0.8 * scale
        c.create_line(cx, cy, hx, hy, fill="#34d399", width=2)

        # Steering visualization: front axle direction (amber)
        front_cx = cx + math.cos(ang) * car.wheelbase * 0.5 * scale
        front_cy = cy - math.sin(ang) * car.wheelbase * 0.5 * scale
        steer_rad = math.radians(car.angle - car.steer_angle)
        sx = front_cx + math.cos(steer_rad) * car.length * 0.45 * scale
        sy = front_cy - math.sin(steer_rad) * car.length * 0.45 * scale
        c.create_line(front_cx, front_cy, sx, sy, fill="#f59e0b", width=3)
        c.create_oval(front_cx - 2, front_cy - 2, front_cx + 2, front_cy + 2, outline="#f59e0b")

        c.create_text(
            12,
            12,
            text=f"mode={self.control_mode} paused={self.paused} frame={self.sim.frame} model={self.sim.model}",
            anchor="nw",
            fill="#e5e7eb",
        )
        c.create_text(
            12,
            30,
            text=f"speed={car.speed:.2f} m/s steer_angle={car.steer_angle:.1f} deg road_w={road_width:.1f} m",
            anchor="nw",
            fill="#e5e7eb",
        )

    def log(self, msg: str):
        line = str(msg)
        self.logs.append(line)
        if len(self.logs) > 400:
            self.logs = self.logs[-400:]
        self.log_box.delete("1.0", tk.END)
        self.log_box.insert("1.0", "\n".join(reversed(self.logs[-120:])))


def main():
    app = tk.Tk()
    SteerPyPyUI(app)
    app.mainloop()


if __name__ == "__main__":
    main()
