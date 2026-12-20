"""One window for the whole pipeline: settings, simulation and the algorithm.

Role in the pipeline: a front end for the scripts of steps 1-4. It runs them as
separate processes (exactly the commands of the README) and shows their output.

  - Settings: every value of config.py, grouped like in the file. Changed values
    are shown in blue; "Default" loads the values written in config.py again.
    The values are passed to every script through $OTSM_CONFIG (see config.py),
    so they are also stored in the result files.
  - Simulation: start RViz or Gazebo (run.sh) and load the chosen scene; load
    another scene into the running simulation; stop it.
  - Algorithm: planning -> B-splines -> optimization -> results, one after the
    other, on the chosen scene, start and goal pose.
  - Results: the combined Pareto front and the picks (fastest, compromise, ...),
    which can be played in RViz or Gazebo.

Usage (from the repository root):
    ./run.sh
or, after `source env.sh`:
    python3 src/otsm/gui.py
"""

import ast
import glob
import json
import math
import os
import queue
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
import tkinter as tk
from dataclasses import dataclass
from datetime import datetime
from tkinter import font as tkfont
from tkinter import messagebox, ttk

from otsm.objectives.f2_energy import DRIVE_SETTINGS
from otsm.planning.path_io import PATHS_DIR, REPO_DIR, RESULTS_DIR, TRAJ_DIR
from otsm.planning.poses import POSES
from otsm.scenes.scenes import SCENES

SRC_DIR = os.path.join(REPO_DIR, "src", "otsm")
CONFIG_FILE = os.path.join(SRC_DIR, "config.py")
URDF = os.environ.get("URDF") or os.path.join(REPO_DIR, "src", "ros", "fr5_full.urdf")
LIMITS = os.environ.get("LIMITS") or os.path.join(
    REPO_DIR, "src", "ros", "fairino5_v6_moveit2_config", "config", "joint_limits.yaml"
)

CURRENT_POSE = "current (robot)"  # start option: plan from the robot's pose (ROS)
PICKS = ["fastest", "compromise", "lowest_energy", "lowest_jerk"]
PLANNERS = ["RRTConnect", "RRTstar", "RRT", "PRM", "KPIECE1", "BITstar"]
# Per-joint drive data (6 values or None), used only by ENERGY_MODEL = "drive".
# name -> True if the values must be > 0 (else >= 0).
JOINT_SETTINGS = {name: positive for name, (_, positive) in DRIVE_SETTINGS.items()}
DISABLED_COLOR = "#9e9e9e"
# Planners without a step length (PLANNER_RANGE has no effect on them).
NO_RANGE_PLANNERS = {"PRM", "PRMstar", "LazyPRM", "LazyPRMstar", "SPARS", "SPARStwo",
                     "BITstar", "ABITstar", "AITstar", "FMT", "BFMT"}
# Settings that are only used for some values of another setting:
# name -> (setting it depends on, test of that setting's value). Unused
# settings are greyed out, or hidden if they depend on a setting in
# HIDE_UNUSED (the energy model: each model shows only its own settings).
ENABLED_WHEN = {
    "MOTOR_EFFICIENCY": ("ENERGY_MODEL", lambda v: v == "efficiency"),
    **{name: ("ENERGY_MODEL", lambda v: v == "drive") for name in JOINT_SETTINGS},
    "STOP_TOL": ("STOP_RULE", lambda v: v == "converged"),
    "STOP_PERIOD": ("STOP_RULE", lambda v: v == "converged"),
    "PLANNER_RANGE": ("PLANNER", lambda v: v.strip() not in NO_RANGE_PLANNERS),
}
HIDE_UNUSED = {"ENERGY_MODEL"}
STEPS = [
    ("plan", "Planning"),
    ("spline", "B-splines"),
    ("optimize", "Optimization"),
    ("results", "Results"),
]
STEP_COLORS = {"waiting": "#888888", "running": "#d08000", "done": "#228b22",
               "failed": "#c62828"}
CHANGED_COLOR = "#1565c0"
TIMING_FILE = "timing.json"  # run times of a GUI run, in its results folder
TIMING_PARTS = [
    ("planning_s", "planning"),
    ("bsplines_s", "B-splines"),
    ("optimization_s", "optimization"),
    ("algorithm_s", "algorithm"),
    ("total_s", "total with plots"),
]
# Settings shown as one slider (0 ... 1) per objective.
SLIDERS = {"COMPROMISE_WEIGHTS": ("time", "energy", "jerk")}
SLIDER_STEP = 0.05
SECTION = re.compile(r"^#\s*-{3,}\s*(.+?)\s*-{3,}\s*$")


# ---------- the settings in config.py ----------


@dataclass
class Setting:
    """One upper-case value of config.py, as written in the file."""

    name: str
    default: object
    section: str
    help: str


def read_settings(path=CONFIG_FILE):
    """Read the settings and their comments from config.py.

    The file is parsed, not imported, so "Default" always shows what is
    written in the file now (and $OTSM_CONFIG plays no part).

    Args:
        path: The config.py file.

    Returns:
        list of Setting: In the order of the file.
    """
    with open(path) as f:
        source = f.read()
    lines = source.splitlines()
    settings = []
    section = "General"
    header_line = 0  # last line already searched for section headers
    for node in ast.parse(source).body:
        if not (
            isinstance(node, ast.Assign)
            and len(node.targets) == 1
            and isinstance(node.targets[0], ast.Name)
            and node.targets[0].id.isupper()
        ):
            continue
        # Section = the last "# ---------- name ----------" line above.
        for line in lines[header_line : node.lineno - 1]:
            match = SECTION.match(line.strip())
            if match:
                section = short_section(match.group(1))
        header_line = node.lineno - 1
        # Help = the comment block right above plus the comment at the line end.
        above = []
        i = node.lineno - 2
        while i >= 0 and lines[i].startswith("#") and not SECTION.match(lines[i]):
            above.insert(0, lines[i].lstrip("# ").rstrip())
            i -= 1
        rest = lines[node.end_lineno - 1][node.value.end_col_offset :]
        inline = rest.split("#", 1)[1].strip() if "#" in rest else ""
        settings.append(
            Setting(
                node.targets[0].id,
                ast.literal_eval(node.value),
                section,
                "\n".join(t for t in (" ".join(above), inline) if t),
            )
        )
    return settings


def duration(seconds):
    """Readable duration: 8.4 s, 2 min 05 s, 1 h 03 min."""
    if seconds < 60:
        return f"{seconds:.1f} s"
    minutes, secs = divmod(int(round(seconds)), 60)
    if minutes < 60:
        return f"{minutes} min {secs:02d} s"
    hours, minutes = divmod(minutes, 60)
    return f"{hours} h {minutes:02d} min"


def results_title(folder):
    """Readable title of a results folder, from its name.

    "20261214_142702_20261214_142635_home_to_pick_batch_bus_seed1" ->
    "Results from 14 Dec 2026, 14:27 — home to pick, energy: bus, seed 1".
    Names in another form (e.g. optimize_path.py) are shown as they are.
    """
    name = os.path.basename(os.path.normpath(folder))
    match = re.fullmatch(
        r"(\d{8}_\d{6})_(?:\d{8}_\d{6}_)?(.+?)(?:_batch)?_([a-z]+)_seed(-?\d+)", name
    )
    if not match:
        return name
    stamp, what, kind, seed = match.groups()
    when = datetime.strptime(stamp, "%Y%m%d_%H%M%S").strftime("%d %b %Y, %H:%M")
    what = what.replace("_to_", " to ")
    if what.startswith("current to "):  # planned from the robot's pose
        what = "current pose" + what[len("current"):]
    return f"Results from {when} — {what}, energy: {kind}, seed {seed}"


def short_section(title):
    """Section title without the file/objective note in brackets.

    "start timing (constraints/start_timing.py)" -> "start timing",
    "robot model and energy (objective f2)" -> "robot model and energy";
    other notes, like "(NSGA-II, pymoo)", stay.
    """
    return re.sub(r"\s*\((?:[^)]*\.py|objective[^)]*)\)", "", title).strip()


def parse_value(text, default):
    """Turn the text of an input field into a value of the default's type.

    Args:
        text: What the user typed.
        default: The value in config.py (decides the type).

    Returns:
        The value. Raises ValueError if it does not fit.
    """
    text = text.strip()
    if isinstance(default, str):
        if not text:
            raise ValueError("empty")
        return text
    if default is None and text in ("", "None"):
        return None
    try:
        value = ast.literal_eval(text)
    except (ValueError, SyntaxError):
        raise ValueError(f"not a value: {text!r}")

    def number(v, integer):
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            raise ValueError(f"not a number: {v!r}")
        if integer and not isinstance(v, int):
            raise ValueError(f"not an integer: {v!r}")
        return v if integer else float(v)

    if isinstance(default, tuple):
        if not isinstance(value, (tuple, list)) or len(value) != len(default):
            raise ValueError(f"needs {len(default)} values")
        return tuple(number(v, isinstance(d, int)) for v, d in zip(value, default))
    if default is None:
        return number(value, False)  # optional float (e.g. PM_PROB_VAR)
    return number(value, isinstance(default, int))


def parse_joint_values(text, positive):
    """Per-joint drive data: None, or 6 numbers (> 0 or >= 0).

    Args:
        text: What the user typed ("" or "None" = not set).
        positive: True if the values must be > 0.

    Returns:
        tuple of 6 floats, or None. Raises ValueError if it does not fit.
    """
    text = text.strip()
    if text in ("", "None"):
        return None
    try:
        value = ast.literal_eval(text)
    except (ValueError, SyntaxError):
        raise ValueError(f"not a value: {text!r}")
    if not isinstance(value, (tuple, list)) or len(value) != 6:
        raise ValueError("needs 6 values, one per joint (j1, ..., j6)")
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in value):
        raise ValueError("all values must be numbers")
    if any(v <= 0 if positive else v < 0 for v in value):
        raise ValueError("all values must be " + ("> 0" if positive else ">= 0"))
    return tuple(float(v) for v in value)


def show_value(value):
    """Text for an input field (tuples without brackets noise)."""
    if value is None:
        return "None"
    if isinstance(value, tuple):
        return ", ".join(str(v) for v in value)
    return str(value)


class Tooltip:
    """Help text shown while the mouse is over a widget."""

    def __init__(self, widget, text):
        self.widget, self.text, self.window = widget, text, None
        widget.bind("<Enter>", self.show)
        widget.bind("<Leave>", self.hide)

    def show(self, _event=None):
        if self.window or not self.text:
            return
        x = self.widget.winfo_rootx() + 20
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + 2
        self.window = tk.Toplevel(self.widget)
        self.window.wm_overrideredirect(True)
        self.window.wm_geometry(f"+{x}+{y}")
        tk.Label(
            self.window, text=self.text, justify="left", background="#ffffe0",
            relief="solid", borderwidth=1, wraplength=420, padx=4, pady=2,
        ).pack()

    def hide(self, _event=None):
        if self.window:
            self.window.destroy()
            self.window = None


class Section:
    """A settings group whose header folds the group open and closed."""

    def __init__(self, parent, title):
        self.title = title
        self.open = True
        self.header = ttk.Label(parent, cursor="hand2", font=SettingField.bold)
        self.header.pack(fill="x", padx=2, pady=(6, 0))
        self.header.bind("<Button-1>", lambda _e: self.toggle())
        self.body = ttk.Frame(parent, padding=(12, 2, 4, 4), relief="groove")
        self.body.pack(fill="x", padx=2)
        self.body.columnconfigure(1, weight=1)
        self.show_changed(0)

    def toggle(self):
        self.open = not self.open
        if self.open:
            self.body.pack(fill="x", padx=2, after=self.header)
        else:
            self.body.pack_forget()
        self.show_changed(self.changed)

    def show_changed(self, changed):
        """Header text: arrow, title and (when closed) the changed values."""
        self.changed = changed
        note = f"   ({changed} changed)" if changed and not self.open else ""
        self.header.configure(
            text=f"{'▾' if self.open else '▸'} {self.title}{note}",
            foreground=CHANGED_COLOR if note else "",
        )


class SettingField:
    """The input widget of one setting (check box, list or text field)."""

    bold = None  # bold font for changed settings, set by App

    def __init__(self, parent, row, setting, on_change, choices=None):
        """
        Args:
            parent: Frame of the section; the field uses columns 0 and 1.
            row: Grid row.
            setting: The Setting.
            on_change: Called after every change.
            choices: Values for a list instead of a text field (or None).
        """
        self.setting = setting
        self.on_change = on_change
        self.enabled = True
        self.required = lambda: False  # per-joint data: set by App (drive model)
        self.label = ttk.Label(parent, text=setting.name)
        self.label.grid(row=row, column=0, sticky="w", padx=(4, 8), pady=1)
        Tooltip(self.label, setting.help)
        default = setting.default
        if isinstance(default, bool):
            self.var = tk.BooleanVar()
            self.widget = ttk.Checkbutton(parent, variable=self.var)
        elif choices:
            self.var = tk.StringVar()
            self.widget = ttk.Combobox(
                parent, textvariable=self.var, state="readonly", width=18,
                values=list(choices),
            )
        elif setting.name in SLIDERS:
            self.var = tk.StringVar()  # "a, b, c": same checks as a text field
            self.widget = self.make_sliders(parent, SLIDERS[setting.name])
        elif setting.name == "PLANNER":
            self.var = tk.StringVar()
            self.widget = ttk.Combobox(
                parent, textvariable=self.var, values=PLANNERS, width=18
            )
        else:
            self.var = tk.StringVar()
            self.widget = ttk.Entry(parent, textvariable=self.var, width=20)
        self.widget.grid(row=row, column=1, sticky="we", pady=1)
        Tooltip(self.widget, setting.help)
        self.reset()
        self.var.trace_add("write", lambda *_: self.check())

    def make_sliders(self, parent, names):
        """One slider (0 ... 1) per value of a tuple setting, e.g. the weights.

        The sliders write their values into self.var as "a, b, c", so the
        checks and the output are the same as for a text field.
        """
        frame = ttk.Frame(parent)
        frame.columnconfigure(1, weight=1)
        self.sliders = []
        for i, name in enumerate(names):
            ttk.Label(frame, text=name).grid(row=i, column=0, sticky="w", padx=(0, 6))
            value = tk.DoubleVar()
            shown = ttk.Label(frame, width=4, anchor="e")
            scale = ttk.Scale(frame, from_=0.0, to=1.0, variable=value,
                              command=lambda _v: self.slider_moved())
            scale.grid(row=i, column=1, sticky="we")
            shown.grid(row=i, column=2, sticky="e", padx=(6, 0))
            self.sliders.append((value, shown))
        return frame

    def slider_moved(self):
        """Round the sliders to SLIDER_STEP and write them into self.var."""
        values = []
        for value, shown in self.sliders:
            rounded = round(round(value.get() / SLIDER_STEP) * SLIDER_STEP, 2)
            value.set(rounded)
            shown.configure(text=f"{rounded:.2f}")
            values.append(rounded)
        self.var.set(show_value(tuple(values)))

    def set_enabled(self, enabled):
        """Grey the field out (it has no effect with the chosen options)."""
        self.enabled = enabled
        if isinstance(self.widget, ttk.Frame):  # sliders
            for child in self.widget.winfo_children():
                child.state(["!disabled"] if enabled else ["disabled"])
        else:
            # (A read-only list keeps its separate "readonly" state.)
            self.widget.state(["!disabled"] if enabled else ["disabled"])
        self.check()

    def set_visible(self, visible):
        """Show or hide the field (grid() restores its place in the section)."""
        for widget in (self.label, self.widget):
            if visible:
                widget.grid()
            else:
                widget.grid_remove()

    def reset(self, setting=None):
        """Show the default value (of `setting`, if given: a re-read file)."""
        if setting is not None:
            self.setting = setting
        default = self.setting.default
        self.var.set(default if isinstance(default, bool) else show_value(default))
        if hasattr(self, "sliders"):
            for (value, shown), number in zip(self.sliders, default):
                value.set(number)
                shown.configure(text=f"{number:.2f}")
        self.check()

    def value(self):
        """The current value. Raises ValueError if the text is invalid."""
        if isinstance(self.setting.default, bool):
            return bool(self.var.get())
        if self.setting.name in JOINT_SETTINGS:
            value = parse_joint_values(self.var.get(), JOINT_SETTINGS[self.setting.name])
            if value is None and self.required():
                raise ValueError('needed by the "drive" energy model (6 values)')
            return value
        value = parse_value(self.var.get(), self.setting.default)
        if self.setting.name in SLIDERS and not any(value):
            raise ValueError("at least one weight must be above 0")
        return value

    def check(self):
        """Mark the field: red if invalid, blue label if not the default."""
        try:
            changed = self.value() != self.setting.default
            valid = True
        except ValueError:
            changed, valid = True, False
        if isinstance(self.widget, ttk.Entry) and not isinstance(
            self.widget, ttk.Combobox
        ):
            self.widget.configure(style="TEntry" if valid else "Invalid.TEntry")
        self.label.configure(
            foreground=(
                DISABLED_COLOR if not self.enabled
                else CHANGED_COLOR if changed else ""
            ),
            font=self.bold if changed else "TkDefaultFont",
        )
        self.on_change()


# ---------- running the scripts ----------


def script(relative):
    """Full path of a script in src/otsm."""
    return os.path.join(SRC_DIR, relative)


def newest(pattern):
    """Newest folder matching a glob pattern (names start with date and time)."""
    folders = sorted(d for d in glob.glob(pattern) if os.path.isdir(d))
    return folders[-1] if folders else None


class Job(threading.Thread):
    """A piece of work that runs commands one after the other, in a thread.

    The output and events go to a queue, which the window reads (Tk itself
    may only be used from the main thread).
    """

    def __init__(self, events, tab, work, env):
        """
        Args:
            events: queue.Queue for ("log", tab, text), ("status", step,
                state), ("results", folder) and ("finished", job, ok).
            tab: Name of the log tab for the output.
            work: Function work(job) -> bool, run in the thread.
            env: Environment of the commands.
        """
        super().__init__(daemon=True)
        self.events, self.tab, self.work, self.env = events, tab, work, env
        self.proc = None
        self.stopped = False

    def run(self):
        try:
            ok = bool(self.work(self))
        except Exception as error:  # show it instead of losing it in the thread
            self.log(f"Error: {error}\n")
            ok = False
        self.events.put(("finished", self, ok and not self.stopped))

    def log(self, text):
        self.events.put(("log", self.tab, text))

    def post(self, *event):
        self.events.put(event)

    def call(self, cmd):
        """Run one command; its output goes to the log.

        Returns:
            int: Exit code (-1 if the job was stopped before).
        """
        if self.stopped:
            return -1
        self.log(f"\n$ {shlex.join(cmd)}\n")
        self.proc = subprocess.Popen(
            cmd, cwd=REPO_DIR, env=self.env, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, text=True,
            errors="replace", bufsize=1,
            start_new_session=True,  # own process group: stop() stops all children
        )
        if self.stopped:
            self.stop()
        for line in self.proc.stdout:
            self.log(line)
        code = self.proc.wait()
        if code and not self.stopped:
            self.log(f"(exit code {code})\n")
        return code

    def stop(self):
        """Stop the job: Ctrl-C to the running command, then harder."""
        self.stopped = True
        proc = self.proc
        if proc is None or proc.poll() is not None:
            return
        for delay, sig in ((0, signal.SIGINT), (8, signal.SIGTERM), (15, signal.SIGKILL)):
            threading.Timer(delay, _signal_group, (proc, sig)).start()


def _signal_group(proc, sig):
    """Send a signal to the process group of proc, if it is still running."""
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            pass


# ---------- the window ----------


class App:
    """The main window."""

    def __init__(self, root):
        self.root = root
        self.events = queue.Queue()
        self.jobs = {}  # slot ("sim", "scene", "algo", "play") -> running Job
        self.fields = {}  # setting name -> SettingField
        self.results_dir = None
        self.image = None

        root.title("OTSM")
        style = ttk.Style(root)
        if "clam" in style.theme_names():
            style.theme_use("clam")
        style.configure("Invalid.TEntry", fieldbackground="#ffcdd2")
        # Not .copy(): that takes the already scaled size and scales it again.
        SettingField.bold = tkfont.Font(
            root, **tkfont.nametofont("TkDefaultFont").configure()
        )
        SettingField.bold.configure(weight="bold")
        style.configure("Run.TButton", font=SettingField.bold)
        # A mouse wheel over a list would change its value while scrolling.
        for sequence in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            root.unbind_class("TCombobox", sequence)

        panes = ttk.PanedWindow(root, orient="horizontal")
        panes.pack(fill="both", expand=True)
        left = ttk.Frame(panes, padding=4)
        right = ttk.Frame(panes, padding=4)
        panes.add(left, weight=0)
        panes.add(right, weight=1)

        self.build_settings(left)
        self.build_controls(right)
        self.build_output(right)
        self.load_results(newest(os.path.join(RESULTS_DIR, "*")), quiet=True)

        # Window size: what the contents need, a bit higher for the logs.
        root.update_idletasks()
        need = left.winfo_reqwidth() + right.winfo_reqwidth() + 30
        width = min(need, int(root.winfo_screenwidth() * 0.9))
        height = int(root.winfo_screenheight() * 0.85)
        root.geometry(f"{width}x{height}")
        root.minsize(min(width, 800), 500)
        root.update_idletasks()
        panes.sashpos(0, left.winfo_reqwidth())

        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(100, self.poll)

    # ----- settings panel -----

    def build_settings(self, parent):
        bar = ttk.Frame(parent)
        bar.pack(fill="x")
        ttk.Label(bar, text="Settings (config.py)", font=SettingField.bold).pack(side="left")
        default = ttk.Button(bar, text="Default", command=self.load_defaults)
        default.pack(side="right")
        Tooltip(default, "Load the values written in config.py")
        self.changed_label = ttk.Label(parent, foreground=CHANGED_COLOR)
        self.changed_label.pack(fill="x", pady=(2, 4))

        # Scrollable list of all settings.
        canvas = tk.Canvas(parent, highlightthickness=0)
        scroll = ttk.Scrollbar(parent, orient="vertical", command=canvas.yview)
        inner = ttk.Frame(canvas)
        inner.bind("<Configure>", lambda _e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=inner, anchor="nw")
        canvas.configure(yscrollcommand=scroll.set)
        canvas.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")

        def wheel(event):
            if str(event.widget).startswith(str(canvas)):
                step = -1 if event.num == 4 or getattr(event, "delta", 0) > 0 else 1
                canvas.yview_scroll(step, "units")

        for sequence in ("<Button-4>", "<Button-5>", "<MouseWheel>"):
            self.root.bind_all(sequence, wheel, add="+")

        self.sections = {}  # title -> Section
        settings = read_settings()
        # NAMES = tuple of the allowed values of NAME (e.g. ENERGY_KINDS for
        # ENERGY_KIND): NAME becomes a list, NAMES itself is not shown.
        by_name = {s.name: s for s in settings}
        self.choice_lists = {
            s.name for s in settings
            if s.name.endswith("S") and s.name[:-1] in by_name
            and isinstance(s.default, tuple)
        }
        for setting in settings:
            if setting.name in self.choice_lists:
                continue
            section = self.sections.get(setting.section)
            if section is None:
                section = self.sections[setting.section] = Section(inner, setting.section)
            frame = section.body
            row = len(frame.grid_slaves(column=0))
            self.fields[setting.name] = SettingField(
                frame, row, setting, self.update_changed,
                choices=(
                    by_name[setting.name + "S"].default
                    if setting.name + "S" in self.choice_lists else None
                ),
            )
        # Some settings are only used for some values of another one.
        for name in JOINT_SETTINGS:
            if name in self.fields:
                self.fields[name].required = self.drive_model
        for controller in {c for c, _ in ENABLED_WHEN.values()}:
            if controller in self.fields:
                self.fields[controller].var.trace_add(
                    "write", lambda *_: self.dependencies_changed()
                )
        # Width with every setting shown, so that hidden ones fit when shown.
        inner.update_idletasks()
        canvas.configure(width=inner.winfo_reqwidth())
        # Start with every section folded (click a header to open it).
        for section in self.sections.values():
            if section.open:
                section.toggle()
        self.dependencies_changed()
        self.update_changed()

    def drive_model(self):
        """True if the "drive" energy model is chosen."""
        field = self.fields.get("ENERGY_MODEL")
        return field is not None and field.var.get() == "drive"

    def dependencies_changed(self):
        """Grey out (or hide) the settings that the chosen options do not use."""
        for name, (controller, used) in ENABLED_WHEN.items():
            if name in self.fields and controller in self.fields:
                in_use = used(self.fields[controller].var.get())
                if controller in HIDE_UNUSED:
                    self.fields[name].set_visible(in_use)
                self.fields[name].set_enabled(in_use)

    def load_defaults(self):
        """Show the values written in config.py (read again from the file)."""
        try:
            settings = {s.name: s for s in read_settings()}
        except (OSError, SyntaxError, ValueError) as error:
            messagebox.showerror("config.py", f"Cannot read config.py:\n{error}")
            return
        missing = (set(settings) - self.choice_lists) ^ set(self.fields)
        if missing:
            messagebox.showwarning(
                "config.py",
                "The settings in config.py changed (" + ", ".join(sorted(missing))
                + "). Restart the GUI to see them.",
            )
        for name, field in self.fields.items():
            field.reset(settings.get(name))

    def update_changed(self):
        if not hasattr(self, "changed_label") or len(self.fields) == 0:
            return
        changed = invalid = 0
        per_section = dict.fromkeys(self.sections, 0)
        for field in self.fields.values():
            try:
                differs = field.value() != field.setting.default
                changed += differs
            except ValueError:
                invalid += 1
                differs = True  # an invalid value also marks its section
            per_section[field.setting.section] = (
                per_section.get(field.setting.section, 0) + differs
            )
        for title, section in self.sections.items():
            section.show_changed(per_section[title])
        text = f"{changed} changed" if changed else "all default"
        if invalid:
            text += f", {invalid} invalid"
        self.changed_label.configure(
            text=text, foreground="#c62828" if invalid else CHANGED_COLOR
        )

    def config_env(self):
        """Environment for the scripts, with all settings in $OTSM_CONFIG.

        Returns:
            dict, or None (after a message) if a setting is invalid.
        """
        values, bad = {}, []
        for name, field in self.fields.items():
            try:
                values[name] = field.value()
            except ValueError as error:
                bad.append(f"{name}: {error}")
        if bad:
            messagebox.showerror("Invalid settings", "\n".join(bad))
            return None
        env = dict(os.environ)
        env["OTSM_CONFIG"] = json.dumps(values)
        env["PYTHONUNBUFFERED"] = "1"  # show the output while it is written
        src = os.path.join(REPO_DIR, "src")
        if src not in env.get("PYTHONPATH", "").split(":"):
            env["PYTHONPATH"] = src + (":" + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
        env.setdefault("URDF", URDF)
        env.setdefault("LIMITS", LIMITS)
        return env

    # ----- simulation and algorithm controls -----

    def build_controls(self, parent):
        top = ttk.Frame(parent)
        top.pack(fill="x")

        # Scene: used by the simulation (display) and by the planner.
        scene_box = ttk.LabelFrame(top, text="Scene (simulation and planning)", padding=6)
        scene_box.pack(fill="x", pady=(0, 4))
        self.scene = tk.StringVar(value="empty" if "empty" in SCENES else next(iter(SCENES)))
        for name in SCENES:
            ttk.Radiobutton(scene_box, text=name, value=name, variable=self.scene).pack(
                side="left", padx=6
            )

        # Simulation: mode, buttons and state in one row.
        sim = ttk.LabelFrame(top, text="Simulation", padding=6)
        sim.pack(fill="x", pady=(0, 4))
        self.sim_mode = tk.StringVar(value="gazebo")
        ttk.Radiobutton(sim, text="RViz (MoveIt only)", value="rviz",
                        variable=self.sim_mode).pack(side="left")
        ttk.Radiobutton(sim, text="Gazebo + RViz", value="gazebo",
                        variable=self.sim_mode).pack(side="left", padx=(8, 16))
        self.sim_button = ttk.Button(sim, text="▶ Run simulation", style="Run.TButton",
                                     command=self.start_simulation)
        self.sim_button.pack(side="left")
        Tooltip(self.sim_button, "./run.sh rviz|gazebo (builds the workspace, starts "
                                 "MoveIt + RViz or Gazebo), then loads the chosen scene")
        load = ttk.Button(sim, text="Load scene", command=self.load_scene)
        load.pack(side="left", padx=4)
        Tooltip(load, "Load the chosen scene into the running simulation")
        self.sim_stop = ttk.Button(sim, text="■ Stop", command=self.stop_simulation)
        self.sim_stop.pack(side="left")
        self.sim_state = ttk.Label(sim, text="not running", foreground="#888888")
        self.sim_state.pack(side="left", padx=12)

        # Algorithm.
        algo = ttk.LabelFrame(top, text="Algorithm", padding=6)
        algo.pack(fill="x")
        options = ttk.Frame(algo)
        options.pack(fill="x")
        ttk.Label(options, text="Start").pack(side="left")
        self.start_pose = ttk.Combobox(options, state="readonly", width=15,
                                       values=[CURRENT_POSE] + list(POSES))
        self.start_pose.set(CURRENT_POSE)
        self.start_pose.pack(side="left", padx=(4, 12))
        Tooltip(self.start_pose, f"'{CURRENT_POSE}' plans from the robot's pose "
                                 "(needs the running simulation)")
        ttk.Label(options, text="Goal").pack(side="left")
        self.goal_pose = ttk.Combobox(options, state="readonly", width=10, values=list(POSES))
        self.goal_pose.set("pick" if "pick" in POSES else next(iter(POSES)))
        self.goal_pose.pack(side="left", padx=(4, 12))
        ttk.Label(options, text="Planning seed").pack(side="left")
        self.plan_seed = tk.StringVar(value="1")
        seed_entry = ttk.Entry(options, textvariable=self.plan_seed, width=6)
        seed_entry.pack(side="left", padx=4)
        Tooltip(seed_entry, "Seed of plan_paths.py (empty = a new one each run).\n"
                            "The optimizer uses SEED from the settings.")
        checks = ttk.Frame(algo)
        checks.pack(fill="x", pady=(4, 0))
        self.make_plots = tk.BooleanVar(value=True)
        ttk.Checkbutton(checks, text="Plot paths and trajectories",
                        variable=self.make_plots).pack(side="left")
        self.collision = tk.BooleanVar(value=True)
        ttk.Checkbutton(checks, text="Collision check in the optimizer",
                        variable=self.collision).pack(side="left", padx=12)

        buttons = ttk.Frame(algo)
        buttons.pack(fill="x", pady=(6, 0))
        self.algo_button = ttk.Button(buttons, text="▶ Run algorithm", style="Run.TButton",
                                      command=self.start_algorithm)
        self.algo_button.pack(side="left")
        ttk.Button(buttons, text="■ Stop", command=lambda: self.stop("algo")).pack(
            side="left", padx=(4, 16))
        self.step_labels = {}
        for i, (key, text) in enumerate(STEPS):
            if i:
                ttk.Label(buttons, text="→").pack(side="left", padx=4)
            label = ttk.Label(buttons, text=f"● {text}", foreground=STEP_COLORS["waiting"])
            label.pack(side="left")
            self.step_labels[key] = label
        self.clock = ttk.Label(buttons, text="")
        self.clock.pack(side="left", padx=(16, 0))
        Tooltip(self.clock, "Time since the start of the algorithm "
                            "(after a run: total, plots included)")

    def start_job(self, slot, tab, work, env=None):
        """Start work(job) in its slot, unless one is already running there."""
        if slot in self.jobs:
            messagebox.showinfo("Busy", f"The {slot} job is still running.")
            return None
        env = env or self.config_env()
        if env is None:
            return None
        job = Job(self.events, tab, work, env)
        job.slot = slot
        self.jobs[slot] = job
        job.start()
        self.update_buttons()
        return job

    def stop(self, slot):
        job = self.jobs.get(slot)
        if job:
            job.log("\nStopping ...\n")
            job.stop()

    def update_buttons(self):
        self.algo_button.state(["disabled"] if "algo" in self.jobs else ["!disabled"])
        running = "sim" in self.jobs
        self.sim_button.state(["disabled"] if running else ["!disabled"])
        self.sim_stop.state(["!disabled"] if running else ["disabled"])
        if running:
            mode = "Gazebo + RViz" if self.sim_mode_running == "gazebo" else "RViz"
            self.sim_state.configure(text=f"running ({mode})", foreground=STEP_COLORS["done"])
        else:
            self.sim_state.configure(text="not running", foreground="#888888")

    # ----- simulation -----

    def start_simulation(self):
        mode = self.sim_mode.get()
        cmd = ["bash", os.path.join(REPO_DIR, "run.sh"), mode]  # "rviz" or "gazebo"
        self.sim_mode_running = mode
        self.output.select(self.logs["Simulation"].master)
        if self.start_job("sim", "Simulation", lambda job: job.call(cmd) == 0):
            self.load_scene(wait=True)

    def load_scene(self, wait=False):
        """Load the chosen scene into RViz/Gazebo (waits for MoveIt if wait)."""
        if "sim" not in self.jobs and not wait:
            if not messagebox.askyesno(
                "Load scene", "The simulation was not started from here. Load anyway?"
            ):
                return
        cmd = [sys.executable, script("scenes/scene_loader.py"), self.scene.get()]
        if wait:
            cmd.append("--wait")
        self.start_job("scene", "Simulation", lambda job: job.call(cmd) == 0)

    def stop_simulation(self):
        self.stop("scene")
        self.stop("sim")

    # ----- algorithm -----

    def start_algorithm(self):
        seed = self.plan_seed.get().strip()
        if seed and not re.fullmatch(r"-?\d+", seed):
            messagebox.showerror("Planning seed", "The planning seed must be an integer.")
            return
        start = self.start_pose.get()
        if start == CURRENT_POSE and "sim" not in self.jobs:
            if not messagebox.askyesno(
                "Start pose",
                "Planning from the current pose needs the running simulation. Continue?",
            ):
                return
        options = dict(
            scene=self.scene.get(), start=start, goal=self.goal_pose.get(), seed=seed,
            plots=self.make_plots.get(), collision=self.collision.get(),
        )
        if options["start"] == options["goal"]:
            messagebox.showerror("Poses", "Start and goal are the same pose.")
            return
        for key in self.step_labels:
            self.set_step(key, "waiting")
        self.logs["Algorithm"].delete("1.0", "end")
        self.output.select(self.logs["Algorithm"].master)
        if self.start_job("algo", "Algorithm", lambda job: run_algorithm(job, options)):
            self.algo_started = time.time()
            self.tick()

    def set_step(self, key, state):
        label = self.step_labels[key]
        if state == "waiting":
            label.configure(text=f"● {dict(STEPS)[key]}")
        label.configure(foreground=STEP_COLORS[state])

    def set_step_time(self, key, seconds):
        self.step_labels[key].configure(text=f"● {dict(STEPS)[key]} ({duration(seconds)})")

    def tick(self):
        """Show the time since the algorithm was started (every second)."""
        if "algo" not in self.jobs:
            return
        elapsed = duration(time.time() - self.algo_started)
        self.clock.configure(text=f"⏱ {elapsed}", foreground=STEP_COLORS["running"])
        self.root.after(1000, self.tick)

    # ----- output: logs and results -----

    def build_output(self, parent):
        self.output = ttk.Notebook(parent)
        self.output.pack(fill="both", expand=True, pady=(6, 0))
        self.logs = {}
        for name in ("Algorithm", "Simulation"):
            frame = ttk.Frame(self.output)
            text = tk.Text(frame, wrap="none", font=("TkFixedFont", 9), background="#1e1e1e",
                           foreground="#dcdcdc", insertbackground="#dcdcdc")
            yscroll = ttk.Scrollbar(frame, orient="vertical", command=text.yview)
            text.configure(yscrollcommand=yscroll.set)
            yscroll.pack(side="right", fill="y")
            text.pack(fill="both", expand=True)
            text.tag_configure("cmd", foreground="#80cbc4")
            self.output.add(frame, text=f"{name} log")
            self.logs[name] = text
        self.build_results(self.output)

    def build_results(self, notebook):
        frame = ttk.Frame(notebook, padding=6)
        notebook.add(frame, text="Results")
        self.results_tab = frame

        bar = ttk.Frame(frame)
        bar.pack(fill="x")
        self.results_label = ttk.Label(bar, text="No results yet")
        self.results_label.pack(side="left")
        self.results_tip = Tooltip(self.results_label, "")  # the folder
        ttk.Button(bar, text="Open folder", command=self.open_results).pack(side="right")
        ttk.Button(bar, text="Load latest", command=lambda: self.load_results(
            newest(os.path.join(RESULTS_DIR, "*")))).pack(side="right", padx=4)

        middle = ttk.Frame(frame)
        middle.pack(fill="x", pady=6)
        columns = ("time", "energy", "jerk", "path")
        self.picks = ttk.Treeview(middle, columns=columns, height=4, selectmode="browse")
        # Sizes from the font, so that the table also fits on a HiDPI screen.
        font = tkfont.nametofont("TkDefaultFont")
        ttk.Style().configure("Treeview", rowheight=font.metrics("linespace") + 6)
        self.picks.heading("#0", text="pick")
        self.picks.column("#0", width=font.measure("lowest_energy") + 30)
        for column, text, sample in zip(
            columns,
            ("time [s]", "energy [J]", "jerk [rad²/s⁵]", "path"),
            ("energy [J]", "energy [J]", "jerk [rad²/s⁵]", "path_000.json"),
        ):
            self.picks.heading(column, text=text)
            self.picks.column(column, width=font.measure(sample) + 20, anchor="e")
        self.picks.pack(side="left")
        play = ttk.LabelFrame(middle, text="Play the selected pick", padding=6)
        play.pack(side="left", padx=10, fill="y")
        self.play_mode = tk.StringVar(value="rviz")
        ttk.Radiobutton(play, text="RViz preview", value="rviz",
                        variable=self.play_mode).pack(anchor="w")
        ttk.Radiobutton(play, text="Gazebo (execute)", value="gazebo",
                        variable=self.play_mode).pack(anchor="w")
        ttk.Button(play, text="▶ Play", command=self.play).pack(anchor="w", pady=(4, 0))

        self.timing_label = ttk.Label(frame, text="")
        self.timing_label.pack(fill="x", pady=(0, 4))
        self.image_label = ttk.Label(frame)
        self.image_label.pack(fill="both", expand=True)
        self.image_label.bind("<Configure>", lambda _e: self.show_image())

    def load_results(self, folder, quiet=False):
        """Show a results folder: picks table and Pareto front."""
        if not folder or not os.path.isdir(folder):
            if not quiet:
                messagebox.showinfo("Results", f"No results in {RESULTS_DIR}.")
            return
        self.results_dir = folder
        self.results_label.configure(text=results_title(folder))
        self.results_tip.text = os.path.relpath(folder, REPO_DIR)
        self.picks.delete(*self.picks.get_children())
        for summary, key in (("batch.json", "front"), ("pareto.json", "F")):
            path = os.path.join(folder, summary)
            if os.path.isfile(path):
                with open(path) as f:
                    data = json.load(f)
                rows = data.get(key, [])
                for name in PICKS:
                    i = data.get("picks", {}).get(name)
                    if i is None or i >= len(rows):
                        continue
                    row = rows[i]
                    F = row["F"] if isinstance(row, dict) else row
                    source = row.get("path", "") if isinstance(row, dict) else ""
                    self.picks.insert("", "end", iid=name, text=name, values=(
                        f"{F[0]:.3f}", f"{F[1]:.2f}", f"{F[2]:.3f}", source))
                break
        self.timing_label.configure(text=self.timing_text(folder))
        children = self.picks.get_children()
        if children:
            self.picks.selection_set(children[0])
        self.image_file = next(
            (p for p in (os.path.join(folder, "pareto_all_paths.png"),
                         os.path.join(folder, "pareto.png")) if os.path.isfile(p)),
            None,
        )
        self.show_image()

    @staticmethod
    def timing_text(folder):
        """Run time line of a results folder (timing.json, else batch.json)."""
        path = os.path.join(folder, TIMING_FILE)
        if os.path.isfile(path):
            with open(path) as f:
                timing = json.load(f)
            return "Run time:  " + "   ·   ".join(
                f"{text} {duration(timing[key])}"
                for key, text in TIMING_PARTS
                if key in timing and (key != "total_s" or timing.get("plots"))
            )
        path = os.path.join(folder, "batch.json")
        if os.path.isfile(path):
            with open(path) as f:
                seconds = json.load(f).get("seconds")
            if seconds is not None:
                return f"Run time:  optimization {duration(seconds)}"
        return "Run time: not recorded"

    def show_image(self):
        """Show the Pareto front, scaled to the free space."""
        file = getattr(self, "image_file", None)
        if not file:
            self.image_label.configure(image="", text="")
            return
        width = max(self.image_label.winfo_width(), 200)
        height = max(self.image_label.winfo_height(), 150)
        try:
            from PIL import Image, ImageTk

            picture = Image.open(file)
            scale = min(width / picture.width, height / picture.height, 1.0)
            picture = picture.resize(
                (max(1, int(picture.width * scale)), max(1, int(picture.height * scale))),
                Image.LANCZOS,
            )
            self.image = ImageTk.PhotoImage(picture)
        except ImportError:  # no Pillow: Tk reads PNG itself, integer scaling only
            full = tk.PhotoImage(file=file)
            factor = max(1, math.ceil(max(full.width() / width, full.height() / height)))
            self.image = full.subsample(factor)
        self.image_label.configure(image=self.image, anchor="center")

    def open_results(self):
        if self.results_dir:
            subprocess.Popen(["xdg-open", self.results_dir])

    def play(self):
        selected = self.picks.selection()
        if not self.results_dir or not selected:
            messagebox.showinfo("Play", "Select a pick first.")
            return
        if "sim" not in self.jobs and not messagebox.askyesno(
            "Play", "Playing needs a running simulation (./run.sh rviz or gazebo). Continue?"
        ):
            return
        if (
            self.play_mode.get() == "gazebo"
            and "sim" in self.jobs
            and self.sim_mode_running != "gazebo"
        ):
            # Executing needs Gazebo (the simulated robot); RViz only shows it.
            if not messagebox.askyesno(
                "Play",
                "The running simulation is RViz only, so there is no robot to "
                "execute the trajectory on.\n\n"
                "Show it as an RViz preview instead?\n"
                "(To execute it: Stop, choose 'Gazebo + RViz', Run simulation.)",
            ):
                return
            self.play_mode.set("rviz")
        cmd = [sys.executable, script("play.py"), selected[0], "--run", self.results_dir]
        if self.play_mode.get() == "gazebo":
            cmd.append("--gazebo")
        self.output.select(self.logs["Algorithm"].master)
        self.start_job("play", "Algorithm", lambda job: job.call(cmd) == 0)

    # ----- events from the jobs -----

    def poll(self):
        """Handle the events of the jobs (called every 100 ms)."""
        lines = {}
        try:
            for _ in range(2000):  # stay responsive while a job prints a lot
                event = self.events.get_nowait()
                kind = event[0]
                if kind == "log":
                    lines.setdefault(event[1], []).append(event[2])
                    continue
                self.flush(lines)
                if kind == "status":
                    self.set_step(event[1], event[2])
                elif kind == "time":
                    self.set_step_time(event[1], event[2])
                elif kind == "results":
                    self.load_results(event[1])
                    self.output.select(self.results_tab)
                elif kind == "finished":
                    job, ok = event[1], event[2]
                    self.jobs.pop(job.slot, None)
                    if job.slot == "algo":
                        self.clock.configure(
                            text=f"⏱ {duration(time.time() - self.algo_started)}",
                            foreground=STEP_COLORS["done" if ok else "failed"],
                        )
                    outcome = "stopped" if job.stopped else "finished" if ok else "failed"
                    job.log(f"\n[{job.slot} {outcome}]\n")
                    self.update_buttons()
        except queue.Empty:
            pass
        self.flush(lines)
        self.root.after(100, self.poll)

    def flush(self, lines):
        for tab, chunks in lines.items():
            text = self.logs[tab]
            at_end = text.yview()[1] > 0.999
            for chunk in chunks:
                text.insert("end", chunk, "cmd" if chunk.startswith("\n$ ") else ())
            # Keep the log at a reasonable size.
            excess = int(text.index("end-1c").split(".")[0]) - 20000
            if excess > 0:
                text.delete("1.0", f"{excess}.0")
            if at_end:
                text.see("end")
        lines.clear()

    def close(self):
        if self.jobs and not messagebox.askyesno(
            "Quit", "Stop the running jobs (" + ", ".join(self.jobs) + ") and quit?"
        ):
            return
        for job in list(self.jobs.values()):
            job.stop()
        self.root.destroy()


def run_algorithm(job, o):
    """Planning -> B-splines -> optimization -> results (in the job's thread).

    Args:
        job: The Job (runs the commands, reports the steps).
        o: Options: scene, start, goal, seed, plots, collision.

    Returns:
        bool: True if all steps worked.
    """
    py = sys.executable
    t_start = time.time()
    seconds = {}  # step -> run time of its main command (plots not counted)

    def timed(step, cmd):
        """Run the main command of a step and report its run time."""
        t0 = time.time()
        code = job.call(cmd)
        seconds[step] = round(time.time() - t0, 1)
        job.post("time", step, seconds[step])
        return code

    def fail(step):
        job.post("status", step, "failed")
        return False

    # 1. Planning: a new batch folder in data/paths.
    job.post("status", "plan", "running")
    before = set(glob.glob(os.path.join(PATHS_DIR, "*_batch")))
    cmd = [py, script("planning/plan_paths.py"), o["goal"], "--scene", o["scene"]]
    if o["start"] != CURRENT_POSE:
        cmd += ["--start", o["start"]]
    if o["seed"]:
        cmd += ["--seed", o["seed"]]
    code = timed("plan", cmd)
    new = sorted(set(glob.glob(os.path.join(PATHS_DIR, "*_batch"))) - before)
    if code or not new:
        return fail("plan")
    batch = new[-1]
    if o["plots"]:
        job.call([py, script("planning/plot_paths.py"), batch, "--deg"])
    job.post("status", "plan", "done")

    # 2. B-splines with a feasible starting timing.
    job.post("status", "spline", "running")
    if timed("spline", [py, script("trajectory/bspline.py"), batch, "--safe",
                        job.env["URDF"], job.env["LIMITS"]]):
        return fail("spline")
    if o["plots"]:
        trajectories = os.path.join(TRAJ_DIR, os.path.basename(batch))
        job.call([py, script("trajectory/plot_trajectories.py"), trajectories, "--deg"])
    job.post("status", "spline", "done")

    # 3. NSGA-II on every path, combined Pareto front.
    job.post("status", "optimize", "running")
    before = set(glob.glob(os.path.join(RESULTS_DIR, "*")))
    cmd = [py, script("optimization/optimize_batch.py"), job.env["URDF"], job.env["LIMITS"],
           batch, "--no-show"]  # the Results tab shows the plot
    if not o["collision"]:
        cmd.append("--no-collision")
    code = timed("optimize", cmd)
    new = sorted(d for d in set(glob.glob(os.path.join(RESULTS_DIR, "*"))) - before
                 if os.path.isdir(d))
    if code or not new:
        return fail("optimize")
    job.post("status", "optimize", "done")

    # 4. Results.
    job.post("status", "results", "running")
    timing = {
        "planning_s": seconds["plan"],
        "bsplines_s": seconds["spline"],
        "optimization_s": seconds["optimize"],
        "algorithm_s": round(sum(seconds.values()), 1),  # the three steps
        "total_s": round(time.time() - t_start, 1),  # with the plots
        "plots": o["plots"],
        "scene": o["scene"],
        "start": o["start"],
        "goal": o["goal"],
        "planning_seed": o["seed"] or None,
        "batch_folder": batch,
        "finished": datetime.now().isoformat(timespec="seconds"),
    }
    with open(os.path.join(new[-1], TIMING_FILE), "w") as f:
        json.dump(timing, f, indent=2)
    job.log(
        "\nRun time: " + ", ".join(
            f"{text} {duration(timing[key])}" for key, text in TIMING_PARTS
        ) + f"  -> {os.path.join(new[-1], TIMING_FILE)}\n"
    )
    job.post("results", new[-1])
    job.post("status", "results", "done")
    return True


def main():
    """Command-line entry point (see the module docstring)."""
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
