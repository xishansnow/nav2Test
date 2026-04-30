#!/usr/bin/env python3
"""GUI for tuning SMAC planner weights with auto-replan on slider change."""

import os, subprocess
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
matplotlib.rcParams.update({'font.size': 10, 'axes.labelsize': 10,
                             'legend.fontsize': 7, 'figure.dpi': 100,
                             'font.sans-serif': ['Noto Serif CJK SC', 'AR PL UMing CN',
                                                  'SimHei', 'Microsoft YaHei',
                                                  'DejaVu Sans']})
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, Button, CheckButtons
from matplotlib.patches import Patch
from matplotlib.lines import Line2D

BASE = Path(__file__).parent.parent.resolve()
os.chdir(str(BASE))
BUILD_DIR = BASE / "build"
COSTMAP_PGM = BASE / "maps" / "costmap.pgm"
CFG_PATH = BASE / "weights.cfg"
RESOLUTION = 0.05
ORIGIN_X = 0.0
ORIGIN_Y = -5.0

# Tips for each parameter
TIPS = {
    "SmacPlanner2D.cost_travel_multiplier":
        "增大 → 路径更短但更贴近障碍物\n减小 → 路径更平滑、偏离代价更低",
    "SmacPlannerHybrid.retrospective_penalty":
        "增大 → 更少回溯现象，路径更短但更激进\n减小 → 允许更多探索，适合复杂迷宫",
    "SmacPlannerLattice.cost_penalty":
        "增大 → 更偏好低代价区域，迂回避障\n减小 → 路径最短化，可能贴近障碍物边缘",
    "SmacPlannerLattice.change_penalty":
        "增大 → 更少方向切换，路径更平滑\n减小 → 允许更多转向，适合窄空间",
    "SmacPlannerLattice.non_straight_penalty":
        "增大 → 更偏好直线，路径呈折线段\n减小 → 允许更多曲线段，路径更自然",
    "SmacPlannerLattice.rotation_penalty":
        "增大 → 更少旋转，路径方向一致性好\n减小 → 允许频繁转向，灵活度高",
    "SmacPlannerLattice.retrospective_penalty":
        "增大 → 更激进搜索，速度更快\n减小 → 更保守搜索，路径质量更高",
}


DEFAULTS = {
    "SmacPlanner2D.cost_travel_multiplier": 2.0,
    "SmacPlannerHybrid.retrospective_penalty": 0.015,
    "SmacPlannerLattice.cost_penalty": 2.0,
    "SmacPlannerLattice.change_penalty": 0.1,
    "SmacPlannerLattice.non_straight_penalty": 1.2,
    "SmacPlannerLattice.rotation_penalty": 0.5,
    "SmacPlannerLattice.retrospective_penalty": 0.015,
}

def load_cfg_values(cfg_path, defaults):
    """从cfg文件读取参数，返回合并后的dict（优先cfg文件）。"""
    values = defaults.copy()
    if not os.path.exists(cfg_path):
        return values
    try:
        with open(cfg_path, "r") as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                k, v = line.split("=", 1)
                k = k.strip()
                try:
                    v = float(v.strip())
                except ValueError:
                    continue
                if k in values:
                    values[k] = v
    except Exception:
        pass
    return values

SLIDERS = [
    ("SmacPlanner2D.cost_travel_multiplier", "2D: cost_travel_multiplier", 0.1, 10.0, 0.1),
    ("SmacPlannerHybrid.retrospective_penalty", "Hybrid: retrospective_penalty", 0.0, 1.0, 0.005),
    ("SmacPlannerLattice.cost_penalty", "Lattice: cost_penalty", 0.1, 10.0, 0.1),
    ("SmacPlannerLattice.change_penalty", "Lattice: change_penalty", 0.0, 2.0, 0.01),
    ("SmacPlannerLattice.non_straight_penalty", "Lattice: non_straight_penalty", 0.5, 5.0, 0.05),
    ("SmacPlannerLattice.rotation_penalty", "Lattice: rotation_penalty", 0.0, 3.0, 0.05),
    ("SmacPlannerLattice.retrospective_penalty", "Lattice: retrospective_penalty", 0.0, 1.0, 0.005),
]

PLANNERS = [
    ("SmacPlanner2D",    "path_smac_2d.csv",      "#e74c3c"),
    ("SmacPlannerHybrid",  "path_smac_hybrid.csv",   "#2ecc71"),
    ("SmacPlannerLattice", "path_smac_lattice.csv",  "#3498db"),
]

START_XY = (2.5, -3.5)
GOAL_XY = (37.0, 2.5)


class GuiTuner:

    def __init__(self):
        # 1. 读取当前参数值
        self.cfg_values = load_cfg_values(str(CFG_PATH), DEFAULTS)

        self.fig = plt.figure(figsize=(22, 15))
        self.fig.canvas.manager.set_window_title("SMAC Planner Weight Tuner")
        self.fig.subplots_adjust(left=0.12, bottom=0.02, right=0.98, top=0.98)

        # 尝试最大化窗口（TkAgg后端）
        try:
            backend = matplotlib.get_backend()
            if backend == "TkAgg":
                self.fig.canvas.manager.window.state('zoomed')  # Windows/Linux
        except Exception:
            pass

        # Map area
        self.ax_img = self.fig.add_axes([0.14, 0.36, 0.83, 0.62])
        self.ax_img.set_xlabel("X [m]"); self.ax_img.set_ylabel("Y [m]")
        self.ax_img.set_title("SMAC Planners — Path Comparison")

        # Start/goal markers
        self.ax_img.scatter(*START_XY, c='yellow', s=80, marker='o',
                            edgecolors='black', linewidth=1.2, zorder=10)
        self.ax_img.scatter(*GOAL_XY, c='orange', s=120, marker='*',
                            edgecolors='black', linewidth=1.2, zorder=10)

        # Path lines
        self.path_lines = {}
        for name, _, color in PLANNERS:
            (line,) = self.ax_img.plot([], [], color=color, linewidth=1.5, label=name)
            self.path_lines[name] = line

        # Legend
        self.ax_img.legend(handles=[
            Patch(color='#ffffff', label='FREE'), Patch(color='#d3d3d3', label='Inflated'),
            Patch(color='#505050', label='Inscribed'), Patch(color='#000000', label='Lethal'),
            Line2D([0],[0], marker='o', color='w', markerfacecolor='yellow',
                   markeredgecolor='black', markersize=8, label='Start'),
            Line2D([0],[0], marker='*', color='w', markerfacecolor='orange',
                   markeredgecolor='black', markersize=10, label='Goal'),
        ], loc='upper left', fontsize=7, ncol=6, framealpha=0.8)

        # Planner checkboxes (left)
        self.ax_cb = self.fig.add_axes([0.14, 0.29, 0.15, 0.06])
        self.ax_cb.axis("off")
        self.ax_cb.set_facecolor("#f0f0f0")
        self.chk_labels = [n for n, _, _ in PLANNERS]
        self.chk_visible = [True, True, True]
        self.chk = CheckButtons(self.ax_cb, self.chk_labels, self.chk_visible)
        self.chk.on_clicked(self._on_check)

        # Smoothing checkbox (right)
        self.ax_smooth = self.fig.add_axes([0.29, 0.29, 0.15, 0.06])
        self.ax_smooth.axis("off")
        self.ax_smooth.set_facecolor("#f0f0f0")
        self.smooth_enabled = [False]
        self.chk_smooth = CheckButtons(self.ax_smooth, ["Smoothing"], self.smooth_enabled)
        self.chk_smooth.on_clicked(self._on_smooth_check)

        # Sliders
        self.sliders = {}
        s_left = 0.14; s_start = 0.268; s_gap = 0.032; s_h = 0.020; s_w = 0.26
        self.slider_axes = {}  # key → axes (for hover detection)
        for i, (key, label, vmin, vmax, step) in enumerate(SLIDERS):
            ax_s = self.fig.add_axes([s_left, s_start - i * s_gap, s_w, s_h])
            # 用cfg文件中的值初始化滑块
            slider = Slider(ax_s, label, vmin, vmax, valinit=self.cfg_values.get(key, DEFAULTS[key]), valstep=step)
            slider.on_changed(lambda v, k=key: self._on_slider_change(k))
            self.sliders[key] = slider
            self.slider_axes[key] = ax_s

        # Hover detection for tips
        self.fig.canvas.mpl_connect('motion_notify_event', self._on_hover)

        # Buttons
        btn_y = s_start - len(SLIDERS) * s_gap - 0.002
        btn_w = s_w * 0.31
        ax_btn = self.fig.add_axes([s_left, btn_y, btn_w, 0.026])
        self.btn = Button(ax_btn, "Re-plan"); self.btn.on_clicked(self.replan)
        ax_ref = self.fig.add_axes([s_left + s_w * 0.345, btn_y, btn_w, 0.026])
        self.btn_refresh = Button(ax_ref, "Refresh"); self.btn_refresh.on_clicked(self.refresh)
        ax_save = self.fig.add_axes([s_left + s_w * 0.69, btn_y, btn_w, 0.026])
        self.btn_save = Button(ax_save, "Save Map"); self.btn_save.on_clicked(self.save_map)

        # Status bar
        self.ax_status = self.fig.add_axes([0.14, 0.005, 0.83, 0.018])
        self.ax_status.axis("off")
        self._set_status("Ready")

        # Stats area
        self.ax_stats = self.fig.add_axes([0.43, 0.035, 0.54, 0.305])
        self.ax_stats.axis("off")

        # Debounce timer for auto-replan
        self._replan_timer = self.fig.canvas.new_timer(interval=800)
        self._replan_timer.single_shot = True
        self._replan_timer.add_callback(lambda: self.replan(None))

        # Load costmap
        self.costmap_img = None; self.costmap_extent = None
        self._load_costmap()

    # === Slider auto-replan ===
    def _on_hover(self, event):
        """Show tip when mouse hovers over a slider — only update on change."""
        if event.x is None or event.y is None:
            return
        hit = None
        for key, ax in self.slider_axes.items():
            bbox = ax.get_position()
            fx = event.x / self.fig.bbox.width
            fy = event.y / self.fig.bbox.height
            if bbox.x0 <= fx <= bbox.x1 and bbox.y0 <= fy <= bbox.y1:
                hit = key
                break
        if hit != getattr(self, '_hovered_key', None):
            self._hovered_key = hit
            if hit is not None:
                self._show_tip(hit)
                self.fig.canvas.draw_idle()
            elif self.ax_stats.texts:
                self.ax_stats.clear(); self.ax_stats.axis("off")
                self.fig.canvas.draw_idle()

    def _on_slider_change(self, key):
        self._replan_timer.stop()
        self._set_status("Adjusting weights...")
        self._show_tip(key)
        self.fig.canvas.draw_idle()
        self._replan_timer.start()

    def _show_tip(self, key):
        self.ax_stats.clear(); self.ax_stats.axis("off")
        tip = TIPS.get(key, "")
        val = self.sliders[key].val if key in self.sliders else 0
        self.ax_stats.text(0.02, 0.95, f"{key}\n= {val:.4f}\n\n{tip}",
                           fontsize=9, va="top", ha="left",
                           bbox=dict(boxstyle="round,pad=0.5", facecolor="#ffffcc", alpha=0.9))

    # === Checkbox ===
    def _on_check(self, label):
        self.chk_visible = list(self.chk.get_status())
        idx = self.chk_labels.index(label)
        if label in self.path_lines:
            self.path_lines[label].set_visible(self.chk_visible[idx])
        self.fig.canvas.draw_idle()

    def _on_smooth_check(self, label):
        self.smooth_enabled = list(self.chk_smooth.get_status())
        self._replan_timer.stop()
        self._replan_timer.start()

    # === Costmap ===
    def _load_costmap(self):
        if not COSTMAP_PGM.exists(): return
        with open(COSTMAP_PGM, 'rb') as f:
            assert f.readline().strip() == b'P5'
            line = f.readline()
            while line.startswith(b'#'): line = f.readline()
            w, h = map(int, line.split())
            f.readline()
            data = np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w)
        img = np.full((h, w, 3), 128, dtype=np.uint8)
        img[(data >= 1) & (data <= 252)] = [211, 211, 211]
        img[data == 0]   = [255, 255, 255]
        img[data == 254] = [0, 0, 0]
        img[data == 253] = [80, 80, 80]
        img[data == 255] = [128, 128, 128]
        self.costmap_img = img
        self.costmap_extent = [ORIGIN_X, ORIGIN_X + w * RESOLUTION,
                               ORIGIN_Y, ORIGIN_Y + h * RESOLUTION]

    # === Draw paths from CSV ===
    def _draw_paths(self):
        for name, fname, color in PLANNERS:
            csv_path = BASE / fname
            pts = None
            if csv_path.exists():
                try:
                    data = np.loadtxt(csv_path, delimiter=',', skiprows=1)
                    if data.ndim == 1: data = data.reshape(1, -1)
                    pts = data
                except Exception: pass
            if name in self.path_lines:
                self.path_lines[name].set_data(pts[:, 0] if pts is not None else [],
                                               pts[:, 1] if pts is not None else [])
            else:
                (line,) = self.ax_img.plot(pts[:, 0] if pts is not None else [],
                                           pts[:, 1] if pts is not None else [],
                                           color=color, linewidth=1.5, zorder=5)
                self.path_lines[name] = line

    # === Config ===
    def get_values(self):
        return {k: self.sliders[k].val for k in self.sliders}

    def write_config(self):
        with open(CFG_PATH, "w") as f:
            for k, v in self.get_values().items():
                f.write(f"{k}={v}\n")
            # Smoothing params
            val = 1.0 if self.smooth_enabled[0] else 0.0
            for prefix in ["SmacPlanner2D", "SmacPlannerLattice"]:
                f.write(f"{prefix}.smoother.do_refinement={val}\n")
            f.write(f"SmacPlannerHybrid.smooth_path={val}\n")

    # === Core actions ===
    def save_map(self, event):
        out_path = BASE / "maps" / "map_screenshot.png"
        self.fig.savefig(out_path, dpi=250, bbox_inches='tight')
        self._set_status(f"Map saved to {out_path}")
        self.fig.canvas.draw_idle()

    def refresh(self, event):
        self._load_costmap()
        self.ax_img.clear()
        if self.costmap_img is not None:
            self.ax_img.imshow(self.costmap_img, extent=self.costmap_extent, zorder=1)
        self.ax_img.set_xlabel("X [m]"); self.ax_img.set_ylabel("Y [m]")
        self.ax_img.set_title("SMAC Planners — Path Comparison")
        self.ax_img.scatter(*START_XY, c='yellow', s=80, marker='o',
                            edgecolors='black', linewidth=1.2, zorder=10)
        self.ax_img.scatter(*GOAL_XY, c='orange', s=120, marker='*',
                            edgecolors='black', linewidth=1.2, zorder=10)
        self.path_lines = {}
        for name, _, color in PLANNERS:
            (line,) = self.ax_img.plot([], [], color=color, linewidth=1.5, label=name, zorder=5)
            self.path_lines[name] = line
        self._draw_paths()
        for name in self.path_lines:
            idx = self.chk_labels.index(name)
            self.path_lines[name].set_visible(self.chk_visible[idx])
        self.ax_stats.clear(); self.ax_stats.axis("off")
        self.ax_stats.text(0, 0.5, "Paths reloaded.", fontfamily="sans-serif",
                           fontsize=11, va="center", ha="left")
        self._set_status("Paths reloaded")
        self.fig.canvas.draw()

    def replan(self, event):
        self.write_config()
        self._set_status("Running planners...")
        self.fig.canvas.draw(); plt.pause(0.01)

        try:
            result = subprocess.run(
                ["bash", "-c",
                 f"source /opt/ros/jazzy/setup.sh && cd {BUILD_DIR} && ./test_smac_planners"],
                capture_output=True, text=True, timeout=30)
        except subprocess.TimeoutExpired:
            self._show_error("Timeout"); return
        except FileNotFoundError:
            self._show_error("Binary not found"); return
        except Exception as e:
            self._show_error(str(e)); return

        stdout = result.stdout + result.stderr
        if "StartOccupied" in stdout: self._show_error("Start occupied"); return
        if "StartOutsideMapBounds" in stdout: self._show_error("Start outside bounds"); return
        if "NoValidPathCouldBeFound" in stdout: self._show_error("No path found"); return
        if "Costmap configure failed" in stdout: self._show_error("Costmap failed"); return

        self._load_costmap()
        self.ax_img.clear()
        if self.costmap_img is not None:
            self.ax_img.imshow(self.costmap_img, extent=self.costmap_extent, zorder=1)
        self.ax_img.set_xlabel("X [m]"); self.ax_img.set_ylabel("Y [m]")
        self.ax_img.set_title("SMAC Planners — Path Comparison")
        self.ax_img.scatter(*START_XY, c='yellow', s=80, marker='o',
                            edgecolors='black', linewidth=1.2, zorder=10)
        self.ax_img.scatter(*GOAL_XY, c='orange', s=120, marker='*',
                            edgecolors='black', linewidth=1.2, zorder=10)
        self.path_lines = {}
        for name, _, color in PLANNERS:
            (line,) = self.ax_img.plot([], [], color=color, linewidth=1.5, label=name, zorder=5)
            self.path_lines[name] = line
        self._draw_paths()
        for name in self.path_lines:
            idx = self.chk_labels.index(name)
            self.path_lines[name].set_visible(self.chk_visible[idx])
        self.ax_stats.clear(); self.ax_stats.axis("off")        
        self._set_status("Planning Completed!")
        self.fig.canvas.draw()

    # === Helpers ===
    def _set_status(self, msg):
        self.ax_status.clear(); self.ax_status.axis("off")
        self.ax_status.text(0, 0.5, msg, fontsize=8, va="center", ha="left")

    def _show_error(self, msg):
        self.ax_stats.clear(); self.ax_stats.axis("off")
        self.ax_stats.text(0, 0.5, f"ERROR: {msg}", fontfamily="sans-serif",
                           fontsize=12, color="red", va="center")
        self._set_status(f"ERROR: {msg}")
        self.fig.canvas.draw()


def main():
    GuiTuner()
    plt.show()


if __name__ == "__main__":
    main()
