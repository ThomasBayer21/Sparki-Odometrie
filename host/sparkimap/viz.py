"""Live-Visualisierung der Occupancy-Grid mit Matplotlib (oder headless als PNG)."""
from __future__ import annotations

import math


class MapViz:
    def __init__(self, slam, headless: bool = False, out: str = "map.png"):
        self.slam = slam
        self.headless = headless
        self.out = out
        import matplotlib
        if headless:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        self.plt = plt
        if not headless:
            plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(8, 8))

    def update(self, scan=None) -> None:
        ax = self.ax
        ax.clear()
        g = self.slam.grid
        extent = [g.origin, g.origin + g.n * g.res, g.origin, g.origin + g.n * g.res]
        ax.imshow(g.probability(), cmap="gray_r", vmin=0, vmax=1,
                  extent=extent, origin="lower")
        poses = self.slam.poses
        if len(poses) > 1:
            ax.plot([p.x for p in poses], [p.y for p in poses],
                    "-g", lw=1, alpha=0.7, label="Pose-Trail")
        p = self.slam.pose
        ax.arrow(p.x, p.y, 0.15 * math.cos(p.theta), 0.15 * math.sin(p.theta),
                 head_width=0.06, color="r", label="Roboter")
        if scan is not None:
            pts = scan.world_points(p)
            if len(pts):
                ax.plot(pts[:, 0], pts[:, 1], "b.", ms=3, alpha=0.6, label="Scan")
        ax.set_aspect("equal")
        ax.legend(loc="upper right")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_title("Sparki SLAM (Ultraschall-Scan + Schrittmotor-Odometrie)")
        if self.headless:
            self.fig.savefig(self.out, dpi=120)
        else:
            self.fig.canvas.draw_idle()
            self.plt.pause(0.05)

    def close(self) -> None:
        self.plt.close(self.fig)
