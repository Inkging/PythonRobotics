"""Week 1: Pure Pursuit look-ahead distance (Lfc) comparison experiment."""

import math
import pathlib
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from PathTracking.pure_pursuit import pure_pursuit as pp  # noqa: E402


class SafeTargetCourse(pp.TargetCourse):
    """Fix upstream IndexError when nearest point reaches the last waypoint."""

    def search_target_index(self, state):
        if self.old_nearest_point_index is None:
            return super().search_target_index(state)

        ind = self.old_nearest_point_index
        distance_this_index = state.calc_distance(self.cx[ind], self.cy[ind])
        while ind + 1 < len(self.cx):
            distance_next_index = state.calc_distance(self.cx[ind + 1], self.cy[ind + 1])
            if distance_this_index < distance_next_index:
                break
            ind += 1
            distance_this_index = distance_next_index
        self.old_nearest_point_index = ind

        lf = pp.k * state.v + pp.Lfc
        while lf > state.calc_distance(self.cx[ind], self.cy[ind]):
            if (ind + 1) >= len(self.cx):
                break
            ind += 1
        return ind, lf


def run_experiment(lfc: float, target_speed_kmh: float = 10.0, max_time: float = 100.0) -> dict:
    """Run Pure Pursuit with a given Lfc and return trajectory + summary metrics."""
    orig_lfc = pp.Lfc
    pp.Lfc = lfc
    try:
        cx = np.arange(0, 50, 0.5)
        cy = [math.sin(ix / 5.0) * ix / 2.0 for ix in cx]
        target_speed = target_speed_kmh / 3.6

        state = pp.State(x=0.0, y=-3.0, yaw=0.0, v=0.0)
        states = pp.States()
        time = 0.0
        states.append(time, state)

        course = SafeTargetCourse(cx, cy)
        target_ind, _ = course.search_target_index(state)
        last_ind = len(cx) - 1

        while time <= max_time and target_ind < last_ind:
            ai = pp.proportional_control(target_speed, state.v)
            di, target_ind = pp.pure_pursuit_steer_control(state, course, target_ind)
            state.update(ai, di)
            time += pp.dt
            states.append(time, state)

        goal_dist = math.hypot(state.x - cx[-1], state.y - cy[-1])
        return {
            "lfc": lfc,
            "k": pp.k,
            "dt": pp.dt,
            "target_speed_kmh": target_speed_kmh,
            "reached": target_ind >= last_ind,
            "time_s": time,
            "steps": len(states.t) - 1,
            "goal_dist_m": goal_dist,
            "cx": cx,
            "cy": cy,
            "x": states.x,
            "y": states.y,
        }
    finally:
        pp.Lfc = orig_lfc


def format_summary(results: list[dict]) -> str:
    """Build a compact parameter and result summary table."""
    lines = [
        "Pure Pursuit Lfc 实验摘要",
        f"{'Lfc [m]':>8} | {'Reached':>7} | {'Time [s]':>8} | {'Steps':>5} | {'Goal Dist [m]':>13}",
        "-" * 54,
    ]
    for r in results:
        lines.append(
            f"{r['lfc']:>8.1f} | {str(r['reached']):>7} | {r['time_s']:>8.1f} | "
            f"{r['steps']:>5d} | {r['goal_dist_m']:>13.3f}"
        )
    return "\n".join(lines)


def save_comparison_plot(results: list[dict], out_path: pathlib.Path) -> None:
    """Save reference course and all trajectories into one comparison figure."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    plt.figure(figsize=(9, 6))
    plt.plot(results[0]["cx"], results[0]["cy"], ".r", label="course", markersize=4)

    styles = {0.5: ("-", "tab:orange"), 2.0: ("-", "tab:blue"), 6.0: ("--", "tab:green")}
    for r in results:
        ls, color = styles.get(r["lfc"], ("-", None))
        plt.plot(r["x"], r["y"], linestyle=ls, color=color, linewidth=1.8, label=f"Lfc={r['lfc']}")

    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.title("Pure Pursuit Trajectory Comparison (Lfc = 0.5 / 2.0 / 6.0)")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(out_path, dpi=150)
    plt.close()


def main() -> None:
    lfc_values = [0.5, 2.0, 6.0]
    results = [run_experiment(lfc) for lfc in lfc_values]
    print(format_summary(results))

    out_path = pathlib.Path(__file__).resolve().parent / "outputs" / "week1_pure_pursuit_lfc_compare.png"
    save_comparison_plot(results, out_path)
    print(f"\n对比图已保存至: {out_path}")


if __name__ == "__main__":
    main()
