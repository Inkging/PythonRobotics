import math
import pathlib
import sys

import matplotlib.pyplot as plt
import numpy as np

ROOT_DIR = pathlib.Path(__file__).resolve().parent.parent
sys.path.append(str(ROOT_DIR))
from PathTracking.pure_pursuit import pure_pursuit as pp


class SafeTargetCourse(pp.TargetCourse):
    def search_target_index(self, state):
        if self.old_nearest_point_index is None:
            return super().search_target_index(state)

        ind = self.old_nearest_point_index
        distance_this_index = state.calc_distance(self.cx[ind], self.cy[ind])

        while (ind + 1) < len(self.cx):
            distance_next_index = state.calc_distance(
                self.cx[ind + 1], self.cy[ind + 1]
            )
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


def run_experiment(lfc_value: float):
    # fixed other parameters,only change lfc value
    pp.Lfc = lfc_value

    cx = np.arange(0, 50, 0.5)
    cy = np.array([math.sin(ix / 5.0) * ix / 2.0 for ix in cx])
    target_speed = 10.0 / 3.6  # 10km/h -> m/s
    max_time = 100.0

    # exp initial state = origin initial state
    state = pp.State(x=-0.0, y=-3.0, yaw=0.0, v=0.0)
    states = pp.States()
    time = 0.0
    states.append(time, state)

    target_course = SafeTargetCourse(cx, cy)
    target_ind, _ = target_course.search_target_index(state)
    last_index = len(cx) - 1

    steers_deg = []  # record steering angle for each time step
    errors = []  # record lateral error which rear axle is from the target course for each time step

    while max_time >= time and last_index > target_ind:
        ai = pp.proportional_control(target_speed, state.v)
        di, target_ind = pp.pure_pursuit_steer_control(state, target_course, target_ind)
        state.update(ai, di)

        time += pp.dt
        states.append(time, state)
        steers_deg.append(abs(math.degrees(di)))
        min_err = float(np.min(np.hypot(cx - state.rear_x, cy - state.rear_y)))
        errors.append(min_err)

    return {
        "Lfc": lfc_value,
        "reached": target_ind >= last_index,
        "sim_time": time,
        "max_steer_deg": max(steers_deg) if steers_deg else 0.0,
        "mean_err": float(np.mean(errors)) if errors else 0.0,
        "max_err": float(np.max(errors)) if errors else 0.0,
        "cx": cx,
        "cy": cy,
        "states": states,
    }


def print_experiment_summary(results):
    """打印参数实验摘要表，便于直接复制到 DEVLOG.md。"""
    print("\n=== Pure Pursuit Lfc 参数对比实验摘要 ===")
    print(f"固定参数: k={pp.k}, Kp={pp.Kp}, dt={pp.dt}s, WB={pp.WB}m")
    print(
        f"{'Lfc(m)':>6} | {'到终点':>6} | {'用时(s)':>7} | {'最大转角(deg)':>13} | {'平均偏离(m)':>11} | {'最大偏离(m)':>11}"
    )
    print("-" * 70)
    for r in results:
        flag = "是" if r["reached"] else "否"
        print(
            f"{r['Lfc']:6.1f} | {flag:>6} | {r['sim_time']:7.1f} | "
            f"{r['max_steer_deg']:13.1f} | {r['mean_err']:11.2f} | {r['max_err']:11.2f}"
        )


def main():
    lfc_list = [0.5, 2.0, 6.0]
    results = [run_experiment(lfc) for lfc in lfc_list]
    print_experiment_summary(results)
    plt.figure(figsize=(10, 6))
    plt.plot(
        results[0]["cx"],
        results[0]["cy"],
        "--k",
        linewidth=1.5,
        label="Reference course",
    )
    for r in results:
        plt.plot(
            r["states"].x, r["states"].y, linewidth=1.8, label=f"Lfc = {r['Lfc']} m"
        )

    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.title("Pure Pursuit: Look-ahead Distance (Lfc) Comparison")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()

    # 先保存图片再弹窗显示，避免关闭窗口后丢失图像
    out_path = pathlib.Path(__file__).resolve().parent / "lfc_comparison.png"
    plt.savefig(out_path, dpi=150, bbox_inches="tight")
    print(f"\n对比图已保存至: {out_path}")
    plt.show()


if __name__ == "__main__":
    main()
