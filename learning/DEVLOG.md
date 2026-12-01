# 第 1 周实战记录（DEVLOG）

## 1. 环境与基线信息

- **日期**：2026-11-30
- **上游仓库**：`AtsushiSakai/PythonRobotics`（分支 `master`，commit `ef64608ceb0012f2a0b3d532fddc80243e807cfa`）
- **本地路径**：`e:\work\PythonRobotics`
- **Python 环境**：Windows Python 3.13 独立虚拟环境 `.venv`
- **依赖安装**（跳过需 MSVC 编译的 `ecos==2.0.14`）：
  ```powershell
  py -3.13 -m venv .venv
  .\.venv\Scripts\pip.exe install numpy==2.5.4 scipy==1.18.1 matplotlib==3.11.2 cvxpy==1.9.3 pytest==9.2.0 pytest-xdist==3.8.0 mypy==2.4.1 ruff==0.17.1
  ```
- **运行命令**：
  ```powershell
  .\.venv\Scripts\python.exe PathTracking\pure_pursuit\pure_pursuit.py
  .\.venv\Scripts\python.exe PathTracking\lqr_steer_control\lqr_steer_control.py
  .\.venv\Scripts\python.exe learning\week1_pure_pursuit_exp.py
  ```

## 2. Pure Pursuit 主调用链与 `Lfc` 参数实验

- **核心调用链**：`main()` 循环中依次调用 `proportional_control`（纵向加速度）→ `pure_pursuit_steer_control`（按后轴位置找前视点算前轮转角 `di`）→ `state.update(ai, di)`（推进位置 `x/y`、航向 `yaw`、速度 `v`，步长 `dt = 0.1 s`）。
- **实验对比（固定其他参数，只改 `Lfc`）**：
  - `Lfc = 0.5`：前视距离过短，转向响应过激，遇到弯道出现明显来回震荡，与目标曲线交集很少。
  - `Lfc = 2.0`（默认）：在稳定性和贴合度之间折中，整体跟踪平稳。
  - `Lfc = 6.0`：前视距离过长，直道和缓弯走得很稳，但遇弯道会提前切弯，贴合变差。
- **对比图**：`learning/outputs/week1_pure_pursuit_lfc_compare.png`
- **边界发现**：复现 `Lfc = 0.5` 时发现上游 `TargetCourse.search_target_index` 的 `while True` 缺少末端索引检查（`ind + 1 < len(self.cx)`），小车贴近末尾点时会触发 `IndexError`；实验脚本中通过 `SafeTargetCourse` 子类补上边界保护（未改上游原文件）。

## 3. LQR 单参数观察（`Q` 与 `R`）

- 在 `PathTracking/lqr_steer_control/lqr_steer_control.py` 中，`Q = np.eye(4)` 惩罚状态偏离，`R = np.eye(1)` 惩罚转向控制量。
- 将 `R` 放大 100 倍（`R = np.eye(1) * 100.0`）后，转向动作变保守，转弯处轨迹偏差明显增大。
