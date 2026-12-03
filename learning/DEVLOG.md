# 第 1 周实战记录（DEVLOG）

## 1. 环境与基线信息

- **周期**：2026-11-30 ~ 2026-12-03（第 1 周）
- **上游仓库**：`AtsushiSakai/PythonRobotics`（分支 `master`，基线 commit `ef64608ceb0012f2a0b3d532fddc80243e807cfa`）
- **本地路径**：`e:\work\PythonRobotics`
- **Python 环境**：Windows Python 3.13 独立虚拟环境 `.venv`
- **依赖安装**（按固定版本安装，跳过需 MSVC 编译的 `ecos==2.0.14`）：
  ```powershell
  py -3.13 -m venv .venv
  .\.venv\Scripts\pip.exe install numpy==2.5.4 scipy==1.18.1 matplotlib==3.11.2 cvxpy==1.9.3 pytest==9.2.0 pytest-xdist==3.8.0 mypy==2.4.1 ruff==0.17.1
  ```
- **复现运行命令**：
  ```powershell
  # 1. Pure Pursuit 原始动画
  .\.venv\Scripts\python.exe PathTracking\pure_pursuit\pure_pursuit.py
  # 2. LQR 原始动画
  .\.venv\Scripts\python.exe PathTracking\lqr_steer_control\lqr_steer_control.py
  # 3. 本周 Lfc 参数对比实验（打印摘要并保存对比图）
  .\.venv\Scripts\python.exe learning\exp_pure_pursuit_lfc.py
  ```

## 2. Pure Pursuit 闭环调用链与 `Lfc` 参数对比实验

### 2.1 主循环调用链
- **控制层**：`proportional_control(target_speed, state.v)` 计算纵向加速度 `ai`；`pure_pursuit_steer_control(state, target_course, target_ind)` 基于后轴中心 `(rear_x, rear_y)` 寻找前视目标点并输出前轮转角 `di`（弧度）。
- **运动学更新层**：`State.update(ai, di)` 按离散步长 `dt = 0.1 s` 推进车辆位置 `(x, y)`、航向角 `yaw`、速度 `v` 与后轴坐标 `(rear_x, rear_y)`。

### 2.2 `Lfc` 单参数对比数据
- **实验脚本**：`learning/exp_pure_pursuit_lfc.py`（通过 `SafeTargetCourse` 子类补全上游末尾索引边界检查，不修改上游源码）
- **固定参数**：`k = 0.1`，`Kp = 1.0`，`dt = 0.1 s`，`WB = 2.9 m`，目标速度 `10 km/h`，初态 `(x=0.0, y=-3.0, yaw=0.0, v=0.0)`
- **对比图**：`learning/lfc_comparison.png`

| `Lfc` (m) | 到终点 | 用时 (s) | 最大转角 (deg) | 平均偏离 (m) | 最大偏离 (m) | 轨迹现象 |
| :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **0.5** | 是 | 68.3 | 45.0 | 2.59 | 6.70 | 反复打满转角、剧烈画龙震荡 |
| **2.0**（默认） | 是 | 40.4 | 45.0 | 0.82 | 3.38 | 稳定性与贴合度折中最佳 |
| **6.0** | 是 | 37.0 | 38.1 | 1.19 | 3.33 | 转向最柔和，但弯道明显提前切内弯 |

### 2.3 预期与实际结果的差异
1. **直觉以为 `Lfc` 越小越贴线，实际反而偏离最大**：原本以为前视距离缩短到 `0.5 m` 会让小车紧盯参考线、误差更小；但实测反而因为前瞻过短、响应过激，前轮频繁打到 `45.0 deg` 限幅并大幅超调画龙，平均偏离飙升到 `2.59 m`、用时拉长到 `68.3 s`（远差于默认 `2.0 m` 的 `0.82 m` / `40.4 s`）。
2. **原本以为 `Lfc = 6.0 m` 切内弯会导致最大偏离也高于 `2.0 m`，但实测最大偏离反而略小（`3.33 m` vs `3.38 m`）**：因为初始点 `(0, -3.0)` 本身就偏离起点约 `3 m`，`Lfc = 6.0 m` 起步拉回更平缓，但全程平均偏离（`1.19 m`）确实显著差于 `2.0 m`（`0.82 m`），且切内弯抄近路让总用时最短（`37.0 s`）。
3. **工程边界意外**：运行 `Lfc = 0.5 m` 时暴露了上游 `TargetCourse.search_target_index` 缺少 `(ind + 1) < len(self.cx)` 保护的 `IndexError`；最终通过 `SafeTargetCourse` 子类隔离修复，保持上游源码干净。

## 3. LQR 单参数观察（`Q` 与 `R`）

- 在 `PathTracking/lqr_steer_control/lqr_steer_control.py` 中定位到权重矩阵：`Q = np.eye(4)` 惩罚横向与航向误差状态，`R = np.eye(1)` 惩罚前轮转向控制输入。
- 固定其他参数，单参数改为 `R = np.eye(1) * 100.0`（放大控制代价 100 倍）后，控制器明显抑制大幅转向动作，导致过弯时跟踪误差显著增大；实验结束后已恢复上游源码干净。

## 4. 第 1 周任务卡验收清单

- [x] **周一**：fork/clone 仓库、配置 Python 3.13 `.venv` 独立环境、固定 commit SHA 并跑通 Pure Pursuit 原始动画
- [x] **周二**：拆解 `main()` 中 `State.update` 与 `pure_pursuit_steer_control` 调用链，理清位置、航向、速度、步长及后轴坐标物理意义
- [x] **周三**：固定其他参数对比 `Lfc = 0.5 / 2.0 / 6.0 m`，编写 `learning/exp_pure_pursuit_lfc.py` 并生成 `learning/lfc_comparison.png`；完成 LeetCode 11
- [x] **周四**：跑通 LQR 示例，定位 `Q`/`R` 并完成 `R=1` vs `R=100` 单参数对比；完成 LeetCode 283
- [x] **周五**：在干净上游基线下重跑验证、整理 `DEVLOG.md`、提交 `learning/` 产物并推送至个人 GitHub fork
