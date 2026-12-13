# 赛题三 · S弯（S-Curve）完整思路

## 背景

主车在连续弯道（S 形）内行驶，限速 30 km/h，禁止压线、禁止碰撞，弯道两侧布有锥桶（unknownUnmovableObject，0.3×0.3）。两个变体：复合弯道（da07a，24 个锥桶沿 S 连续摆）和 S弯场景（da079，14 个锥桶集中在南北两个弯顶）。现象：da07a 能走完，da079 在第二个弯会「速度直接掉 0 / 出现停止线」。

## 最终成功的修改（按问题编号）

### 1. 限速 30 km/h

**现象**：地图限速 70 km/h，默认巡航 40 km/h 会超 30 扣分。

**修改**：`modules/planning/planning_component/conf/planning.conf` 的 `--default_cruise_speed` 改为 8.0（第 4 行，28.8 km/h）。flagfile 运行时软链接指到 profile，要同时改 profile 同名文件。

### 2. 弯道曲率限速 + kappa 惩罚放宽

**现象**：横向加速度上限太小会把曲率限速压到走不动；ST 速度优化器对曲率惩罚太大，会在限速基础上二次压速。

**修改**：
- `modules/planning/tasks/speed_bounds_decider/conf/default_conf.pb.txt` 的 `max_centric_acceleration_limit` 改为 3.0（第 3 行）。
- `modules/planning/tasks/piecewise_jerk_speed/conf/default_conf.pb.txt` 的 `kappa_penalty_weight` 改为 1.0（第 3 行）。

### 3. 锥桶绕行（SL）

**现象**：贴边锥桶被 IsNonmovableObstacle 当成「会动 → 停车等待」，PathDecider 给 STOP，ST 可行域被切断，速度优化器 primal infeasible，车停了。

**修改**：
- `modules/planning/planning_base/common/obstacle_blocking_analyzer.cc` 的 `IsNonmovableObstacle`（第 61~70 行）对 UNKNOWN_UNMOVABLE / UNKNOWN 返回 true（不可移动 → 绕行），行人/自行车仍返回 false。
- `modules/planning/planning_component/conf/planning.conf` 的 `--nonstatic_obstacle_nudge_l_buffer` 改为 0.2（第 30 行）。
- `modules/planning/tasks/speed_bounds_decider/conf/default_conf.pb.txt` 的 `boundary_buffer` 改为 0.15（第 2 行）。

### 4. 第二个弯「速度掉 0 / 停止线」（关键修复）

**现象**：da079 在第二个弯速度直接掉 0，出现停止线（实为 STOP 决策导致的停车）。

**根因**：speed_decider 对「已经 nudge 绕行的静态锥桶」仍生成硬 STOP，ST 图要车在锥桶跟前刹停 → 速度优化器 `primal infeasible` → 速度曲线为空 → 车卡死。nudge 的本意是「绕过去」，不该再 STOP。

**修改**：`modules/planning/tasks/speed_decider/speed_decider.cc` 的 `IsStatic()` 分支：静态障碍物若已有横向 nudge 决策（`HasLateralDecision() && LateralDecision().has_nudge()`），就 `AppendIgnoreDecision` 跳过硬 STOP（nudge 减速由 speed_bounds_decider 负责）。

## 关键踩坑

- **「速度掉 0」的排查链条**：日志先看 `Failed to run tasks[SPEED_DECIDER]: Get object decision by speed profile failed`，再往上追 `piecewise_jerk_speed ... primal infeasible`。两个根因：speed_decider 对 nudge 障碍物重复 STOP + 本地 `v_lower_bound` 被改成 1.0（原版 0.0）与停车（v=0）冲突。后者已在仓库里回退为 0.0，本地若再出现「速度掉 0」，先查这一处。
- 配置两条加载路径：任务 conf（speed_bounds_decider / piecewise_jerk_speed / lane_follow_path / path_decider）编译后落到 `share`；`planning.conf` 是 flagfile，运行时软链接指到 `profile`，改错地方白改。
- 过弯 SL（绕行、贴线）和 ST（限速、掉速）分开看：SL 没可行路径，ST 再快也是 0。
- 两个变体差别：da079 中间没锥桶，路径会切角漂向弯顶锥桶，是掉速的触发场景；da07a 中间有锥桶连续引导，能走完。

---

## 后续更新（2026-12-13）

### 5. 挂 N：fast_stop 兜底停车 QP 无解 + 路径 QP 权重放松

**现象**：S 弯仍挂 N。日志 `fallback speed optimizer failed` + `primal infeasible`。

**根因**：
- `fast_stop_trajectory_fallback.cc` 兜底停车 QP 的 jerk 上界写死 `0.0`（jerk ∈ [-4,0]，只能让减速更负、不能回正松减速），车在最大减速时停不下来 → 无解。主速度优化器用的是 `FLAGS_longitudinal_jerk_upper_bound`（=2.0，允许正 jerk），这里不一致。
- 路径 QP 平滑权重（`dl/ddl/dddl_weight`）拉太高，S 弯路径太硬解不动。

**修改**：
- `fast_stop_trajectory_fallback.cc`：jerk 上界 `0.0 → FLAGS_longitudinal_jerk_upper_bound`（第 65~66 行）。
- `lane_follow_path/conf/default_conf.pb.txt`：`dl_weight 30→10`、`ddl_weight 1500→300`、`dddl_weight 50000→5000`（放松平滑权重）。
- `speed_bounds_decider/conf/default_conf.pb.txt`：`max_centric_acceleration_limit 3.0 → 1.5`（过弯限速再压低）。
