# FR3 项目同步状态(给 Claude 审核用)

> 用途:每次开新对话审核模块时,把本文件放进 project files,Claude 读完即获得完整上下文。
> 维护人：项目维护者。每完成一项审核 / 改一处 spec,就回来更新本文件。
> 最后更新:2026-05-31(M5/M6 集成闭环、MuJoCo weld 抓取、批量评测/绘图脚本已入 main)

---

## 0. 我是谁 / 项目一句话

项目维护者负责 **M5(仿真环境)+ M6(任务集成)+ 集成协调**。

项目:用 MuJoCo + Python 从零搭 FR3(7-DOF + Franka Hand)仿真控制系统,以"垂直堆 3 块积木"为任务载体,覆盖建模(M1)、IK(M2)、轨迹(M3)、控制(M4)、环境(M5)、集成(M6)。纯仿真,不上真机(stretch goal)。

**权威文档**:`INTERFACE_SPEC`(project files 里当前那份即最新,**现为 v5**),`FR3_sim_plan_final`。审核时以这两份 + 实际实现三方对照。

---

## 1. 分支 / main 现状

| 分支 | 内容 | 状态 |
|---|---|---|
| `main` (default) | M5 全部(scene/simulator/utils/logger.py)、`assets/`、requirements.txt、目录骨架;**+ v2 目录搬家(test_logger→M5/tests、demo_simulator/hello_arm→M5/examples,导入改 `from M5.xxx`)**;**+ get_gripper_width 缓存修复 + 文件头 docstring v0→v1**;**+ M3 轨迹规划已审已合并进 main**;**+ M4 控制器已审已合并进 main(SPEC v5 契约澄清)**;**+ M6 三块堆叠 pipeline 已集成,抓取改为 MuJoCo weld equality,批量评测/绘图脚本已加入 experiments/** | 基线(已 push) |
| `import/m1` | M1 运动学;**+ euler_zyx 万向锁判据 bug 修复**;**+ 已按 v2 整理目录(tests/examples/…)** | **已合并进 main** |
| `import/m2` | M2 逆运动学 | **已合并进 main** |
| `import/m3` | M3 轨迹规划;含 bspline / 堆积木三段式等加分项接口 | **已合并进 main** |
| `import/m4` | M4 控制器 | **已合并进 main** |

GitHub:https://github.com/LBCCB/fr3_stacking


合并计划:M1-M4 均已合并进 main;M5/M6 baseline 集成已闭环。后续可在不破坏 baseline 的前提下新增 pyramid / 多块等扩展任务。

---

## 2. 审核进度

- [x] **M1 已审** —— 原版 3 个阻塞 + 多个重要问题已全面重写并验证(详见 §3)。
- [x] **M1↔M5 验证闭环** —— FK / 几何 jacobian 对标 Simulator,100 随机构型钉死(详见 §3、§6.1)。**几何雅可比此前从未独立验证,这次首次锁定。**
- [x] **M2 已审已合**(xy)
- [x] **M3 已审已合**
- [x] **M4 已审已合**
- [x] **M5 自审低优项** —— get_gripper_width 缓存已修;logger / utils 回归测试已补;simulator reset/freejoint 地址处理已静态复核(见 §4)。
- [x] **M6 已集成** —— 三块竖直堆叠 baseline 已跑通;抓取使用 MuJoCo weld equality;批量随机评测和结果绘图脚本已加入(见 §6)。

**审核工作流约定**:一次审一个模块,把对应 branch 的代码贴进对话。M2-4 原则上**按最终实现回调 spec**,但全局约定(spec 第 0 节)和跨模块接口签名(被 simulator/pipeline 调用的那些)**不能为迁就单个模块而改** —— 那种情况要改的是模块代码,不是 spec。

---

## 3. M1 审核改动摘要

> ⚠️ 这段是 M2/M4 审核的对照基准(它们 import M1 的 forward_kinematics/jacobian/gravity)。

### M1 原版的问题
1. **(阻塞) kinematics.py 末尾 typo**:`return J_analyti`,jacobian_analytic 一调即 NameError。
2. **(阻塞) forward_kinematics 少乘 flange**:只乘 FR3_DH 7 节,返回 fr3_link7,违反 spec 1.1。jacobian 同样用 link7 原点当 p_ee。
3. **(阻塞) 缺模块级 gravity(q) 接口**:重力项只在 GravityTerm 类里,没暴露 spec 要求的 `from M1.kinematics import gravity`。
4. **(重要) g(q) 用手写估计的质量/质心**,达不到 < 1e-3 误差;且原本加载裸臂 fr3.xml,不含 hand 质量。
5. **(重要) test_gravity 缺失/不达标**:无 100 构型随机批量 + 硬 assert。
6. **(小) DH 注释写"标准 DH"**,实际是改进 DH(Craig);XML 路径硬编码。

### 重写后的最终状态
- **forward_kinematics(q)**:循环 7 节 FR3_DH 后再乘 FLANGE_DH(d=0.107),返回 **flange(fr3_link8 / attachment_site)** 位姿。
- **jacobian(q)**:几何雅可比 (6,7),行序 [v;w],p_ee 取 flange 平移。
- **gravity(q)**:模块级函数,懒加载 GravityTerm 单例;基于 **fr3_with_hand.xml**(含 hand)。
- **DH 约定**:改进 DH(Craig);末端 = flange。M1 不依赖 M5。

### 新增 bug 修复(本次)
- **euler_zyx_from_rotation 万向锁判据**:原来用错矩阵元素(`R[0,2]`),已改为 **`R[2,0]`**(ZYX 下 `R[2,0]=−sin(pitch)`)。**只影响加分项 `jacobian_analytic`,不影响主线**(FK/几何 jacobian/gravity 都不走这条)。已 push 到 `import/m1`。
- **forward_kinematics_all_links 缺实现 / 包导入失败**:`M1/__init__.py` re-export 了 `forward_kinematics_all_links`,但 `M1/kinematics.py` 未实现,导致包导入即 ImportError;已按 spec §1.4 签名补齐实现,并修正 `kinematics.py` 包内导入路径,`python -m pytest M1/tests -q` 通过。

### 验证结果

**(a) g(q) vs MuJoCo**(本地 fr3 环境,100 随机构型,带 hand 模型,qvel=0)
- g(q) vs `qfrc_bias[:7]`:inf-norm max 1.4e-14,远优于 spec 的 1e-3。
- 势能数值梯度 vs 解析 g(q):一致到 2e-8,符号/势能关系合理。

**(b) M1↔M5 FK + 几何雅可比闭环**(新增 tests 脚本,100 随机构型,关节限位从 `jnt_range` 读)
- FK vs `Simulator.get_ee_pose()`:位置 max **8.4e-16**,姿态 max **7.3e-8**(注:姿态用 `arccos((tr−1)/2)` 度量,小角度下被 sqrt 放大,实际旋转吻合到 1e-15)。
- 几何 jacobian vs `mujoco.mj_jacSite`:max **3.4e-15**。

### test_fk.py 的连带修正
原 test_fk 对标 body fr3_link7,语义不符。已改为加载 fr3_with_hand.xml、对标 site **attachment_site**(site_xpos / site_xmat)。

### 仓库状态
- `import/m1` 已合并进 `main`;已按 v2 规则整理目录(test_*.py 进 `M1/tests`,含本次 M1↔M5 验证脚本)。本次在 `main` 补齐 `forward_kinematics_all_links` 并修复包导入。
- 改动文件:kinematics.py / gravity_term.py / dh_params.py / test_fk.py(modified),extract_inertial_params.py / test_gravity.py / M1↔M5 验证脚本(new)。

---

## 4. M5 自审 —— 进展

- [x] **[已修] `simulator.py::get_gripper_width()`** 缓存:`__init__` 现已缓存 finger_joint1/2 的 qpos 地址,不再每次现查 `mj_name2id`。顺带把文件头 docstring 的 "INTERFACE_SPEC v0" 改成 v1。已在 main。
- [x] **[已复核] simulator reset / freejoint 地址处理**:`Simulator` 在 `__init__` 中按 `scene.BLOCK_JOINT_NAMES` 缓存每块积木 freejoint 的 `jnt_qposadr` / `jnt_dofadr`;`get_block_pose()` / `get_block_poses()` / `_set_block_pose()` 均走这些地址,未硬编码 qpos/qvel 偏移。`reset(randomize_blocks=True, seed=...)` 对 `BLOCK_INIT_POSITIONS` 的 xy 加 ±2cm 扰动,z 和单位四元数保持不变,再 `mj_forward`。
- [x] **[已复核] logger shape 锁定逻辑**:`Logger.log()` 要求传入字段集合与初始化 `fields` 完全一致;首次 log 锁定 shape,后续 shape 不一致抛 `ValueError`;`save()` 自动带 `t` / `dt`;空日志 `to_dataframe()` 保留 `t` 列。`M5/tests/test_logger.py` 已覆盖正常流程、字段缺失/多余、shape mismatch、copy safety、空 save / 空 dataframe 等。
- [x] **[已复核] utils `_so3_log` 边界**:`_so3_log()` 已改为基于 `mat_to_quat_wxyz` 的四元数 log,避免接近 π 时对角线分支恢复错轴;`M5/tests/test_utils.py` 已覆盖 near-π 轴符号、小角度极限和 `pose_error` 方向。

---

## 5. scene.py ↔ XML 常量核对结论(Claude 已核对)

对照 `M5/scene.py` 与 `assets/scene.xml` + `assets/fr3_with_hand.xml`,逐值核对:

| 常量(scene.py) | XML 实际值 | 结论 |
|---|---|---|
| `BLOCK_SIZE=0.05` | geom `size="0.025 0.025 0.025"`(半边长) | ✅ 一致 |
| `BLOCK_INIT_POSITIONS` | block_1/2/3 body `pos`=(0.45,-0.2,0.025)/(0.45,0,0.025)/(0.45,0.2,0.025) | ✅ 逐值一致 |
| `BLOCK_JOINT_NAMES` | freejoint `block_1_free/2_free/3_free` | ✅ 一致 |
| `TABLE_TOP_Z=0.0` | table body `pos z=-0.01` + geom 半厚 `0.01` → 上表面 z=0.0 | ✅ 推导正确 |
| `TABLE_CENTER_XY=[0.5,0]` | table body `pos=(0.5,0,-0.01)` | ✅ 一致 |
| `TABLE_HALF_EXTENTS=[0.6,0.4,0.01]` | geom `size="0.6 0.4 0.01"` | ✅ 一致 |
| `TOWER_BASE_XY=[0.55,0]` / `TOWER_BASE_Z=0.0` | target_marker body `pos=(0.55,0,0.025)`,塔底在桌面 z=0 | ✅ 一致 —— 图里 (0.55,0,?) 的问号 = 0,已确认 |
| `ARM_JOINT_NAMES` / `ARM_ACTUATOR_NAMES` | joint & motor actuator `fr3_joint1..7` | ✅ 一致 |
| 臂 actuator 是 **motor** 类型 | `<motor .../>` ×7,ctrlrange ±87(1-4)/±12(5-7) | ✅ 一致(主控接口是 `set_joint_torque`) |
| `GRIPPER_ACTUATOR_NAME="gripper"`,ctrl [0,255] | `<general name="gripper" ctrlrange="0 255"/>` | ✅ 一致 |
| `FLANGE_SITE_NAME="attachment_site"` | site `attachment_site pos="0 0 0.107"` 在 link7 下 | ✅ 名称一致,**数值已由 §6.1 闭环验证** |
| `TCP_SITE_NAME="tcp"` | site `tcp pos="0 0 0.1034"` 在 hand 下 | ✅ 一致 |
| `HOME_QPOS_ARM` | keyframe home `qpos[:7]="0 0 0 -1.57079 0 1.57079 -0.7853"` | ✅ 逐值一致 |
| `HOME_GRIPPER_WIDTH=0.08` | keyframe home finger `qpos[7:9]="0.04 0.04"` | ✅ 一致 |
| `T_FLANGE_TO_TCP_STATIC` | tcp site `pos="0 0 0.1034"`,hand 绕 z 转 -45° | ✅ 含 −45°,静态 vs 运行时 2.6e-8 |

**结论:scene.py 的所有坐标/名称常量与 XML 一致,可放心被其他模块引用。** flange↔TCP 静态常量与运行时 site 反算已闭环,姿态部分一致。

---

## 6. 隐患 / 交叉点 / M6 集成实现

1. **[✅ 已验证] flange site 数值 vs M1 FK 输出**
   M1 `forward_kinematics(q)` 与 `Simulator.get_ee_pose()` 对同一 q 已闭环验证:位置 max 8.4e-16、姿态吻合到 1e-15(度量见 §3b),远优于 plan_final 的 1e-6 验收标准。**M1↔M5 关键对接点已钉死。** 几何雅可比同样对标 `mj_jacSite` 通过(max 3.4e-15)。

2. **[✅ 已闭环] `T_FLANGE_TO_TCP_STATIC` 已含 hand 绕 z 的 −45° 旋转**
   XML 里 hand body `quat="0.9238795 0 0 -0.3826834"`(绕 z 转 −45°);tcp site 在 hand 下 `pos="0 0 0.1034"` 无额外旋转。
   - `scene.py` 已新增 `T_FLANGE_TO_TCP_STATIC`,并加入 `__all__`。
   - 静态版旋转部分为 Rz(−45°),平移 z=0.1034m;运行时版 `Simulator.get_T_flange_to_tcp()` 从 site 反算。
   - 实测静态版 vs 运行时版 max error **2.6e-8**,二者一致。
   - **结论**:TCP 姿态换算中静态版和运行时版可互换;若 XML 里 hand quat 或 tcp site pos 改了,两处需同步核对。

3. **[提醒] nq=30 ≠ nv=27**:积木 freejoint 在 qpos 占 7 维、qvel 占 6 维。simulator 已用 `jnt_qposadr`/`jnt_dofadr` 严格查地址,无硬编码偏移 —— 实现正确,审 M4/M6 直接读底层 qpos/qvel 时记得这个布局。

4. **[✅ 已集成] M6 当前三块竖直堆叠 pipeline**

   **入口与实验脚本**
   - `experiments/run_stacking.py` 是 baseline 批量入口:为三种控制器各建一个 `Simulator(SCENE_XML, render=..., realtime=...)`,按 `--randomize` 决定 `sim.reset(randomize_blocks=True, seed=...)` 或 `sim.reset_to_home()`,然后调用 `M6.pipeline.run_stacking_task(sim, controller, randomize=...)`。
   - 控制器装配沿用已调增益:`JointPDGravityController(Kp=JOINT_KP,Kd=JOINT_KD)`、`ComputedTorqueController(Kp=JOINT_KP,Kd=JOINT_KD)`、`CartesianImpedanceController(Kp_cart=CART_KP,Kd_cart=CART_KD)`。
   - `experiments/evaluate_stacking.py` 是随机化批量评测入口:默认每个控制器跑 20 次,每次 seed=`base_seed+i`,显式 `sim.reset(randomize_blocks=True, seed=seed)`,单次异常不会中断批量,CSV 字段为 `controller/run/seed/success/stack_offset_mm/stable_3s/duration/exception_type/exception`。
   - `experiments/plot_stacking_results.py` 是后处理绘图脚本:只读 CSV / NPZ,当前输出 `offset_boxplot.png` 和 `block_and_gripper.png`,不跑仿真。

   **任务状态机**
   - `run_stacking_task()` 没有显式 enum 状态机,而是用 `stage_index` 顺序推进。每块积木依次执行:
     `APPROACH -> GRASP(descend+hold) -> WELD_ATTACH -> LIFT -> MOVE -> PLACE(approach/final/settle) -> optional placement_refinement -> WELD_RELEASE -> RELEASE -> RETREAT`;三块完成后进入最终 `SETTLE` 并评测。
   - 关键时间参数在 `TaskConfig`:approach 1.5s、descend 1.2s、grasp hold 1.0s、lift 1.2s、move 1.5s、place approach 1.0s、final descent 1.2s、place settle 1.2s、release hold 0.8s、retreat up/away 各 1.2s、最终 settle 3.0s。
   - 夹爪时序:初始/approach/descend 开爪 `open_width=0.08`;grasp hold 到 place/refinement 保持 `grasp_width=0.045`;release 后再开爪。

   **目标点与轨迹**
   - 每块当前抓取中心来自 `sim.get_block_pose(k)[:3,3]`;目标堆叠中心来自 `scene.tower_block_center(k)`。
   - 抓取与放置姿态统一为 `_TCP_TOP_GRASP_R`;每个 TCP 目标通过 `_tcp_to_flange_pose(T_tcp, T_flange_to_tcp)` 转为 flange 目标,再由 `_solve_ik()` 调 `M2.inverse_kinematics(..., method="dls", joint_limits=(FRANKA_Q_MIN,FRANKA_Q_MAX))`。
   - `safe_transfer_z=0.19`:pickup_high / place_high 均抬到该高度;两段式软着陆为 `place_approach = target_center + [0,0,0.01]` 后再 final descent 到 `target_center`,最后原地 hold。
   - retreat 是直上再离开:`retreat_up_pos = [target_x,target_y,0.50]`,再到 `retreat_tcp=[0.35,-0.25,0.50]`。
   - `_make_phase_trajectory()` 按控制器类型分流:笛卡尔阻抗控制器用 `plan_cartesian_trajectory()` 生成 `pose/twist/acc`;关节 PD / 计算力矩控制器先用 IK 目标关节角,再用 `plan_joint_trajectory(..., method="quintic")` 生成 `q/dq/ddq`。
   - `_placement_refinement()` 仅对非 `CartesianImpedanceController` 触发:在 place settle 后读取真实 `sim.get_ee_pose()`,若 flange 位置误差 ≥1mm,最多 3 次用当前真实 `q_actual` 重新 IK 并做短关节轨迹修正。

   **抓取机制**
   - 当前抓取不再每步写积木 `qpos` / 清零 `qvel`;`assets/scene.xml` 预声明 `hand_block_1_weld` / `hand_block_2_weld` / `hand_block_3_weld`,初始 `active="false"`。
   - `_BlockAttachment` 在抓取 hold 后计算 block 相对 hand 的 `rel_pos` / `rel_quat`,写入 `sim.mj_model.eq_data[eq_id,3:10]`,再置 `sim.mj_data.eq_active[eq_id]=1` 并 `mujoco.mj_forward()`;release 时将对应 `eq_active` 置 0。MuJoCo 3.8.1 下 weld `eq_data` 布局实测为 `[anchor(3), relpos(3), relquat_wxyz(4), torquescale(1)]`。

   **日志与评测**
   - M6 logger 字段为 `q/dq/tau/ee_pose/tcp_pose/block_poses/gripper_width/stage_index`,另由 `Logger.save()` 自动保存 `t/dt`。当前不记录每步 target pose。
   - `_evaluate_stack()` 用最终 `sim.get_block_poses()` 计算每块相对 `tower_block_center(k)` 的 xy/z/tilt 误差;`stack_offset_mm` 是三块 xy 误差最大值 ×1000。
   - `stable_3s` 在最终 settle 开始后约 +1s/+2s/+3s 三个日志点检查三块均满足 xy<5mm、z<5mm、tilt<10deg;`success = stack_offset_mm < 5mm and stable_3s`。
   - 20 次随机化评测(`stacking_eval_runs20_20260530_215906.csv`)结果:三种控制器均 20/20 成功且 stable_3s=20/20;mean offset 约 `pd_gravity=2.08mm`、`computed_torque=2.82mm`、`cartesian_impedance=3.27mm`,全部低于 5mm 验收阈值。该排序是当前实现/参数/任务下的 offset 误差排序,不应泛化为所有任务的控制器优劣结论。

---

## 7. Spec 偏离记录(实际实现 vs spec)

> 格式:模块 / 不一致点 / 决定 / 原因。审 M2-4 时逐条往这里加。

- (M1) FK 末端定义:原返回 link7,spec 要 flange → **改代码**乘到 flange,无偏离。
- (M1) g(q) 模型:spec 1.3 未明确裸臂 vs 带 hand → 用 **fr3_with_hand.xml**;已在 spec 1.3 注明。
- (全局) 目录结构:v1 顶层 `tests/ examples/` → v2 收进 `M*/{tests,examples,docs,results}`,顶层只留跨模块 `experiments/ results/ docs/`。**仅文件位置 + 导入路径变,对外签名一字未改**;spec 已升 v2(第 9 节)。
- (M5) `scene.py` 原缺 spec 5.1 描述的 `T_FLANGE_TO_TCP_STATIC`(代码/文档不对齐) → **已新增常量 + 加入 `__all__`**;本次仅改 `scene.py`,无任何对外签名变化。
- (M5) `utils._so3_log` 接近 π 时原对角线分支会把负轴旋转(如 `[-1,0,0]`,θ=π-1e-6)误恢复为正轴 → **改代码**为基于 `mat_to_quat_wxyz` 的四元数 log;保持 `pose_error` 的 `log(R_target @ R_current.T)` 契约不变,无 spec 变更。
- (M5) `Logger.log` 字段集合校验 → **复核实现**已是 `kwargs` 键集合与 `fields` 完全相等,少字段/多字段均抛 `ValueError`;补充回归测试钉住行为,无 spec 变更。
- (M5) `Logger.__init__` 原未拒绝非字符串字段,可能构造出无法正常 `log(**kwargs)` 的实例 → **改代码**为非字符串字段抛 `ValueError`;签名仍为 `list[str]`,无 spec 变更。
- (M5) `Logger.to_dataframe` 空日志原返回无列空 DataFrame,与 spec 5.3 "总会带一列 `t`" 不一致 → **改代码**为空日志返回 0 行 `t` 列 DataFrame;无 spec 变更。
- (M3) 轨迹规划审核合并:
  - `BSplineJointTrajectory` 的 `ddq` 形状 bug 已修:此前在 `k<3` 分支曾误成 `(7,7)`,现恒为 `(7,)`。
  - `concatenate` / `ConcatenatedTrajectory` 已增加空列表校验与返回 key 集合一致性校验;混拼关节空间 / 笛卡尔空间会抛 `ValueError`。
  - 加分项新增 `plan_stacking_cartesian_trajectory`、`BSplineJointTrajectory`,以及 `plan_joint_trajectory` 的 `waypoints` / `waypoint_times`;均为向后兼容新增,已触发 SPEC v3。
  - `说明.txt` / `trajectory.py` docstring 里仍有 "`k=5`" 相关措辞,与实现默认 `k=3`、内部限制 `min(k, len(times)-1)` 不完全一致;这是 M3 文档/注释遗留项,不影响接口和运行结果。
- (M2) 零空间接口位置:spec 第 2 节原挂在 `M2/ik.py`,实际 `inverse_kinematics_with_nullspace` 定义在 `M2/null_space.py` → **改 spec**在 §2.2 注明实现位置;`M2/__init__.py` 已 re-export,可 `from M2 import inverse_kinematics_with_nullspace`。原因:对齐 M2 最终实现,不改变调用签名。
- (M2) `inverse_kinematics` 扩展参数:实际实现比 spec §2.1 多 keyword-only 参数 `strict` / `joint_limits` / `damping` / `rcond` / `step_scale` / `position_only` → **改 spec**在 §2.1 说明这些可选参数;原位置参数与 `(q, info)` 返回保持不变。原因:均有默认值,属于向后兼容扩展。
- (M4) 控制器审核合并:
  - `verify_mujoco.py` 加载模型:原加载不存在的裸臂 `M1/franka_fr3/fr3.xml` → **改代码**为 `assets/fr3_with_hand.xml`;原因:与 M1 含 hand 的 `gravity(q)` 自洽(SPEC 1.3),避免 M/C/g 来自不同动力学模型。
  - `CartesianImpedanceController` 的 MuJoCo context 守卫:原逻辑会在只传 `mj_model` 或只传 `mj_data` 时进入动力学项 → **改代码**为 `mj_model is not None and mj_data is not None`;原因:只有 model/data 成对存在时才能安全计算 `C(q,dq)@dq`,半个 context 时应退回纯重力 + 阻抗项。
  - `pose_error` 归口:原 M4 本地重复实现 → **改代码**为从 `M5.utils` 导入;`M4.__init__.py` re-export 的 `pose_error` 也是 M5 版本。原因:避免 IK / 控制器姿态误差定义分叉。
  - 包级 re-export 与标量增益:spec 原未写 `M4.__init__.py` re-export `mass_matrix` / `coriolis_times_dq` / `pose_error`,也未写增益可传标量 → **改 spec**在 v5 注明。原因:实际实现已支持,均为向后兼容扩展,核心签名不变。
- (M6) `run_stacking_task` 返回 dict:spec §6.1 只列 `success` / `stack_offset_mm` / `stable_3s` / `duration` / `logger` → **实际实现向后兼容新增** `ik_converged` / `ik_failures`;原因:集成阶段需要暴露 IK 收敛诊断,不改变位置参数和原有返回键。
- (M6) 抓取实现:当前 pipeline 的抓取抽象仍为“抓取后积木刚性跟随 hand,松手后交回物理仿真”,但底层已从每步直接写 freejoint `qpos/qvel` 改为 MuJoCo weld equality。`assets/scene.xml` 预声明 3 条 inactive weld,运行时通过 `mj_data.eq_active` 启停,并在 attach 时写 `mj_model.eq_data` 的当前相对位姿;无 `run_stacking_task` 对外签名变化。
- (experiments) 新增 `evaluate_stacking.py` / `plot_stacking_results.py`:均为顶层实验/后处理脚本,不改变 M1-M6 模块接口。`evaluate_stacking.py` 强制随机化积木初始 xy 并记录 seed,避免 MuJoCo 确定性导致 N 次结果完全相同;`plot_stacking_results.py` 只读 CSV / NPZ 出图。

---

## 8. 确认问题清单

- [x] §6.1:M1 FK 输出的 flange 与 `sim.get_ee_pose()` 在 1e-6 内对齐 —— **已验证通过**(几何雅可比也一并验证)。
- [x] §6.2:`T_FLANGE_TO_TCP_STATIC` 已含 −45° 并与运行时版一致 —— **已验证通过**(max error 2.6e-8)。
- [x] M1 何时合 main —— **已完成**:M1 已合并进 `main`,本次补齐 `forward_kinematics_all_links` 后 `M1/tests` 通过。
- [x] M3 的 `{tests,examples,docs,results}` 子目录脚手架 —— **已建**。
- [x] M2 的 `{tests,examples,docs,results}` 子目录脚手架 —— **已建好**:`M2/tests/test_ik.py`、`M2/examples/`、`M2/docs/`、`M2/results/` 均已在 main。
- [x] M4 的 `{tests,examples,docs,results}` 子目录脚手架 —— **已由 main 建好**。
- [x] M4 已新增 `M4/tests/test_controllers.py`:含 computed-torque 自洽 assert;对 MuJoCo RNE 对照显式补 `model.dof_armature[:7] * ddq`;`atol=5e-4`。
- [x] M6 baseline 三块竖直堆叠 —— **已完成**:pipeline / weld 抓取 / 批量评测 / 绘图后处理均已在 main;后续扩展(pyramid、多块等)应作为新增任务,优先避免破坏 baseline。
