# FR3 项目接口规范 v5

本文档定义模块间的所有公共接口。**只要按这个签名写,任何模块内部实现都可以自由替换**。

---

## v4 → v5 变更摘要

**本次由 M4(M4 控制器模块)审核合并触发。所有变更均为控制器契约澄清 / 向后兼容扩展,未改动任何已冻结的核心签名。**

- 🔄 **M4 `pose_error` 归口(第 4 节)**:`M4.controllers` 现从 `M5.utils` 导入 `pose_error`;审核中移除了 M4 本地重复实现。`M4.__init__.py` re-export 的 `pose_error` 即 M5 那份。
- ➕ **M4 包级导出(第 4.3 节)**:`M4.__init__.py` 包级 re-export `mass_matrix` / `coriolis_times_dq` / `pose_error`,可 `from M4 import ...`。
- ➕ **M4 增益输入向后兼容(第 4.2 节)**:三个控制器的 `Kp` / `Kd` 等增益参数除原 spec 写的向量 `(7,)` / 矩阵 `(7,7)`、笛卡尔 `(6,)` / `(6,6)` 外,实际还接受标量,并自动扩成对应单位阵的倍数。
- ✅ **核心签名不变**:控制器类名、`compute(...)` 签名、动力学 helper 签名与返回 shape 均未改变;上述全是 M4 合并后的契约澄清或向后兼容补充。

---

## v3 → v4 变更摘要

**本次由 M2(xy 逆运动学模块)审核合并触发。所有变更均为实际实现位置/可选参数的"契约澄清",未改动任何已冻结的核心签名。**

- ➕ **M2 IK 向后兼容扩展(第 2.1 节)**:`inverse_kinematics` 实际实现新增 keyword-only 可选参数 `strict` / `joint_limits` / `damping` / `rcond` / `step_scale` / `position_only`,均有默认值,不改变原位置参数与返回 `(q, info)`。
- 🔄 **M2 零空间接口位置(第 2.2 节)**:`inverse_kinematics_with_nullspace` 的实际定义在 `M2/null_space.py`;`M2/__init__.py` 已 re-export,可从 `M2` 包导入。
- ✅ **核心签名不变**:第 2.1 原公共签名的原有位置参数与返回结构、2.2 原签名一字未改;上述全是 M2 合并后的实现位置说明或向后兼容补充。

---

## v2 → v3 变更摘要

**本次由 M3(M3 轨迹模块)审核合并触发。所有变更均为加分项引入的"新增/契约澄清",未改动任何已冻结的核心签名。**

- ➕ **M3 加分项接口(第 3 节)**:`plan_joint_trajectory` 的 `method` 新增 `"bspline"`,并新增仅供 `"bspline"` 使用的可选参数 `waypoints=None` / `waypoint_times=None`;公开 `BSplineJointTrajectory(...)`;公开 `plan_stacking_cartesian_trajectory(...)`。
- 🔄 **M3 拼接契约澄清(第 3.4 节)**:`concatenate` / `ConcatenatedTrajectory` 强制所有段返回 dict 的 key 集合一致;空列表同样抛 `ValueError`。这是对原"类型一致"要求的强制实现。
- ✅ **核心签名不变**:第 3.1–3.4 的原公共签名(`Trajectory.__call__`、`plan_cartesian_trajectory`、`concatenate` 位置参数等)一字未改;上述全是向后兼容新增。

---

## v1 → v2 变更摘要

**本次仅为结构性调整,对外接口签名(第 0–7 节)一字未改。** "搬家 + 导入风格定稿",不动契约。

- 🔄 **目录结构(第 9 节)**:各模块的 `test_*.py` / 示例 / 文档 / 输出统一收进对应 `M*/{tests,examples,docs,results}` 子目录,不再用顶层 `tests/`、`examples/`。**最终集成实验脚本(`experiments/run_stacking.py`)、最终实验数据(`results/`)、最终报告/总结(`docs/`)保留在顶层**(整个项目的总入口与交付物,不归属单个模块)。
- 🔄 **导入风格定稿**:统一 `from M5.simulator import Simulator` 风格。main 上已把 `test_logger.py` → `M5/tests`、`demo_simulator.py` / `hello_arm.py` → `M5/examples`,并改为该风格,装 pytest+pandas 验证通过。M1 分支已同样整理。
- ✅ **接口契约不变**:第 0 节全局约定、第 1–7 节所有函数/类签名与 v1 完全一致。模块代码挪位置只影响 `import` 路径(本就已是 `from M*.xxx import`),不影响任何调用方。

---

## v0 → v1 变更摘要

本次变更基于 M5 实际实现 + 第一次会议的讨论结果。

**已锁定的决策**(原本 v0 第 9 节"会议要敲定的事"全部敲定):

- ✅ 位姿一律用 4×4 齐次矩阵(0.3 节)
- ✅ 四元数 `(w,x,y,z)`(0.4 节)
- ✅ 关节角 shape `(7,)`(0.2 节)
- ✅ 雅可比行顺序 `[v; w]`(0.6 节)
- ✅ 轨迹用 callable 不用离散序列(3.1 节)
- ✅ 末端 = flange,夹爪 TCP 用偏移叠加(1.1 节)
- ✅ `g(q)` 用 M1 自写的,`M/C` 用 MuJoCo API(4.3 节)—— M4 已按此分工实现完毕

**结构性变更**:

- 🔄 **目录结构**:`src/` 单一目录 → `M1/ M2/ ... M6/` 大写并列结构,import 风格统一为 `from M5.simulator import Simulator`(第 8 节)
- 🔄 **第 5 节 M5 整体重写**:常量按实际 XML 值填入;`Simulator` 类签名以 `M5/simulator.py` 实际实现为准(新增 `get_tcp_pose`、`get_T_flange_to_tcp`、`get_gripper_width`、`get_block_pose(k)`、`get_time`、`dt` 属性、`reset_to_home`、`is_viewer_running`、`realtime` 构造参数、context manager 支持);`set_joint_position_target` 新增 Kp/Kd 可选参数,定位为"简化版位置控制"
- 🔄 **5.1 节常量**:`T_FLANGE_TO_TCP` 改为**运行时从 MuJoCo site 读取**(`Simulator.get_T_flange_to_tcp()`);同时 `scene.py` 提供静态常量 `T_FLANGE_TO_TCP_STATIC` 给纯运动学模块用
- 🔄 **5.3 节 Logger**:按 `M5/logger.py` 实际实现重写(字段白名单 + shape 锁定 + np.savez_compressed + to_dataframe)
- 🔄 **第 7 节 utils**:新增 `quat_wxyz_to_mat` / `mat_to_quat_wxyz`;明确 `coriolis_times_dq` 和 `mass_matrix` 由 M4 的 `controllers.py` 提供,不在 utils 里重复实现

**新增内容**:

- ➕ **新增第 8 节 "XML / 模型决策"**:把 actuator 类型、关节顺序、DOF 计数、末端 site 名称等关键参数集中写明,免得 M4 集成时疑惑(原第 8 节"目录结构"顺延为第 9 节)

---

## 0. 全局约定(所有模块必须遵守)

### 0.1 数值与单位

| 项目 | 约定 |
|---|---|
| 数值库 | NumPy `np.ndarray`,`dtype=np.float64` |
| 关节角单位 | **弧度**(radian),不用角度 |
| 长度单位 | **米**(meter) |
| 时间单位 | **秒**(second) |
| 力矩单位 | **牛·米**(N·m) |
| 力单位 | **牛**(N) |

### 0.2 关节顺序 ✅ 已锁定

FR3 有 7 个关节,**按 MuJoCo 模型中的关节顺序**(`fr3_joint1` 到 `fr3_joint7`)。
所有 `q`、`dq`、`ddq`、`tau` 都是 shape `(7,)` 的一维数组,**不是 (7,1) 列向量**。

```python
q = np.array([q1, q2, q3, q4, q5, q6, q7])  # shape (7,), dtype float64
```

### 0.3 位姿表示(关键!)✅ 已锁定

**标准位姿** = `4×4` 齐次变换矩阵 `T ∈ SE(3)`,`np.ndarray` shape `(4, 4)`,`dtype=np.float64`。

```
T = [ R(3x3)  p(3x1) ]
    [ 0  0 0   1     ]
```

模块之间传递位姿一律用 `T`。
内部如果想用 `(position, quaternion)` 元组方便计算,自己转,**不要让 4×4 矩阵从公共接口里消失**。

工具函数(由 `M5/utils.py` 提供):

```python
def mat_to_posquat(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """4x4 齐次矩阵 -> (pos[3], quat[4])"""

def posquat_to_mat(pos: np.ndarray, quat: np.ndarray) -> np.ndarray:
    """(pos[3], quat[4]) -> 4x4 齐次矩阵"""
```

### 0.4 四元数约定 ✅ 已锁定

**`(w, x, y, z)` 顺序**,与 MuJoCo 一致。

⚠️ SciPy `scipy.spatial.transform.Rotation` 默认是 `(x, y, z, w)`,**用之前必须转换**。
工具函数也由 `M5/utils.py` 提供,统一调用:

```python
def quat_wxyz_to_xyzw(q: np.ndarray) -> np.ndarray: ...
def quat_xyzw_to_wxyz(q: np.ndarray) -> np.ndarray: ...
```

### 0.5 坐标系基准

所有笛卡尔位姿 / 速度 / 力 **默认在 world frame 表达**,与 MuJoCo 默认行为一致。
如果某个函数用的是 base frame(FR3 底座),必须在 docstring 里**明确写出**。

### 0.6 雅可比格式 ✅ 已锁定

几何雅可比 `J(q) ∈ ℝ^(6×7)`,`np.ndarray` shape `(6, 7)`。

**行顺序:线速度在上,角速度在下**:
```
J = [ Jv(3x7) ]   # 末端线速度对关节角速度的映射
    [ Jw(3x7) ]   # 末端角速度对关节角速度的映射

末端 twist = J @ dq, 其中 twist = [vx, vy, vz, wx, wy, wz]
```

⚠️ MuJoCo `mj_jac` 给的是 `jacp`(3×7) 和 `jacr`(3×7) 分开的,**拼接顺序记得对**。

### 0.7 命名风格

- 模块文件名 lowercase 单词:`kinematics.py`、`ik.py`、`trajectory.py`、`controllers.py`、`scene.py`、`simulator.py`、`pipeline.py`
- 函数名 snake_case
- 类名 CamelCase
- 常量 UPPER_SNAKE

### 0.8 异常约定

每个模块在出错时抛具体异常,不要静默返回 None。常见:

- 输入 shape / dtype 不对 → `ValueError`
- 数值求解不收敛 → 自定义异常(如 `IKConvergenceError`),并附带最后一次迭代的状态便于调试

---

## 1. M1 · 运动学模块(`M1/kinematics.py`)

### 1.1 正运动学 ✅ 已锁定(末端 = flange)

```python
def forward_kinematics(q: np.ndarray) -> np.ndarray:
    """
    计算 FR3 末端(flange 坐标系)在 world frame 下的位姿。

    Args:
        q: 关节角 shape (7,), float64, 单位 rad

    Returns:
        T: 4x4 齐次变换矩阵, world frame -> flange frame
    """
```

**说明**:"末端"统一指 FR3 的 `fr3_link8` / flange,**不是夹爪尖端**。

- M5 的 `Simulator.get_ee_pose()` 返回的就是 `attachment_site`,等价于 flange
- 要算夹爪 TCP,有两种途径:
  - 运行时(在 sim 里):`Simulator.get_tcp_pose()`,或者 `Simulator.get_T_flange_to_tcp()` 拿到偏移自己叠加
  - 纯运动学(不开 sim):`scene.T_FLANGE_TO_TCP_STATIC` 是静态常量,数值与 XML 一致(见 5.1 节)

### 1.2 几何雅可比

```python
def jacobian(q: np.ndarray) -> np.ndarray:
    """
    计算 FR3 末端(flange)的几何雅可比,world frame 表达。

    Args:
        q: 关节角 shape (7,)

    Returns:
        J: shape (6, 7), 行顺序 [vx, vy, vz, wx, wy, wz]
    """
```

### 1.3 重力项

```python
def gravity(q: np.ndarray) -> np.ndarray:
    """
    计算 FR3 在当前关节角下的关节空间重力力矩。

    Args:
        q: 关节角 shape (7,)

    Returns:
        g: shape (7,), 单位 N·m
    """
```

**说明**:
- 重力方向假定为 world frame 的 -z,大小 9.81 m/s²。
- **模型选择**:g(q) 基于 **`fr3_with_hand.xml`**(含 Franka Hand)计算,即重力项**包含 hand 的质量贡献**,但**不含积木**(积木不属于机器人本体)。理由:实际堆积木任务中夹爪始终挂在臂上,M4 的 PD+重力补偿 / 计算力矩控制必须补偿 hand 的重量,否则会出现稳态下垂。
- **实现方式**:遍历模型中所有有质量的 body,用其质心线速度雅可比的前 7 列(对应 7 个臂关节)按 g(q) = -Σ mⱼ·(J_vⱼ)ᵀ·g_vec 求和。
- **验证基准**:在 q̇=0 下,g(q) 应与同一 `fr3_with_hand.xml` 模型的 MuJoCo `qfrc_bias[:7]`(等价于 `mj_rne` 在零加速度下的结果)对齐,100 随机构型 inf-norm 误差 < 1e-3 N·m(实测可达 1e-14 量级)。
- ⚠️ **M4 注意**:M4 调用 `M1.kinematics.gravity(q)` 得到的 g(q) 已含 hand。因此 M4 在用 MuJoCo `mj_fullM` / `mj_rne` 取 M(q)、C(q,q̇)q̇ 时,也必须基于**同一个 `fr3_with_hand.xml` 模型**,三项才在同一动力学模型下自洽。

### 1.4 (可选)中间连杆位姿

为了 M4 / 调试方便,可以额外提供:

```python
def forward_kinematics_all_links(q: np.ndarray) -> list[np.ndarray]:
    """返回 link1 ~ link7 + flange 共 8 个 4x4 矩阵"""
```

---

## 2. M2 · 逆运动学模块(`M2/ik.py`)· xy

### 2.1 主接口

```python
def inverse_kinematics(
    target_pose: np.ndarray,
    q_init: np.ndarray,
    method: str = "dls",
    max_iter: int = 200,
    tol_pos: float = 1e-4,
    tol_rot: float = 1e-3,
) -> tuple[np.ndarray, dict]:
    """
    求解 FR3 的逆运动学。

    Args:
        target_pose: 目标末端(flange)位姿, 4x4 齐次矩阵, world frame
        q_init: 迭代初值, shape (7,)
        method: "pinv" (Jacobian Pseudoinverse) 或 "dls" (Damped Least Squares)
        max_iter: 最大迭代次数
        tol_pos: 位置收敛阈值, 单位 m
        tol_rot: 姿态收敛阈值, 单位 rad

    Returns:
        q: shape (7,), 求得的关节角
        info: dict, 包含:
            - "converged": bool
            - "iters": int
            - "pos_err": float, 最终位置误差
            - "rot_err": float, 最终姿态误差
            - "time": float, 求解耗时(秒)

    Raises:
        IKConvergenceError: 当 method 收敛失败且调用者要求严格模式时
    """
```

**说明**:
- `target_pose` 是 **flange** 的位姿,不是 TCP。M6 调用时自己把 TCP 目标换算到 flange。
- 不收敛时**不抛异常**,在 `info["converged"]` 里报 False,让调用者决定怎么处理。
- 实际实现额外支持 keyword-only 可选参数(均有默认值,不改变上述位置参数与返回值):`strict=False` 表示不收敛时是否抛 `IKConvergenceError`;`joint_limits=None` 表示是否对每步迭代后的关节角做 `np.clip` 限幅;`damping=0.05` 是 DLS 正则阻尼 λ;`rcond=1e-4` 是 `method="pinv"` 时 `np.linalg.lstsq` 的截断阈值;`step_scale=0.55` 缩放每步关节增量;`position_only=False` 表示是否只使用位置误差和雅可比前三行求解。
- 内部依赖 `M1.kinematics.forward_kinematics` 和 `M1.kinematics.jacobian`。

### 2.2 (加分项)零空间投影

```python
def inverse_kinematics_with_nullspace(
    target_pose: np.ndarray,
    q_init: np.ndarray,
    q_preferred: np.ndarray,
    nullspace_gain: float = 0.1,
    **kwargs,
) -> tuple[np.ndarray, dict]:
    """在零空间里把 q 拉向 q_preferred(常用:中间位形)"""
```

**实现位置**:`inverse_kinematics_with_nullspace` 定义在 `M2/null_space.py`;`M2/__init__.py` 已 re-export,也可 `from M2 import inverse_kinematics_with_nullspace`。

---

## 3. M3 · 轨迹规划模块(`M3/trajectory.py`)

### 3.1 关键设计:轨迹是 callable 对象 ✅ 已锁定

轨迹**不是离散点序列**,而是一个可在任意 `t` 查询的对象。这样控制器在每个仿真步直接查询期望状态,采样率由控制器决定。

```python
class Trajectory:
    """轨迹基类。所有规划函数都返回这个类的实例。"""

    duration: float  # 轨迹总时长(秒)

    def __call__(self, t: float) -> dict:
        """
        查询 t 时刻的期望状态。t 会被 clip 到 [0, duration]。

        Returns: 一个 dict,具体字段取决于轨迹类型:
            关节空间轨迹返回:
                {"q": (7,), "dq": (7,), "ddq": (7,)}
            笛卡尔空间轨迹返回:
                {"pose": (4,4), "twist": (6,), "acc": (6,)}
            twist 和 acc 行顺序与雅可比一致: [v, w]
        """
```

### 3.2 关节空间规划

```python
def plan_joint_trajectory(
    q_start: np.ndarray,
    q_end: np.ndarray,
    duration: float,
    method: str = "quintic",  # "quintic" / "lspb" / "bspline"
    dq_start: np.ndarray | None = None,  # 默认 0
    dq_end: np.ndarray | None = None,    # 默认 0
    waypoints: np.ndarray | None = None,        # 加分项:仅 bspline 使用
    waypoint_times: np.ndarray | None = None,   # 加分项:仅 bspline 使用;默认均匀分布
) -> Trajectory:
    """
    关节空间规划。返回的 Trajectory 的 __call__ 给出 {"q", "dq", "ddq"}。
    """
```

**加分项(v3 新增)**:`method="bspline"` 时使用 `waypoints` / `waypoint_times` 生成关节空间 B 样条轨迹,支持中间路径点。该路径保持向后兼容:不影响原 `"quintic"` / `"lspb"` 调用。

```python
class BSplineJointTrajectory(Trajectory):
    """
    关节空间 B 样条轨迹,支持中间路径点。

    Args:
        waypoints: shape (N, 7),按时间顺序排列的关节空间路径点
        times: shape (N,),每个路径点对应的时间
        k: B 样条阶数,默认 3
    """

    def __init__(self, waypoints, times, k=3):
        ...
```

`k` **不经 `plan_joint_trajectory` 对外暴露**。走 `method="bspline"` 时使用 `BSplineJointTrajectory` 默认值,且内部会限制为 `min(k, len(times) - 1)`。

### 3.3 笛卡尔空间规划

```python
def plan_cartesian_trajectory(
    pose_start: np.ndarray,  # 4x4
    pose_end: np.ndarray,    # 4x4
    duration: float,
    method: str = "linear_slerp",  # 位置线性 + 姿态 SLERP
) -> Trajectory:
    """
    笛卡尔空间规划。返回的 Trajectory 的 __call__ 给出 {"pose", "twist", "acc"}。
    twist 和 acc 在 world frame, 行顺序 [v(3), w(3)]。
    """
```

### 3.4 多段轨迹拼接

为了堆积木的 "approach 慢 → transfer 快 → place 慢" 三段策略:

```python
def concatenate(trajectories: list[Trajectory]) -> Trajectory:
    """
    把多段轨迹按时间顺序拼接成一条。
    要求所有 Trajectory 类型一致(全关节空间 / 全笛卡尔)。
    v3 强制实现:所有段返回 dict 的 key 集合必须相同;空列表也会抛 ValueError。
    """
```

这里的"类型一致"按 `Trajectory.__call__(0.0)` 返回 dict 的 key 集合判定:

- 关节空间段应统一返回 `{"q", "dq", "ddq"}`;
- 笛卡尔空间段应统一返回 `{"pose", "twist", "acc"}`;
- 混拼关节空间 / 笛卡尔空间,或传入空列表,均抛 `ValueError`。

### 3.5 (加分项)堆积木三段式笛卡尔轨迹

```python
def plan_stacking_cartesian_trajectory(
    pose_start: np.ndarray,
    pose_end: np.ndarray,
    total_duration: float,
) -> Trajectory:
    """
    堆积木三段式轨迹:
    1. 抬起 25%
    2. 平移 50%
    3. 下落 25%

    中间抬升高度固定为 0.10 m。
    """
```

**v3 兼容性声明**:3.1–3.4 的原公共签名(`Trajectory.__call__`、`plan_cartesian_trajectory`、`concatenate` 位置参数等)一字未改。以上内容均为 M3 加分项引入的向后兼容新增或对原契约的澄清。

---

## 4. M4 · 控制器模块(`M4/controllers.py`)

### 4.1 控制器基类

```python
class Controller:
    """控制器基类。每个仿真步调用一次 compute()。"""

    def compute(
        self,
        q: np.ndarray,       # (7,) 当前关节角
        dq: np.ndarray,      # (7,) 当前关节速度
        target: dict,        # 来自 Trajectory.__call__(t) 的输出
        t: float,            # 当前仿真时间
        mj_model=None,       # 可选, MuJoCo model(用于查 M, C)
        mj_data=None,        # 可选, MuJoCo data
    ) -> np.ndarray:
        """
        Returns: tau, shape (7,), 单位 N·m
        """
        raise NotImplementedError
```

**关于 `target` 的内容**:
- 关节空间控制器期望 `target` 含 `"q"`, `"dq"`, `"ddq"`
- 笛卡尔阻抗期望 `target` 含 `"pose"`, `"twist"`, `"acc"`

只要 `Trajectory` 输出和 `Controller` 期望对上,**轨迹和控制器可以自由组合**。

### 4.2 具体控制器(类形式,方便存增益)

```python
class JointPDGravityController(Controller):
    def __init__(self, Kp: np.ndarray, Kd: np.ndarray):
        """Kp, Kd: shape (7,) 或 (7,7)"""

class ComputedTorqueController(Controller):
    def __init__(self, Kp: np.ndarray, Kd: np.ndarray):
        ...

class CartesianImpedanceController(Controller):
    def __init__(
        self,
        Kp_cart: np.ndarray,  # (6,) 或 (6,6), 顺序 [v, w]
        Kd_cart: np.ndarray,
        Kp_null: np.ndarray | None = None,  # 关节空间零空间刚度, 可选
        q_nullspace_ref: np.ndarray | None = None,
    ):
        ...
```

**增益输入(v5 澄清)**:
- `JointPDGravityController` / `ComputedTorqueController` 的 `Kp`、`Kd` 可传标量、shape `(7,)` 或 shape `(7,7)`。
- `CartesianImpedanceController` 的 `Kp_cart`、`Kd_cart` 可传标量、shape `(6,)` 或 shape `(6,6)`;`Kp_null` 若提供,可传标量、shape `(7,)` 或 shape `(7,7)`。
- 标量会自动扩成 `scalar * I`;向量会转成对角阵;矩阵保持原矩阵语义。该扩展不影响原有向量 / 矩阵调用。

### 4.3 动力学项的获取约定 ✅ 已锁定(写进报告)

- `g(q)`:调用 `M1.kinematics.gravity(q)`(M1 自推,基于 `fr3_with_hand.xml`,含 hand 质量、不含积木),不调 MuJoCo
- `M(q)`:调用 MuJoCo `mj_fullM`,封装在 `M4.controllers.mass_matrix(mj_model, mj_data, q, dq)`
- `C(q, dq) @ dq`:用 `mj_rne` 在 `ddq=0` 下减去 `g` 得到,封装在 `M4.controllers.coriolis_times_dq(mj_model, mj_data, q, dq)`

> **当前状态**:M4 已审核合并进 main;`controllers.py` 已按此分工实现完毕,三种控制器均可调用。

**公共导出与 `pose_error` 归口(v5 澄清)**:
- `mass_matrix(mj_model, mj_data, q, dq)` 和 `coriolis_times_dq(mj_model, mj_data, q, dq)` 仍由 `M4.controllers` 提供。
- `M4.__init__.py` 已包级 re-export `mass_matrix`、`coriolis_times_dq`、`pose_error`,可 `from M4 import mass_matrix, coriolis_times_dq, pose_error`。
- `pose_error` 由 `M5.utils` 维护;M4 只从 `M5.utils` 导入并 re-export,不再保留本地重复实现。

---

## 5. M5 · 仿真环境模块(`M5/scene.py`, `M5/simulator.py`, `M5/logger.py`)

### 5.1 场景常量(`M5/scene.py`)

> **所有人引用这里的常量,不要在自己代码里 hardcode 坐标!**
> 数值与 `assets/scene.xml`(包含的 `fr3_with_hand.xml`)保持一致。改一处必须改另一处。

```python
# === 积木相关 ===
BLOCK_SIZE: float = 0.05            # 立方体边长 5cm
N_BLOCKS: int = 3
BLOCK_NAMES: list[str] = ["block_1", "block_2", "block_3"]
BLOCK_JOINT_NAMES: list[str] = ["block_1_free", "block_2_free", "block_3_free"]

# === 桌面 ===
# XML 里 table body pos=(0.5, 0, -0.01), table_top geom 半厚 0.01
# 所以桌面上表面在世界系 z = 0.0
TABLE_TOP_Z: float = 0.0
TABLE_CENTER_XY: np.ndarray = np.array([0.5, 0.0])
TABLE_HALF_EXTENTS: np.ndarray = np.array([0.6, 0.4, 0.01])   # 1.2m × 0.8m × 0.02m

# === 积木初始位置(world frame, 积木几何中心) ===
# z = TABLE_TOP_Z + BLOCK_SIZE/2 = 0.025
BLOCK_INIT_POSITIONS: np.ndarray = np.array([
    [0.45, -0.2, 0.025],   # block_1 (red)
    [0.45,  0.0, 0.025],   # block_2 (green)
    [0.45,  0.2, 0.025],   # block_3 (blue)
])

# === 目标塔位置(塔底面中心) ===
TOWER_BASE_XY: np.ndarray = np.array([0.55, 0.0])
TOWER_BASE_Z: float = TABLE_TOP_Z   # 塔底 = 桌面

def tower_block_center(k: int) -> np.ndarray:
    """目标塔里第 k 块积木(0-indexed, 0 = 底)的中心世界坐标。"""
    return np.array([
        TOWER_BASE_XY[0],
        TOWER_BASE_XY[1],
        TOWER_BASE_Z + (k + 0.5) * BLOCK_SIZE,
    ])

# === 机器人结构 ===
N_ARM_JOINTS: int = 7
N_GRIPPER_JOINTS: int = 2           # finger_joint1, finger_joint2(tendon 联动)
N_ARM_ACTUATORS: int = 7
N_GRIPPER_ACTUATORS: int = 1
ARM_JOINT_NAMES: list[str] = [f"fr3_joint{i+1}" for i in range(7)]
ARM_ACTUATOR_NAMES: list[str] = [f"fr3_joint{i+1}" for i in range(7)]
GRIPPER_ACTUATOR_NAME: str = "gripper"

# 末端站点
FLANGE_SITE_NAME: str = "attachment_site"
TCP_SITE_NAME: str = "tcp"

# === 夹爪量程 ===
GRIPPER_WIDTH_MAX: float = 0.08     # m
GRIPPER_WIDTH_MIN: float = 0.0
GRIPPER_CTRL_MAX: float = 255.0     # XML 里 ctrlrange="0 255"
GRIPPER_CTRL_MIN: float = 0.0

# === home 位形(与 fr3_with_hand.xml keyframe "home" 一致) ===
HOME_QPOS_ARM: np.ndarray = np.array(
    [0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853]
)
HOME_GRIPPER_WIDTH: float = 0.08

# === flange → TCP 静态变换 ===
# flange -> TCP 的静态变换, 供不启动 MuJoCo 的纯运动学场景使用。
# 旋转部分来自 XML hand body quat="0.9238795 0 0 -0.3826834",
# 即 hand 绕 z 轴 -45°; tcp site 在 hand 下无额外旋转。
# 平移 z=0.1034 来自 XML 中 tcp site pos="0 0 0.1034"。
# 运行时版本见 Simulator.get_T_flange_to_tcp(), 它从 site 反算, 二者应一致。
# 若 XML 里 hand quat 或 tcp site pos 改了,这里也要同步改。
T_FLANGE_TO_TCP_STATIC: np.ndarray = np.array([
    [ 0.70710678,  0.70710678, 0.0, 0.0   ],
    [-0.70710678,  0.70710678, 0.0, 0.0   ],
    [ 0.0,         0.0,        1.0, 0.1034],
    [ 0.0,         0.0,        0.0, 1.0   ],
], dtype=np.float64)
```

**两种获取 `T_flange_to_tcp` 的途径**(按调用场景挑):

| 场景 | 用哪个 | 理由 |
|---|---|---|
| 在 Simulator 里(M6 pipeline 等) | `sim.get_T_flange_to_tcp()` | 永远和 MuJoCo 当前 site 一致,XML 改了不用改代码 |
| 纯运动学测试(M1/M2 单元测试等) | `scene.T_FLANGE_TO_TCP_STATIC` | 不需要起 MuJoCo,import 零开销;已含 −45° 旋转,与运行时版一致 |

> ✅ **已闭环(见 status §6.2)**:`T_FLANGE_TO_TCP_STATIC` 已含 XML hand body 绕 z 的 −45° 旋转(`quat="0.9238795 0 0 -0.3826834"`),与运行时版 `Simulator.get_T_flange_to_tcp()` 一致(实测 max error 2.6e-8)。TCP 姿态换算中静态版和运行时版皆可用;若 XML 里 hand quat 或 tcp site pos 改了,两处需同步核对。

### 5.2 Simulator 类(`M5/simulator.py`)

```python
class Simulator:
    """对 MuJoCo 的薄封装。M2/M3/M4/M6 都通过这个类访问仿真。"""

    def __init__(
        self,
        mjcf_path: str | Path,
        render: bool = False,
        realtime: bool = True,
    ):
        """
        Args:
            mjcf_path: scene.xml 路径
            render: 是否打开 viewer
            realtime: render=True 时, 是否按 wall-clock 实时节流
                      (False 表示尽快跑, 适合做评测)
        """

    # --- 时间 / 步进 ---
    @property
    def dt(self) -> float:
        """仿真步长(秒), 由 XML <option timestep="..."/> 决定, 默认 0.002s。"""

    def get_time(self) -> float: ...
    def step(self) -> None: ...
    def step_for(self, duration: float) -> None: ...

    # --- 状态读取 ---
    def get_joint_state(self) -> tuple[np.ndarray, np.ndarray]:
        """Returns: (q[7], dq[7]) -- 仅 7 臂关节, 不含夹爪。"""

    def get_gripper_width(self) -> float:
        """Returns: 当前夹爪开度(m), 范围 ~[0, 0.08]。"""

    def get_ee_pose(self) -> np.ndarray:
        """Returns: 4x4, flange(attachment_site) 在 world frame 下的位姿。"""

    def get_tcp_pose(self) -> np.ndarray:
        """Returns: 4x4, 夹爪 TCP 在 world frame 下的位姿。"""

    def get_T_flange_to_tcp(self) -> np.ndarray:
        """Returns: 4x4, flange → TCP 的固定变换(从 site 反算)。"""

    def get_block_pose(self, k: int) -> np.ndarray:
        """Returns: 4x4, 第 k 块积木(0-indexed)在 world frame 下的位姿。"""

    def get_block_poses(self) -> np.ndarray:
        """Returns: shape (N_BLOCKS, 4, 4)。"""

    # --- 控制写入 ---
    def set_joint_torque(self, tau: np.ndarray) -> None:
        """
        主控接口。tau shape (7,), N·m, 写入臂的 motor actuator ctrl。
        超出 ctrlrange 由 MuJoCo 自动 clip。
        """

    def set_joint_position_target(
        self,
        q_des: np.ndarray,
        Kp: np.ndarray | None = None,
        Kd: np.ndarray | None = None,
    ) -> None:
        """
        ⚠️ 简化版位置控制, 不是高精度跟踪!

        因为 XML 里 actuator 改成了 motor 类型, MuJoCo 自带的 position actuator 用不了。
        这个方法内部用 PD + 重力补偿(重力用 MuJoCo qfrc_bias 近似)计算扭矩并写入 motor。

        定位:给"快速摆到某个位形"用(如 M6 pipeline 初始化, M2 单元测试快速验证 IK 解)。
        增益是一组保守默认值, 可通过 Kp/Kd 覆盖。

        ❗ 高精度跟踪请用 M4 的 Controller, 不要用这个接口跑评测实验!
        """

    def set_gripper_width(self, width: float) -> None:
        """width: 目标夹爪开度(m), 范围 [0, 0.08]。内部转 actuator ctrl [0, 255]。"""

    # --- 重置 / 场景控制 ---
    def reset(self, randomize_blocks: bool = False, seed: int | None = None) -> None:
        """
        重置到 home 位形 + 积木回初始位置。
        randomize_blocks=True 时, 在初始位置周围 xy ±2cm 随机扰动。
        """

    def reset_to_home(self) -> None:
        """加载 keyframe 'home', 并把积木放回初始位置。"""

    def close(self) -> None:
        """关闭 viewer(如果开了的话)。"""

    def is_viewer_running(self) -> bool:
        """viewer 模式下, viewer 是否还活着(用户没关窗)。headless 模式永远返回 True。"""

    # --- MuJoCo 底层访问(给 M4 用) ---
    @property
    def mj_model(self): ...
    @property
    def mj_data(self): ...

    # --- context manager 支持 ---
    def __enter__(self) -> "Simulator": ...
    def __exit__(self, exc_type, exc_val, exc_tb) -> bool: ...
```

**典型用法**:

```python
with Simulator(SCENE_XML, render=True, realtime=False) as sim:
    sim.reset_to_home()
    while sim.is_viewer_running() and sim.get_time() < T_END:
        q, dq = sim.get_joint_state()
        target = traj(sim.get_time())
        tau = controller.compute(q, dq, target, sim.get_time(),
                                  mj_model=sim.mj_model, mj_data=sim.mj_data)
        sim.set_joint_torque(tau)
        sim.step()
# 退出 with 块时 sim.close() 自动调用
```

### 5.3 Logger(`M5/logger.py`)

```python
class Logger:
    """仿真数据记录器。字段白名单 + shape 锁定。"""

    def __init__(self, dt: float, fields: list[str]):
        """
        Args:
            dt: 仿真步长(秒), 一般传 sim.dt。仅作为元数据存入 .npz。
            fields: 想记录的字段名列表, 如 ['q', 'dq', 'tau', 'ee_pose']。
                    log() 时传的 kwarg 必须**恰好**等于这里的字段集合。
                    't' 和 'dt' 是保留名, 不能出现在 fields 里。

        Raises:
            ValueError: fields 为空 / 含保留名 / 有重复。
        """

    def log(self, t: float, **kwargs) -> None:
        """
        记录一帧。

        Args:
            t: 当前仿真时间(秒)。
            **kwargs: 字段名 → 数据。键集合必须与 __init__ 的 fields 完全一致;
                      每个字段的 shape 必须与首次 log 时一致(首次自动锁定)。

        Raises:
            ValueError: kwargs 与白名单不一致, 或字段 shape 与首次不一致。
        """

    def __len__(self) -> int:
        """已记录的帧数。"""

    @property
    def fields(self) -> list[str]: ...
    @property
    def dt(self) -> float: ...

    def get_array(self, name: str) -> np.ndarray:
        """
        取某字段完整数组, shape = (N, *field_shape)。
        name='t' 返回时间戳数组 shape (N,)。
        """

    def save(self, path: str | Path) -> None:
        """
        保存为 .npz(压缩)。文件内容:
            - 't':  (N,) 时间戳
            - 'dt': 标量 仿真步长
            - 每个 field: (N, *field_shape)
        父目录不存在会自动创建。
        """

    def to_dataframe(self):
        """
        转 pandas.DataFrame(给 xwy 出图用)。规则:
            - 标量字段 → 1 列, 列名 = 字段名
            - 1D 向量字段(如 q shape (7,)) → 摊成 q_0, q_1, ..., q_6 共 7 列
            - 2D+ 矩阵字段(如 ee_pose) → 跳过 + warning
              要分析这类字段, 用 get_array() 或从 .npz 读
            - 总会带一列 't'
        Raises:
            ImportError: pandas 未安装。
        """


def load_log(path: str | Path) -> dict[str, np.ndarray]:
    """脱离 Logger 实例从 .npz 加载, 返回 dict (key 包括 't', 'dt', 所有字段)。"""
```

**典型用法**:

```python
logger = Logger(dt=sim.dt, fields=['q', 'dq', 'tau', 'ee_pose', 'block_poses'])
while not done:
    q, dq = sim.get_joint_state()
    tau = controller.compute(...)
    sim.set_joint_torque(tau)
    sim.step()
    logger.log(
        t=sim.get_time(),
        q=q, dq=dq, tau=tau,
        ee_pose=sim.get_ee_pose(),
        block_poses=sim.get_block_poses(),
    )
logger.save("results/run_001.npz")
df = logger.to_dataframe()       # 1D 字段画曲线
poses = logger.get_array('ee_pose')   # (N, 4, 4) 矩阵字段
```

---

## 6. M6 · 任务集成(`M6/pipeline.py`)

### 6.1 主入口

```python
def run_stacking_task(
    sim: Simulator,
    controller: Controller,
    randomize: bool = False,
) -> dict:
    """
    执行完整的 3 块堆积木任务。

    Returns: dict, 包含:
        - "success": bool
        - "stack_offset_mm": float, 最终塔的偏移误差(mm)
        - "stable_3s": bool, 完成后 3 秒是否不倒
        - "duration": float, 任务总耗时(秒)
        - "logger": Logger, 完整数据日志
    """
```

### 6.2 状态机(内部)

```
IDLE -> APPROACH_B1 -> GRASP_B1 -> LIFT_B1 -> MOVE_B1 -> PLACE_B1 -> RELEASE_B1 -> RETREAT
     -> APPROACH_B2 -> ... -> RETREAT
     -> APPROACH_B3 -> ... -> RETREAT
     -> SETTLE(等3秒)
     -> EVALUATE
```

每个阶段都调用 `M2.ik.inverse_kinematics` + `M3.trajectory.plan_*_trajectory` + `M4.controllers.Controller`。

> **注**:`M6/pipeline.py` 是可复用的任务模块。驱动它跑完整批量实验的总入口脚本 `experiments/run_stacking.py` 放在**顶层**(见第 9 节),输出数据落顶层 `results/`。

---

## 7. 工具函数(`M5/utils.py`)· 由项目维护者维护

```python
# === 位姿转换 ===
def mat_to_posquat(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """4x4 -> (pos[3], quat_wxyz[4])"""

def posquat_to_mat(pos: np.ndarray, quat: np.ndarray) -> np.ndarray:
    """(pos[3], quat_wxyz[4]) -> 4x4"""

# === 四元数顺序转换 ===
def quat_wxyz_to_xyzw(q: np.ndarray) -> np.ndarray:
    """MuJoCo (w,x,y,z) -> SciPy (x,y,z,w)"""

def quat_xyzw_to_wxyz(q: np.ndarray) -> np.ndarray:
    """SciPy (x,y,z,w) -> MuJoCo (w,x,y,z)"""

# === 旋转矩阵 ↔ 四元数(纯 NumPy 实现, 不依赖 SciPy/MuJoCo) ===
def quat_wxyz_to_mat(q: np.ndarray) -> np.ndarray:
    """单位四元数 (w,x,y,z) -> 3x3 旋转矩阵"""

def mat_to_quat_wxyz(R: np.ndarray) -> np.ndarray:
    """3x3 旋转矩阵 -> 单位四元数 (w,x,y,z), 数值稳定的 Shepperd 方法"""

# === 位姿误差(用于 IK / 控制器) ===
def pose_error(T_current: np.ndarray, T_target: np.ndarray) -> np.ndarray:
    """
    Returns: shape (6,), [pos_err(3), rot_err(3)]
    rot_err = log(R_target @ R_current.T) 对应的轴角向量,
    指向从 current orientation 到 target orientation 的旋转方向(world frame)。
    """
```

**动力学辅助函数不在 utils 里**:`mass_matrix(mj_model, mj_data, q, dq)` 和
`coriolis_times_dq(mj_model, mj_data, q, dq)` 由 **M4 的 `controllers.py`** 提供并
export,M4 内部自己使用即可,utils 不重复实现(避免循环依赖,也尊重 M4 的实现选择)。

---

## 8. XML / 模型决策(集中说明)

为避免 M4/M6 集成时产生疑惑,把以下从 `assets/fr3_with_hand.xml` + `scene.xml` 里抽出来的关键参数集中写明:

### 8.1 Actuator 类型

| Actuator | 类型 | ctrl 范围 | ctrl 物理意义 |
|---|---|---|---|
| `fr3_joint1` ~ `fr3_joint4` | `motor` | ±87 | 关节扭矩 N·m |
| `fr3_joint5` ~ `fr3_joint7` | `motor` | ±12 | 关节扭矩 N·m |
| `gripper` | `general`(tendon) | [0, 255] | 夹爪开合命令(255 = 全开) |

**关键**:臂关节是 `motor` 类型,不是 `position`!
所以 `sim.set_joint_torque(tau)` 是**主控接口**;
`sim.set_joint_position_target(q_des)` 是 M5 内部用 PD + 重力补偿模拟出来的,**仅适合摆位形**。

### 8.2 关节顺序 / DOF / qpos / qvel 布局

| 索引 | qpos(nq=30) | qvel(nv=27) |
|---|---|---|
| `[:7]` | 7 个臂关节 `fr3_joint1` ~ `fr3_joint7`(hinge,各占 1 维) | 同左 |
| `[7:9]` | `finger_joint1`, `finger_joint2`(slide,各占 1 维) | 同左 |
| `[9:30]` | 3 块积木的 freejoint(每块 7 维:xyz + quat_wxyz) | `[9:27]`,每块 freejoint 在 qvel 里只占 6 维(线速度 + 角速度) |

**关键**:freejoint 在 `qpos` 占 7 维但在 `qvel` 占 6 维,所以 `nq=30 ≠ nv=27`。
Simulator 内部用 `mj_model.jnt_qposadr` / `mj_model.jnt_dofadr` 严格查地址,不依赖固定下标偏移。

- `nu = 8`(7 臂 actuator + 1 gripper actuator)

### 8.3 末端 site

| Site 名 | 含义 | 在哪个 body 下 |
|---|---|---|
| `attachment_site` | flange(= M1 `forward_kinematics(q)` 的输出位姿) | `fr3_link8` |
| `tcp` | 夹爪指尖中点 | `hand`,相对 flange 偏移 `(0, 0, 0.1034)`,**绕 z 转 −45°**(静态/运行时一致) |

---

## 9. 目录结构(项目仓库)· v2 更新

> **v2 规则**:各模块的测试 / 示例 / 文档 / 输出统一收进对应 `M*/{tests,examples,docs,results}`;
> **整个项目的总入口脚本、最终实验数据、最终报告/总结放在顶层** `experiments/`、`results/`、`docs/`。

```
fr3-stacking/
├── .gitignore
├── INTERFACE_SPEC.md          # 本文档(v5, 冻结版)
├── fr3_status.md
├── requirements.txt
├── assets/
│   ├── scene.xml              # MJCF 主场景(桌子 + 积木 + include fr3_with_hand.xml)
│   ├── fr3_with_hand.xml      # FR3 + Franka Hand 模型
│   └── meshes/                # 视觉/碰撞网格
├── examples/
├── tests/
├── M1/                        # ← M1
│   ├── docs/
│   ├── results/
│   ├── tests/
│   ├── dh_params.py
│   ├── extract_inertial_params.py
│   ├── gravity_term.py
│   ├── kinematics.py
│   ├── plot_singularity.py
│   ├── visualize_manipulability.py
│   └── __init__.py
├── M2/                        # ← xy
│   ├── docs/
│   ├── examples/
│   ├── results/
│   ├── tests/
│   ├── ik.py
│   ├── null_space.py
│   └── __init__.py
├── M3/                        # ← M3
│   ├── docs/
│   ├── results/
│   ├── tests/
│   ├── trajectory.py
│   ├── 说明.txt
│   └── __init__.py
├── M4/                        # ← M4(已审已合)
│   ├── docs/
│   ├── examples/
│   ├── results/
│   ├── tests/
│   ├── controllers.py
│   ├── verify_mujoco.py
│   └── __init__.py
├── M5/                        # ← M5/M6
│   ├── docs/
│   ├── examples/
│   ├── results/
│   ├── tests/
│   ├── logger.py
│   ├── scene.py
│   ├── simulator.py
│   ├── utils.py
│   └── __init__.py
├── M6/                        # ← M5/M6
│   └── __init__.py
└── results/                   # 顶层:最终实验数据 / 图表 / 视频(.gitignore)
```

**Import 风格定稿(v2 锁定)**:

```python
from M1.kinematics import forward_kinematics, jacobian, gravity
from M2.ik import inverse_kinematics
from M3.trajectory import plan_joint_trajectory, plan_cartesian_trajectory
from M4.controllers import (
    JointPDGravityController,
    ComputedTorqueController,
    CartesianImpedanceController,
)
from M5.scene import BLOCK_INIT_POSITIONS, TOWER_BASE_XY, tower_block_center
from M5.simulator import Simulator
from M5.logger import Logger, load_log
from M5.utils import pose_error, mat_to_posquat
from M6.pipeline import run_stacking_task
```

> 顶层入口脚本(`experiments/run_stacking.py`)用同一套 `from M*.xxx import` 风格从仓库根运行
> (`python -m experiments.run_stacking` 或在根目录 `python experiments/run_stacking.py`)。

---

## 10. 第一次会议敲定事项(状态总览)

| # | 议题 | 状态 |
|---|---|---|
| 1 | 位姿一律用 4×4 齐次矩阵(0.3 节) | ✅ 已锁定 |
| 2 | 四元数 `(w,x,y,z)`(0.4 节) | ✅ 已锁定 |
| 3 | 关节角 shape `(7,)` 不是 `(7,1)`(0.2 节) | ✅ 已锁定 |
| 4 | 雅可比行顺序 `[v; w]`(0.6 节) | ✅ 已锁定 |
| 5 | 轨迹用 callable 不用离散序列(3.1 节) | ✅ 已锁定 |
| 6 | 末端 = flange,夹爪 TCP 用偏移叠加(1.1 节) | ✅ 已锁定 |
| 7 | `g(q)` 用 M1 自写的,`M/C` 用 MuJoCo API(4.3 节) | ✅ 已锁定 · M4 已审核合并 |
| 8 | 目录结构(第 9 节) | ✅ v2 定稿:`M*/{tests,…}` + 顶层 `experiments/results/docs` |
| 9 | 场景常量(5.1 节) | ✅ 已填入 `M5/scene.py` |

---

## 11. v5 冻结流程

- **当前版本**:v5,**已冻结**
- **冻结规则**:任何改动必须在群里 propose → 项目维护者出新版 spec
- **触发下一版的条件**:出现任何下列情况
  - 主线模块发现实际实现与 spec 不一致(以实际实现为准修 spec)
  - 加分项实现引入新接口需对外 export
  - 某个接口被实际使用时发现签名设计有问题

---
