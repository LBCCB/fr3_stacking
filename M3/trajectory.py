import copy
import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.spatial.transform import Rotation as R, Slerp
import M5.utils as utils


class Trajectory:
    """Trajectory base class. All plan functions return instances of this class."""
    def __init__(self, duration: float):
        self.duration = max(duration, 1e-6)

    def __call__(self, t: float) -> dict:
        """Query desired state at time t. t is clipped to [0, duration]."""
        t_clipped = np.clip(t, 0, self.duration)
        return self._compute(t_clipped)

    def _compute(self, t: float) -> dict:
        raise NotImplementedError


class QuinticJointTrajectory(Trajectory):
    """Joint space: quintic polynomial interpolation."""
    def __init__(self, q_start, q_end, duration, dq_start=None, dq_end=None):
        super().__init__(duration)
        self.q_start = np.asarray(q_start, dtype=np.float64)
        self.q_end = np.asarray(q_end, dtype=np.float64)
        self.dq_start = np.zeros(7) if dq_start is None else np.asarray(dq_start, dtype=np.float64)
        self.dq_end = np.zeros(7) if dq_end is None else np.asarray(dq_end, dtype=np.float64)
        self.ddq_start = np.zeros(7)
        self.ddq_end = np.zeros(7)

        # Precompute polynomial coefficients via 6x6 linear system
        T = self.duration
        M = np.array([
            [1, 0, 0, 0, 0, 0],
            [0, 1, 0, 0, 0, 0],
            [0, 0, 2, 0, 0, 0],
            [1, T, T**2, T**3, T**4, T**5],
            [0, 1, 2*T, 3*T**2, 4*T**3, 5*T**4],
            [0, 0, 2, 6*T, 12*T**2, 20*T**3]
        ])
        B = np.vstack([self.q_start, self.dq_start, self.ddq_start,
                       self.q_end, self.dq_end, self.ddq_end])
        self.coeffs = np.linalg.solve(M, B)  # shape: (6, 7)

    def _compute(self, t: float) -> dict:
        t_mat = np.array([1, t, t**2, t**3, t**4, t**5])
        dt_mat = np.array([0, 1, 2*t, 3*t**2, 4*t**3, 5*t**4])
        ddt_mat = np.array([0, 0, 2, 6*t, 12*t**2, 20*t**3])

        q = t_mat @ self.coeffs
        dq = dt_mat @ self.coeffs
        ddq = ddt_mat @ self.coeffs

        return {"q": q, "dq": dq, "ddq": ddq}


class LSPBJointTrajectory(Trajectory):
    """Joint space: trapezoidal velocity profile (LSPB) with synchronized arrival."""
    def __init__(self, q_start, q_end, duration):
        super().__init__(duration)
        self.q_start = np.asarray(q_start, dtype=np.float64)
        self.q_end = np.asarray(q_end, dtype=np.float64)
        self.delta_q = self.q_end - self.q_start

        # Uniform max velocity V_c = 1.5 * average velocity (guarantees constant-velocity phase)
        self.v_c = 1.5 * self.delta_q / self.duration
        self.t_b = self.duration / 3.0  # acceleration/deceleration time

        # Guard against division by zero
        self.acc = np.zeros(7)
        mask = np.abs(self.t_b) > 1e-6
        self.acc[mask] = self.v_c[mask] / self.t_b

    def _compute(self, t: float) -> dict:
        q = np.zeros(7)
        dq = np.zeros(7)
        ddq = np.zeros(7)

        for i in range(7):
            if np.abs(self.delta_q[i]) < 1e-6:
                q[i] = self.q_start[i]
                continue

            if t <= self.t_b:
                q[i] = self.q_start[i] + 0.5 * self.acc[i] * t**2
                dq[i] = self.acc[i] * t
                ddq[i] = self.acc[i]
            elif t <= self.duration - self.t_b:
                q[i] = self.q_start[i] + self.acc[i] * self.t_b * (t - self.t_b / 2)
                dq[i] = self.v_c[i]
                ddq[i] = 0.0
            else:
                t_dec = self.duration - t
                q[i] = self.q_end[i] - 0.5 * self.acc[i] * t_dec**2
                dq[i] = self.acc[i] * t_dec
                ddq[i] = -self.acc[i]

        return {"q": q, "dq": dq, "ddq": ddq}


class CartesianTrajectory(Trajectory):
    """Cartesian space: linear position + SLERP orientation with smooth time parameter."""
    def __init__(self, pose_start, pose_end, duration):
        super().__init__(duration)
        self.p_start, q_start = utils.mat_to_posquat(pose_start)
        self.p_end, q_end = utils.mat_to_posquat(pose_end)

        # INTERFACE_SPEC: project uses (w,x,y,z), SciPy expects (x,y,z,w)
        q_start_scipy = utils.quat_wxyz_to_xyzw(q_start)
        q_end_scipy = utils.quat_wxyz_to_xyzw(q_end)

        self.slerp = Slerp([0, self.duration], R.from_quat([q_start_scipy, q_end_scipy]))

    def _compute(self, t: float) -> dict:
        # Quintic time-scaling for zero start/end velocity & acceleration
        tau = t / self.duration
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        ds_dt = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / self.duration
        dds_dt2 = (60 * tau - 180 * tau**2 + 120 * tau**3) / (self.duration**2)

        # Translation
        p = self.p_start + s * (self.p_end - self.p_start)
        v = (self.p_end - self.p_start) * ds_dt
        a = (self.p_end - self.p_start) * dds_dt2

        # Rotation (SLERP evaluated at smooth time, clamped for fp safety)
        s = float(np.clip(s, 0.0, 1.0))
        t_smooth = float(np.clip(s * self.duration, 0.0, self.duration))
        rot = self.slerp([t_smooth])[0]
        quat_scipy = rot.as_quat()
        quat = utils.quat_xyzw_to_wxyz(quat_scipy)
        pose = utils.posquat_to_mat(p, quat)

        # Angular velocity via numerical difference (avoids complex quaternion calculus)
        dt = 1e-4
        if t + dt <= self.duration:
            rot_next = self.slerp([(s + ds_dt * dt) * self.duration])[0]
        else:
            rot_next = rot

        angular_vel = (rot_next * rot.inv()).as_rotvec() / dt if t + dt <= self.duration else np.zeros(3)

        twist = np.concatenate([v, angular_vel])
        acc = np.concatenate([a, np.zeros(3)])

        return {"pose": pose, "twist": twist, "acc": acc}


class ConcatenatedTrajectory(Trajectory):
    """Multi-segment trajectory concatenator."""
    def __init__(self, trajectories: list[Trajectory]):
        self.trajectories = trajectories
        durations = [traj.duration for traj in trajectories]
        super().__init__(sum(durations))
        self.cumulative_times = np.cumsum([0] + durations)

    def _compute(self, t: float) -> dict:
        for i, traj in enumerate(self.trajectories):
            if t <= self.cumulative_times[i+1] or i == len(self.trajectories) - 1:
                t_local = t - self.cumulative_times[i]
                return traj(t_local)


class BSplineJointTrajectory(Trajectory):
    """Joint space B-spline through waypoints (bonus: multi-waypoint, min-jerk with k=5)."""
    def __init__(self, waypoints, times, k=3):
        super().__init__(times[-1] - times[0])
        self.waypoints = np.asarray(waypoints, dtype=np.float64)
        self.times = np.asarray(times, dtype=np.float64)
        self.k = min(k, len(times) - 1)
        self.t_start = times[0]
        self.splines = []
        for j in range(7):
            spl = make_interp_spline(times, self.waypoints[:, j], k=self.k)
            self.splines.append(spl)

    def _compute(self, t: float) -> dict:
        t_eval = t + self.t_start
        q = np.array([spl(t_eval) for spl in self.splines])
        dq = np.array([spl.derivative()(t_eval) for spl in self.splines])
        ddq = np.array([spl.derivative(2)(t_eval) if self.k >= 3 else np.zeros(7)
                        for spl in self.splines])
        return {"q": q, "dq": dq, "ddq": ddq}


# =========================================================================
# Plan functions
# =========================================================================

def plan_joint_trajectory(q_start, q_end, duration, method="quintic",
                          dq_start=None, dq_end=None,
                          waypoints=None, waypoint_times=None) -> Trajectory:
    if method == "quintic":
        return QuinticJointTrajectory(q_start, q_end, duration, dq_start, dq_end)
    elif method == "lspb":
        return LSPBJointTrajectory(q_start, q_end, duration)
    elif method == "bspline":
        if waypoints is None:
            raise ValueError("BSpline method requires waypoints argument")
        if waypoint_times is None:
            n = len(waypoints)
            waypoint_times = np.linspace(0, duration, n)
        return BSplineJointTrajectory(waypoints, waypoint_times)
    else:
        raise ValueError(f"Unknown joint trajectory method: {method}")


def plan_cartesian_trajectory(pose_start, pose_end, duration,
                              method="linear_slerp") -> Trajectory:
    if method == "linear_slerp":
        return CartesianTrajectory(pose_start, pose_end, duration)
    else:
        raise ValueError(f"Unknown cartesian trajectory method: {method}")


def concatenate(trajectories: list[Trajectory]) -> Trajectory:
    return ConcatenatedTrajectory(trajectories)


# =========================================================================
# Online obstacle avoidance (bonus)
# =========================================================================

def _compute_safe_lift_height(start_z: float, target_z: float,
                               obstacle_positions: list,
                               default_lift: float = 0.10,
                               safe_margin: float = 0.03) -> float:
    """Compute safe lift height based on obstacle positions.

    Algorithm: find the highest obstacle top Z, add safe_margin, subtract start_z.
    Falls back to default_lift when no obstacles are above the start z.

    Args:
        start_z: trajectory start Z coordinate (m)
        target_z: trajectory end Z coordinate (m)
        obstacle_positions: list of obstacle centers, each (3,) ndarray or (4,4) matrix
        default_lift: default lift height when no obstacles (m)
        safe_margin: extra clearance above obstacle top (m)

    Returns:
        lift_height: Z-distance to lift (m)
    """
    import M5.scene as scene
    BLOCK_HALF = getattr(scene, 'BLOCK_SIZE', 0.05) / 2.0  # half block height = 2.5cm

    max_obstacle_top_z = -np.inf
    for obs in obstacle_positions:
        obs = np.asarray(obs, dtype=np.float64)
        if obs.shape == (4, 4):
            obs_z = obs[2, 3]
        elif obs.shape == (3,):
            obs_z = obs[2]
        else:
            continue
        obstacle_top_z = obs_z + BLOCK_HALF  # top face of block
        if obstacle_top_z > max_obstacle_top_z:
            max_obstacle_top_z = obstacle_top_z

    if np.isinf(max_obstacle_top_z) or max_obstacle_top_z < start_z + 0.01:
        # No obstacles, or obstacles below start -> use default
        return default_lift

    # Safe Z = max(highest obstacle top + margin, target_z + small buffer)
    safe_z = max(max_obstacle_top_z + safe_margin, target_z + 0.02)
    lift = safe_z - start_z
    return max(lift, default_lift)  # at least default lift


def plan_obstacle_avoiding_stacking_trajectory(
    pose_start, pose_end, obstacle_positions,
    total_duration, safe_margin=0.03
) -> Trajectory:
    """Obstacle-avoiding Cartesian stacking trajectory with adaptive lift height.

    Same three-segment structure as plan_stacking_cartesian_trajectory:
    1. Lift (25%) -- height automatically scaled above obstacles
    2. Transfer (50%) -- straight line + SLERP at safe height
    3. Descend (25%) -- vertical placement to target

    Args:
        pose_start: start 4x4 pose matrix
        pose_end: target 4x4 pose matrix
        obstacle_positions: list of (x,y,z) ndarray or 4x4 matrices of obstacles
        total_duration: total time (s)
        safe_margin: safety clearance above obstacles (m), default 3cm

    Returns:
        ConcatenatedTrajectory: three-segment obstacle-avoiding trajectory

    Example:
        # No obstacles needed
        traj = plan_obstacle_avoiding_stacking_trajectory(T_grasp, T_place, [], 3.0)

        # With obstacles
        obs_poses = [sim.get_block_pose(0)]  # block_1 already on tower
        traj = plan_obstacle_avoiding_stacking_trajectory(T_grasp, T_place, obs_poses, 3.0)
    """
    pose_start = np.asarray(pose_start, dtype=np.float64)
    pose_end = np.asarray(pose_end, dtype=np.float64)

    start_z = pose_start[2, 3]
    target_z = pose_end[2, 3]

    # Adaptive safe height from obstacle analysis
    lift_height = _compute_safe_lift_height(
        start_z, target_z, obstacle_positions,
        default_lift=0.10, safe_margin=safe_margin
    )

    # Deep copy to avoid mutating inputs
    pose_lift = copy.deepcopy(pose_start)
    pose_pre_place = copy.deepcopy(pose_end)

    pose_lift[2, 3] += lift_height
    pose_pre_place[2, 3] += lift_height

    # Time split: 25% - 50% - 25%
    t1 = total_duration * 0.25
    t2 = total_duration * 0.50
    t3 = total_duration * 0.25

    traj1 = plan_cartesian_trajectory(pose_start, pose_lift, t1, method="linear_slerp")
    traj2 = plan_cartesian_trajectory(pose_lift, pose_pre_place, t2, method="linear_slerp")
    traj3 = plan_cartesian_trajectory(pose_pre_place, pose_end, t3, method="linear_slerp")

    return concatenate([traj1, traj2, traj3])


def plan_obstacle_avoiding_from_simulator(
    sim, pose_start, pose_end, total_duration,
    n_blocks_stacked=0, safe_margin=0.03
) -> Trajectory:
    """Query obstacles directly from the simulator and plan an avoiding trajectory.

    Use case: in the M6 pipeline, previous blocks are already stacked on the tower,
    and the arm needs to carry the next block while avoiding them.

    Obstacles = blocks 0..n_blocks_stacked-1 already on the tower.

    Args:
        sim: M5 Simulator instance
        pose_start: start 4x4 pose
        pose_end: target 4x4 pose
        total_duration: total time (s)
        n_blocks_stacked: number of blocks already on the tower (0 = no avoidance needed)
        safe_margin: safety clearance (m)

    Returns:
        ConcatenatedTrajectory: obstacle-avoiding trajectory

    Example:
        # Carrying block_2 when block_1 is already on tower
        traj = plan_obstacle_avoiding_from_simulator(sim, T_pick, T_place, 3.0, n_blocks_stacked=1)
    """
    obstacle_positions = []
    for k in range(n_blocks_stacked):
        try:
            obs_pose = sim.get_block_pose(k)
            obstacle_positions.append(obs_pose)
        except Exception:
            # Block may have been picked up (in gripper), skip
            pass

    return plan_obstacle_avoiding_stacking_trajectory(
        pose_start, pose_end, obstacle_positions,
        total_duration, safe_margin=safe_margin
    )


def plan_stacking_cartesian_trajectory(pose_start, pose_end, total_duration) -> Trajectory:
    """Three-segment stacking trajectory for block-stacking tasks.

    1. Lift - slow, 25% time
    2. Transfer - fast, 50% time
    3. Descend - slow, 25% time

    Note: for obstacle-aware adaptive lift height, use
    plan_obstacle_avoiding_stacking_trajectory() or
    plan_obstacle_avoiding_from_simulator() instead.
    """
    # Delegate to obstacle-avoiding version with empty obstacle list (= 10cm default)
    return plan_obstacle_avoiding_stacking_trajectory(
        pose_start, pose_end, [], total_duration
    )
