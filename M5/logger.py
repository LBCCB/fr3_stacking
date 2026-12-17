"""
logger.py - 仿真数据记录器

设计哲学 (与项目维护者第 0 周敲定):
  - 接口符合 INTERFACE_SPEC v5 第 5.3 节
  - 存储策略: list.append 边跑边攒, 最后 np.stack (简单直白, 不预估时长)
  - fields 是白名单: __init__ 时声明哪些字段, log() 传了别的 kwarg 直接报错
  - shape 锁定: 第一次 log() 时记下每个字段的 shape, 之后不一致报错
  - save() 用 np.savez_compressed, 自动带上 't' 和 'dt'
  - to_dataframe() 只导出 1D 字段, 矩阵字段跳过 + warning

典型用法:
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
    df = logger.to_dataframe()  # 给 xwy 画图用
"""
from __future__ import annotations

import warnings
from pathlib import Path
from typing import Any

import numpy as np


class Logger:
    """仿真数据记录器. 字段白名单制 + shape 锁定."""

    def __init__(self, dt: float, fields: list[str]):
        """
        Args:
            dt: 仿真步长 (秒), 一般传 sim.dt. 仅作为元数据存入 .npz,
                Logger 内部不做任何采样率检查 (调用者爱多久 log 一次随意).
            fields: 想记录的字段名列表, 如 ['q', 'dq', 'tau', 'ee_pose'].
                    log() 时传的 kwarg 必须恰好等于这里的字段集合, 否则报错.

        Raises:
            ValueError: fields 为空, 包含非字符串字段, 或包含 't'/'dt' (保留名).
        """
        if not fields:
            raise ValueError("fields 不能为空")
        non_str_fields = [f for f in fields if not isinstance(f, str)]
        if non_str_fields:
            raise ValueError(f"fields 必须全是字符串, 非字符串字段: {non_str_fields}")
        if "t" in fields or "dt" in fields:
            raise ValueError("'t' 和 'dt' 是保留字段名, 不能出现在 fields 里")
        if len(set(fields)) != len(fields):
            raise ValueError(f"fields 里有重复: {fields}")

        self._dt: float = float(dt)
        self._fields: list[str] = list(fields)

        # 时间戳和每个字段的缓冲区, 都是 list of np.ndarray
        self._t_buf: list[float] = []
        self._buf: dict[str, list[np.ndarray]] = {f: [] for f in fields}

        # 第一次 log 时锁定每个字段的 shape, 之后不一致就报错
        # None 表示还没锁定; 锁定后是 tuple, 比如 (7,) 或 (4, 4) 或 (3, 4, 4)
        self._shapes: dict[str, tuple[int, ...] | None] = {f: None for f in fields}

    # ============================================================
    # 写入
    # ============================================================

    def log(self, t: float, **kwargs: Any) -> None:
        """
        记录一帧.

        Args:
            t: 当前仿真时间 (秒), 一般传 sim.get_time().
            **kwargs: 字段名 → 数据. 字段名必须全部在 __init__ 的 fields 里,
                      数据 shape 必须与第一次 log 时一致.

        Raises:
            ValueError: 传了 fields 之外的 kwarg, 或漏传了某个 field,
                        或某个 field 的 shape 与首次不一致.
        """
        # 检查 kwargs 的 keys 与 self._fields 完全一致
        given = set(kwargs.keys())
        expected = set(self._fields)
        if given != expected:
            missing = expected - given
            extra = given - expected
            msg_parts = []
            if missing:
                msg_parts.append(f"缺少字段: {sorted(missing)}")
            if extra:
                msg_parts.append(f"多余字段 (不在 fields 白名单里): {sorted(extra)}")
            raise ValueError(
                "log() 传入的字段与 __init__ 的 fields 不一致. "
                + "; ".join(msg_parts)
                + f". fields 白名单 = {self._fields}"
            )

        # 把每个字段转 np.ndarray, 检查 / 锁定 shape, 存入缓冲
        for name in self._fields:
            arr = np.asarray(kwargs[name], dtype=np.float64)
            if self._shapes[name] is None:
                # 首次, 锁定 shape
                self._shapes[name] = arr.shape
            else:
                if arr.shape != self._shapes[name]:
                    raise ValueError(
                        f"字段 '{name}' 的 shape 与首次不一致: "
                        f"首次 {self._shapes[name]}, 本次 {arr.shape}"
                    )
            # 拷贝一份 (防止调用者后续修改原数组影响已记录的数据)
            self._buf[name].append(arr.copy())

        # 时间戳
        self._t_buf.append(float(t))

    # ============================================================
    # 读取 / 查询
    # ============================================================

    def __len__(self) -> int:
        """已记录的帧数."""
        return len(self._t_buf)

    @property
    def fields(self) -> list[str]:
        """字段白名单 (副本)."""
        return list(self._fields)

    @property
    def dt(self) -> float:
        return self._dt

    def get_array(self, name: str) -> np.ndarray:
        """
        取出某个字段的完整数组, shape = (N, *field_shape).
        如果是 'q' 这种 (7,) 的字段, 返回 (N, 7);
        如果是 'ee_pose' 这种 (4, 4), 返回 (N, 4, 4).
        """
        if name == "t":
            return np.asarray(self._t_buf, dtype=np.float64)
        if name not in self._buf:
            raise KeyError(f"字段 '{name}' 不在白名单里. 可选: {self._fields}")
        if not self._buf[name]:
            # 还没 log 过任何东西
            return np.empty((0,), dtype=np.float64)
        return np.stack(self._buf[name], axis=0)

    # ============================================================
    # 保存
    # ============================================================

    def save(self, path: str | Path) -> None:
        """
        保存为 .npz (压缩格式).

        文件内容:
            't':  shape (N,), 时间戳数组
            'dt': 标量, 仿真步长
            '<field>': 对每个 field, shape (N, *field_shape)

        Args:
            path: 输出路径. 若父目录不存在会自动创建. 推荐扩展名 .npz.
        """
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)

        if len(self) == 0:
            warnings.warn(
                f"Logger 还没记录任何数据, 保存出来的 {path} 只有元数据",
                stacklevel=2,
            )

        data: dict[str, np.ndarray] = {
            "t": np.asarray(self._t_buf, dtype=np.float64),
            "dt": np.asarray(self._dt, dtype=np.float64),
        }
        for name in self._fields:
            if self._buf[name]:
                data[name] = np.stack(self._buf[name], axis=0)
            else:
                data[name] = np.empty((0,), dtype=np.float64)

        np.savez_compressed(path, **data)

    # ============================================================
    # 出图辅助 (给 xwy 用)
    # ============================================================

    def to_dataframe(self):
        """
        转成 pandas.DataFrame, 方便画图.

        规则:
            - 标量字段 (0D) → 1 列, 列名 = 字段名
            - 1D 向量字段 (如 q shape (7,)) → 摊成 7 列, 列名 q_0, q_1, ..., q_6
            - 2D 及以上矩阵字段 (如 ee_pose shape (4,4)) → 跳过, 打 warning
              (画矩阵曲线没意义, 要分析请直接 .get_array('ee_pose') 或从 .npz 读)
            - 总会带一列 't' (时间戳)

        Returns:
            pandas.DataFrame, 行数 = len(self), 索引 = 0..N-1.

        Raises:
            ImportError: pandas 未安装.
        """
        try:
            import pandas as pd
        except ImportError as e:
            raise ImportError(
                "to_dataframe() 需要 pandas, 请 `pip install pandas`"
            ) from e

        if len(self) == 0:
            warnings.warn("Logger 还没记录任何数据, 返回空 DataFrame", stacklevel=2)
            return pd.DataFrame({"t": np.asarray(self._t_buf, dtype=np.float64)})

        columns: dict[str, np.ndarray] = {"t": np.asarray(self._t_buf, dtype=np.float64)}
        skipped: list[tuple[str, tuple[int, ...]]] = []

        for name in self._fields:
            shape = self._shapes[name]
            if shape is None:
                # 字段在白名单但从来没 log 过 (理论上不会发生, 因为 log() 强制全字段)
                continue
            arr = np.stack(self._buf[name], axis=0)  # (N, *shape)

            if len(shape) == 0:
                # 标量字段
                columns[name] = arr
            elif len(shape) == 1:
                # 1D 向量, 摊成多列
                for i in range(shape[0]):
                    columns[f"{name}_{i}"] = arr[:, i]
            else:
                # 2D 及以上, 跳过
                skipped.append((name, shape))

        if skipped:
            skipped_desc = ", ".join(f"'{n}' shape={s}" for n, s in skipped)
            warnings.warn(
                f"to_dataframe() 跳过了矩阵字段: {skipped_desc}. "
                f"画曲线请用 1D 字段; 要分析这些矩阵, 用 "
                f"logger.get_array('<name>') 或从 .npz 读 "
                f"(np.load(path)['<name>']).",
                stacklevel=2,
            )

        return pd.DataFrame(columns)


# ============================================================
# 静态加载工具 (脱离 Logger 实例读 .npz)
# ============================================================

def load_log(path: str | Path) -> dict[str, np.ndarray]:
    """
    从 .npz 文件加载日志数据.

    Args:
        path: Logger.save() 保存的 .npz 路径.

    Returns:
        dict, key 包括 't', 'dt' 和所有字段名.
    """
    path = Path(path)
    if not path.exists():
        raise FileNotFoundError(f"找不到日志文件: {path}")
    with np.load(path) as f:
        return {k: f[k].copy() for k in f.files}


__all__ = ["Logger", "load_log"]
