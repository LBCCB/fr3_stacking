from . import scene, utils
from .logger import Logger, load_log   # logger/scene/utils 都只依赖 numpy, 急切导入没问题

def __getattr__(name):                  # PEP 562 懒加载, 只有真用到 M5.Simulator 才拉 mujoco
    if name == "Simulator":
        from .simulator import Simulator
        return Simulator
    raise AttributeError(f"module 'M5' has no attribute {name!r}")

__all__ = ["scene", "utils", "Simulator", "Logger", "load_log"]
