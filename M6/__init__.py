"""M6 - Block-stacking task integration (maintainer + local weld enhancement).

Public API:
  - run_stacking_task(sim, controller, randomize=False) -> dict
  - TaskConfig / DEFAULT_CONFIG
"""

from .pipeline import DEFAULT_CONFIG, TaskConfig, run_stacking_task

__all__ = ["DEFAULT_CONFIG", "TaskConfig", "run_stacking_task"]
