# FR3 Stacking

Robot Modeling and Control course project: Franka Research 3 (FR3) with a Franka Hand in a vertical three-block stacking task simulation.

## Project structure

- `M1/` — kinematics, gravity, Jacobian and manipulability
- `M2/` — inverse kinematics and null-space methods
- `M3/` — trajectory planning
- `M4/` — controllers
- `M5/` — MuJoCo simulation environment and logger
- `M6/` — block-stacking task pipeline
- `experiments/` — evaluation and plotting scripts
- `assets/` — FR3 scene XML and meshes
- `INTERFACE_SPEC.md`, `fr3_summary.md`, `fr3_status.md` — specification and project notes

## Run

```bash
pip install -r requirements.txt
pytest
```

This is a pure-simulation project; no real-robot hardware is required.
