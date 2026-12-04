# Isaac Sim Integration (WIP)

This directory will contain the Isaac Sim bridge for the PUMA 560 arm.

## Prerequisites

- NVIDIA Isaac Sim (requires RTX GPU)
- NVIDIA Omniverse installed
- Python with `omni.isaac.*` packages

## Setup (Coming Soon)

1. Install Isaac Sim from NVIDIA's website
2. Source the Isaac Sim Python environment
3. Run the bridge:

```bash
python3.12 isaac/usd_bridge.py
```

## Files

- `puma560.usd` — USD scene of the PUMA 560 arm (to be generated)
- `usd_bridge.py` — ROS2 ↔ Isaac Sim bridge node
- `isaac_sim_node.py` — Alternative sim node using Isaac Sim physics
