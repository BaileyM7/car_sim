# Car Simulation with Enum-based Control API

A standalone driving simulator using MetaDrive with a clean, type-safe enum-based control API.

## Features

- **Enum-based control API** - Type-safe steering, throttle, and brake actions
- **MetaDrive simulator** - 3D driving simulation with realistic physics
- **Interactive mode** - Control the car via keyboard commands
- **Demo mode** - Automated driving demonstration
- **Multiple quality modes** - From fast/turbo to high-quality 1080p

## Installation

```bash
# Clone the repo
git clone https://github.com/yourusername/car_sim.git
cd car_sim

# Create virtual environment (recommended)
python -m venv .venv
.venv\Scripts\activate  # Windows
# or: source .venv/bin/activate  # Linux/Mac

# Install dependencies
pip install -r requirements.txt
```

## Quick Start

```bash
# Run in interactive mode (default)
python sim_bridge.py

# Run automated demo
python sim_bridge.py --demo

# High quality mode (1080p with traffic)
python sim_bridge.py --high-quality

# Fast mode (smaller window, better performance)
python sim_bridge.py --fast
```

## Control API

The simulation uses an enum-based control system for type-safe car control:

### Steering Actions
```python
from lib.car_actions import SteerAction

SteerAction.HARD_LEFT    # -1.0
SteerAction.LEFT         # -0.5
SteerAction.SLIGHT_LEFT  # -0.2
SteerAction.STRAIGHT     # 0.0
SteerAction.SLIGHT_RIGHT # +0.2
SteerAction.RIGHT        # +0.5
SteerAction.HARD_RIGHT   # +1.0
```

### Throttle Actions
```python
from lib.car_actions import ThrottleAction

ThrottleAction.FULL      # 1.0
ThrottleAction.HEAVY     # 0.7
ThrottleAction.MODERATE  # 0.5
ThrottleAction.LIGHT     # 0.3
ThrottleAction.COAST     # 0.0
```

### Brake Actions
```python
from lib.car_actions import BrakeAction

BrakeAction.EMERGENCY    # 1.0
BrakeAction.HEAVY        # 0.7
BrakeAction.MODERATE     # 0.5
BrakeAction.LIGHT        # 0.3
BrakeAction.NONE         # 0.0
```

## Programmatic Usage

```python
from multiprocessing import Queue
from lib.car_actions import CarController, SteerAction, ThrottleAction, BrakeAction

# Create queue and controller
queue = Queue()
car = CarController(queue)

# Individual controls
car.steer(SteerAction.LEFT)
car.throttle(ThrottleAction.MODERATE)
car.brake(BrakeAction.LIGHT)

# Combined drive command
car.drive(steer=SteerAction.LEFT, throttle=ThrottleAction.MODERATE)

# Quick actions
car.stop()   # Emergency stop
car.coast()  # Release all controls

# Custom values (0-1 range)
car.steer_custom(-0.3)    # Slight left
car.throttle_custom(0.6)  # 60% throttle
```

## Interactive Commands

When running in interactive mode:

| Command | Action |
|---------|--------|
| `hl`, `l`, `sl` | Hard left, Left, Slight left |
| `st` | Straight |
| `sr`, `r`, `hr` | Slight right, Right, Hard right |
| `tf`, `th`, `tm`, `tl`, `tc` | Throttle: Full, Heavy, Moderate, Light, Coast |
| `be`, `bh`, `bm`, `bl`, `bn` | Brake: Emergency, Heavy, Moderate, Light, None |
| `drive <steer> <throttle>` | Combined command (e.g., `drive l tm`) |
| `stop` | Emergency stop |
| `coast` | Release all controls |
| `go` | Straight + moderate throttle |
| `reset` | Reset simulation |
| `quit` | Exit |

## Command Line Options

```
python sim_bridge.py [OPTIONS]

Options:
  --no-render       Disable 3D rendering (headless)
  --demo            Run automated demo sequence
  --demo-duration   Demo duration in seconds (default: 30)
  --width           Window width (default: 1280)
  --height          Window height (default: 720)
  --simple-map      Use simple straight road
  --fast            Fast mode: 640x480 + simple map
  --turbo           Turbo mode: 320x240 + max performance
  --high-quality    High quality: 1080p, traffic, better lighting
```

## Project Structure

```
car_sim/
├── lib/
│   ├── __init__.py
│   └── car_actions.py    # Enum-based control API
├── sim_bridge.py         # Main simulation bridge
├── requirements.txt
└── README.md
```

## Requirements

- Python 3.10+
- Windows, Linux, or macOS
- GPU recommended for smooth rendering

## License

MIT License
