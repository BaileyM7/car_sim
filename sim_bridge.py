#!/usr/bin/env python3
"""
MetaDrive Simulation Bridge with Enum-based Car Control API

A standalone driving simulator using MetaDrive with a clean enum-based control API.

Usage:
    # Standard mode (1280x720)
    python sim_bridge.py

    # High quality mode (1080p with traffic)
    python sim_bridge.py --high-quality

    # Run automated demo
    python sim_bridge.py --demo

    # Interactive mode (default)
    python sim_bridge.py
"""
import time
from multiprocessing import Process, Queue, Event

from metadrive.envs.metadrive_env import MetaDriveEnv
from metadrive.component.map.pg_map import MapGenerateMethod

# Import car actions from lib
from lib.car_actions import (
    SteerAction, ThrottleAction, BrakeAction, CruiseAction,
    CarController, QueueMessage, QueueMessageType, control_cmd_gen,
)


# ============================================================================
# MAP CONFIGURATION
# ============================================================================

def straight_block(length):
    return {"id": "S", "pre_block_socket_index": 0, "length": length}


def curve_block(length, angle=45, direction=0):
    return {
        "id": "C",
        "pre_block_socket_index": 0,
        "length": length,
        "radius": length,
        "angle": angle,
        "dir": direction
    }


def create_oval_map(track_size=60):
    """Create an oval track."""
    curve_len = track_size * 2
    return dict(
        type=MapGenerateMethod.PG_MAP_FILE,
        lane_num=2,
        lane_width=4.5,
        config=[
            None,
            straight_block(track_size),
            curve_block(curve_len, 90),
            straight_block(track_size),
            curve_block(curve_len, 90),
            straight_block(track_size),
            curve_block(curve_len, 90),
            straight_block(track_size),
            curve_block(curve_len, 90),
        ]
    )


# ============================================================================
# SIMULATION BRIDGE
# ============================================================================

class SimBridge:
    """
    MetaDrive simulation bridge with enum-based control.

    Accepts control commands via a multiprocessing Queue and translates
    them to MetaDrive environment actions.
    """

    TICKS_PER_FRAME = 5

    def __init__(self, render=True, window_size=(1280, 720), simple_map=False,
                 turbo=False, high_quality=False):
        self.render = render
        self.window_size = window_size
        self.simple_map = simple_map
        self.turbo = turbo
        self.high_quality = high_quality
        self._keep_alive = True
        self.env = None

        # Control state
        self.steer = 0.0
        self.throttle = 0.0
        self.brake = 0.0
        self.ignition = True

    def create_env(self):
        """Create MetaDrive environment."""
        config = dict(
            use_render=self.render,
            vehicle_config=dict(
                enable_reverse=False,
            ),
            # Window and display settings
            window_size=self.window_size,

            # Game rules
            out_of_route_done=False,
            on_continuous_line_done=False,
            traffic_density=0.1 if self.high_quality else 0.0,

            # Physics settings
            decision_repeat=10 if self.turbo else 5,
            physics_world_step_size=0.05 if self.turbo else 0.02,

            # UI settings
            show_logo=False,
            show_fps=True,
            show_interface=True,
            show_interface_navi_mark=True,

            # Visual settings
            show_skybox=True,
            show_terrain=True,

            # Debug - disable for cleaner visuals
            debug_physics_world=False,
            debug_static_world=False,

            # FPS limit
            force_render_fps=30 if self.turbo else 60,
        )

        # High quality visual settings
        if self.high_quality:
            config.update(dict(
                camera_height=1.8,
                camera_dist=8.0,
            ))

        # Map configuration
        if self.simple_map:
            config["map"] = "S"
        else:
            config["map_config"] = create_oval_map()

        return MetaDriveEnv(config)

    def process_command(self, cmd: str):
        """Process a command string from the queue."""
        parts = cmd.split('_')
        cmd_type = parts[0]

        if cmd_type == "steer":
            self.steer = float(parts[1])
        elif cmd_type == "throttle":
            self.throttle = float(parts[1])
            self.brake = 0.0
        elif cmd_type == "brake":
            self.brake = float(parts[1])
            self.throttle = 0.0
        elif cmd_type == "cruise":
            print(f"Cruise: {parts[1]}")
        elif cmd_type == "blinker":
            print(f"Blinker: {parts[1]}")
        elif cmd_type == "ignition":
            self.ignition = not self.ignition
            print(f"Ignition: {self.ignition}")
        elif cmd_type == "reset":
            return "reset"
        elif cmd_type == "quit":
            return "quit"

        return None

    def get_action(self):
        """Get the current action for the environment."""
        if self.brake > 0:
            accel = -self.brake
        else:
            accel = self.throttle
        return [self.steer, accel]

    def run(self, queue: Queue, ready_event=None):
        """Main simulation loop."""
        print("\n" + "=" * 60)
        print("Car Simulation Bridge")
        print("=" * 60)
        print("\nInitializing environment (this may take a moment)...")
        print(f"Window size: {self.window_size}")
        print(f"Map: {'simple straight' if self.simple_map else 'oval track'}")
        print(f"Quality: {'HIGH' if self.high_quality else 'standard'}")

        self.env = self.create_env()
        reset_result = self.env.reset()
        if isinstance(reset_result, tuple):
            obs = reset_result[0]
        else:
            obs = reset_result

        print("\n*** Environment ready! ***")
        print(f"Render mode: {'enabled' if self.render else 'disabled'}")
        print("\nWaiting for commands from queue...")
        print()

        # Signal that we're ready
        if ready_event is not None:
            ready_event.set()

        step = 0

        try:
            while self._keep_alive:
                # Process all pending commands
                while not queue.empty():
                    try:
                        msg = queue.get_nowait()
                        if msg.type == QueueMessageType.CONTROL_COMMAND:
                            result = self.process_command(msg.info)
                            if result == "quit":
                                self._keep_alive = False
                                break
                            elif result == "reset":
                                obs = self.env.reset()
                                if isinstance(obs, tuple):
                                    obs = obs[0]
                                self.steer = 0.0
                                self.throttle = 0.0
                                self.brake = 0.0
                                print("Reset!")
                    except:
                        break

                if not self._keep_alive:
                    break

                # Step simulation
                action = self.get_action()
                step_result = self.env.step(action)
                if len(step_result) == 4:
                    obs, reward, done, info = step_result
                    terminated = done
                    truncated = False
                else:
                    obs, reward, terminated, truncated, info = step_result

                # Get vehicle info
                vehicle = self.env.vehicle
                speed = vehicle.speed_km_h if hasattr(vehicle, 'speed_km_h') else 0

                # Print status periodically
                if step % (500 if self.turbo else 100) == 0:
                    print(f"Step {step}: Speed={speed:.1f} km/h, "
                          f"Steer={self.steer:+.2f}, "
                          f"Throttle={self.throttle:.2f}, "
                          f"Brake={self.brake:.2f}")

                step += 1

                # Handle termination
                if terminated or truncated:
                    print("Episode ended, resetting...")
                    obs = self.env.reset()
                    if isinstance(obs, tuple):
                        obs = obs[0]
                    self.steer = 0.0
                    self.throttle = 0.0
                    self.brake = 0.0

                # Control loop timing
                if not self.turbo:
                    time.sleep(0.01)

        except KeyboardInterrupt:
            print("\nInterrupted!")
        finally:
            if self.env:
                self.env.close()
            print("Bridge closed.")

    def shutdown(self):
        self._keep_alive = False


def bridge_process(queue: Queue, render: bool, window_size: tuple,
                   simple_map: bool, turbo: bool, high_quality: bool = False,
                   ready_event=None):
    """Run bridge in a separate process."""
    bridge = SimBridge(render=render, window_size=window_size,
                       simple_map=simple_map, turbo=turbo, high_quality=high_quality)
    bridge.run(queue, ready_event)


# ============================================================================
# INTERACTIVE MODE
# ============================================================================

def run_interactive(queue: Queue):
    """Interactive control loop using car_actions API."""
    car = CarController(queue)

    print("\n" + "=" * 60)
    print("Interactive Control - car_actions API")
    print("=" * 60)
    print("\nSteering Commands (car.steer):")
    print("  hl - HARD_LEFT      l  - LEFT       sl - SLIGHT_LEFT")
    print("  st - STRAIGHT")
    print("  sr - SLIGHT_RIGHT   r  - RIGHT      hr - HARD_RIGHT")
    print("\nThrottle Commands (car.throttle):")
    print("  tf - FULL    th - HEAVY    tm - MODERATE    tl - LIGHT    tc - COAST")
    print("\nBrake Commands (car.brake):")
    print("  be - EMERGENCY    bh - HEAVY    bm - MODERATE    bl - LIGHT    bn - NONE")
    print("\nCombined Drive (car.drive):")
    print("  drive <steer> <throttle>  - e.g., 'drive l tm' = LEFT + MODERATE")
    print("\nQuick Actions:")
    print("  stop  - Emergency stop")
    print("  coast - Release all controls")
    print("  go    - STRAIGHT + MODERATE throttle")
    print("\nSystem:")
    print("  reset - Reset simulation")
    print("  quit  - Exit")
    print("=" * 60)
    print()

    STEER_MAP = {
        'hl': SteerAction.HARD_LEFT, 'l': SteerAction.LEFT, 'sl': SteerAction.SLIGHT_LEFT,
        'st': SteerAction.STRAIGHT,
        'sr': SteerAction.SLIGHT_RIGHT, 'r': SteerAction.RIGHT, 'hr': SteerAction.HARD_RIGHT,
    }
    THROTTLE_MAP = {
        'tf': ThrottleAction.FULL, 'th': ThrottleAction.HEAVY, 'tm': ThrottleAction.MODERATE,
        'tl': ThrottleAction.LIGHT, 'tc': ThrottleAction.COAST,
    }
    BRAKE_MAP = {
        'be': BrakeAction.EMERGENCY, 'bh': BrakeAction.HEAVY, 'bm': BrakeAction.MODERATE,
        'bl': BrakeAction.LIGHT, 'bn': BrakeAction.NONE,
    }

    while True:
        try:
            cmd = input(">>> ").strip().lower()
            if not cmd:
                continue

            parts = cmd.split()

            # Quick actions
            if cmd == "stop":
                car.stop()
                print("EMERGENCY STOP!")
            elif cmd == "coast":
                car.coast()
                print("Coasting...")
            elif cmd == "go":
                car.drive(steer=SteerAction.STRAIGHT, throttle=ThrottleAction.MODERATE)
                print("Going straight at moderate speed")
            elif cmd == "reset":
                car.reset()
                print("Resetting...")
            elif cmd == "quit" or cmd == "q" or cmd == "exit":
                car.quit()
                print("Quitting...")
                break

            # Steering
            elif cmd in STEER_MAP:
                action = STEER_MAP[cmd]
                car.steer(action)
                print(f"Steering: {action.name}")

            # Throttle
            elif cmd in THROTTLE_MAP:
                action = THROTTLE_MAP[cmd]
                car.throttle(action)
                print(f"Throttle: {action.name}")

            # Brake
            elif cmd in BRAKE_MAP:
                action = BRAKE_MAP[cmd]
                car.brake(action)
                print(f"Brake: {action.name}")

            # Combined drive command
            elif parts[0] == "drive" and len(parts) >= 2:
                steer_action = STEER_MAP.get(parts[1]) if len(parts) > 1 else None
                throttle_action = THROTTLE_MAP.get(parts[2]) if len(parts) > 2 else None
                brake_action = BRAKE_MAP.get(parts[3]) if len(parts) > 3 else None
                car.drive(steer=steer_action, throttle=throttle_action, brake=brake_action)
                actions = []
                if steer_action:
                    actions.append(f"Steer={steer_action.name}")
                if throttle_action:
                    actions.append(f"Throttle={throttle_action.name}")
                if brake_action:
                    actions.append(f"Brake={brake_action.name}")
                print(f"Drive: {', '.join(actions)}")

            else:
                print(f"Unknown command: {cmd}")

        except EOFError:
            break
        except KeyboardInterrupt:
            print("\nExiting...")
            car.quit()
            break


# ============================================================================
# DEMO MODE
# ============================================================================

def run_demo(queue: Queue, duration: float = 30.0):
    """Run automated demo sequence."""
    print("\n" + "=" * 60)
    print("Running Demo Sequence")
    print("=" * 60)

    STEER_VALUES = {
        SteerAction.STRAIGHT: 0.0,
        SteerAction.LEFT: -0.5,
        SteerAction.RIGHT: 0.5,
        SteerAction.HARD_LEFT: -1.0,
        SteerAction.HARD_RIGHT: 1.0,
    }

    # Phases: (name, steer_action, throttle_value, brake_value, duration)
    phases = [
        ("Accelerating straight", SteerAction.STRAIGHT, 0.8, 0.0, 5.0),
        ("Turning left", SteerAction.LEFT, 0.6, 0.0, 5.0),
        ("Straightening", SteerAction.STRAIGHT, 0.7, 0.0, 4.0),
        ("Turning right", SteerAction.RIGHT, 0.6, 0.0, 5.0),
        ("Full speed!", SteerAction.STRAIGHT, 1.0, 0.0, 5.0),
        ("Braking", SteerAction.STRAIGHT, 0.0, 0.8, 4.0),
    ]

    # Wait for environment to stabilize
    print("\nWaiting 5 seconds for environment to stabilize...")
    for i in range(5, 0, -1):
        print(f"  {i}...")
        time.sleep(1)
    print("Starting demo!\n")

    start_time = time.time()
    phase_idx = 0
    phase_start_time = time.time()
    phase_name, steer_action, throttle, brake, phase_duration = phases[0]
    print(f"\n[0.0s] {phase_name}")

    try:
        while time.time() - start_time < duration:
            # Check if phase is complete
            if time.time() - phase_start_time >= phase_duration:
                phase_idx += 1
                if phase_idx >= len(phases):
                    phase_idx = 0
                phase_start_time = time.time()
                phase_name, steer_action, throttle, brake, phase_duration = phases[phase_idx % len(phases)]
                print(f"\n[{time.time() - start_time:.1f}s] {phase_name}")

            # Send commands
            steer_val = STEER_VALUES.get(steer_action, 0.0)
            queue.put(control_cmd_gen(f"steer_{steer_val}"))
            if brake > 0:
                queue.put(control_cmd_gen(f"brake_{brake}"))
            else:
                queue.put(control_cmd_gen(f"throttle_{throttle}"))
            time.sleep(0.1)

    except KeyboardInterrupt:
        print("\nDemo interrupted!")

    print("\nDemo complete!")
    queue.put(control_cmd_gen("steer_0.0"))
    queue.put(control_cmd_gen("brake_1.0"))


# ============================================================================
# MAIN
# ============================================================================

def main():
    import argparse
    parser = argparse.ArgumentParser(description="Car Simulation with Enum-based Control API")
    parser.add_argument("--no-render", action="store_true", help="Disable 3D rendering")
    parser.add_argument("--demo", action="store_true", help="Run automated demo")
    parser.add_argument("--demo-duration", type=float, default=30.0, help="Demo duration in seconds")
    parser.add_argument("--api", action="store_true", help="Run API server mode (expose via HTTP)")
    parser.add_argument("--width", type=int, default=1280, help="Window width (default: 1280)")
    parser.add_argument("--height", type=int, default=720, help="Window height (default: 720)")
    parser.add_argument("--simple-map", action="store_true", help="Use simple straight road")
    parser.add_argument("--fast", action="store_true", help="Fast mode: 640x480 + simple map")
    parser.add_argument("--turbo", action="store_true", help="Turbo mode: 320x240 + max performance")
    parser.add_argument("--high-quality", action="store_true", help="High quality: 1080p, traffic")
    args = parser.parse_args()

    # Mode overrides
    high_quality = False
    if args.turbo:
        window_size = (320, 240)
        simple_map = True
        turbo = True
    elif args.fast:
        window_size = (640, 480)
        simple_map = True
        turbo = False
    elif args.high_quality:
        window_size = (1920, 1080)
        simple_map = False
        turbo = False
        high_quality = True
    else:
        window_size = (args.width, args.height)
        simple_map = args.simple_map
        turbo = False

    queue = Queue()
    ready_event = Event()

    # Start bridge process
    render = not args.no_render
    bridge_proc = Process(
        target=bridge_process,
        args=(queue, render, window_size, simple_map, turbo, high_quality, ready_event)
    )
    bridge_proc.start()

    # Wait for bridge to be ready
    print("Waiting for MetaDrive to initialize...")
    if not ready_event.wait(timeout=60):
        print("ERROR: Bridge failed to initialize within 60 seconds")
        bridge_proc.terminate()
        return

    print("Bridge ready! Starting control...\n")
    time.sleep(0.5)

    try:
        if args.api:
            from api_server import run_api_server
            run_api_server(queue)
        elif args.demo:
            run_demo(queue, args.demo_duration)
        else:
            run_interactive(queue)
    finally:
        # Send quit and wait
        queue.put(QueueMessage(QueueMessageType.CONTROL_COMMAND, "quit"))
        bridge_proc.join(timeout=5)
        if bridge_proc.is_alive():
            bridge_proc.terminate()


if __name__ == "__main__":
    main()
