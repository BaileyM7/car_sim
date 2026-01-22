"""
Enum-based car control infrastructure for driving simulation.
Maps action enums to actual car control commands.

Usage:
    from lib.car_actions import CarController, SteerAction, ThrottleAction, BrakeAction

    queue = Queue()
    car = CarController(queue)

    # Turn left while accelerating
    car.drive(steer=SteerAction.LEFT, throttle=ThrottleAction.MODERATE)

    # Emergency stop
    car.stop()
"""
from enum import Enum, auto
from dataclasses import dataclass
from typing import Optional, List, Tuple, Callable
from multiprocessing import Queue


# ============================================================================
# MESSAGE TYPES (standalone - no external dependencies)
# ============================================================================

class QueueMessageType(Enum):
    CONTROL_COMMAND = auto()


@dataclass
class QueueMessage:
    type: QueueMessageType
    info: str


def control_cmd_gen(cmd: str) -> QueueMessage:
    """Generate a control command message."""
    return QueueMessage(type=QueueMessageType.CONTROL_COMMAND, info=cmd)


# ============================================================================
# ACTION ENUMS
# ============================================================================

class SteerAction(Enum):
    """
    Steering actions for the vehicle.

    In the simulator, NEGATIVE values turn LEFT, POSITIVE values turn RIGHT.
    Values range from -1.0 (hard left) to +1.0 (hard right).
    """
    HARD_LEFT = auto()      # -1.0
    LEFT = auto()           # -0.5
    SLIGHT_LEFT = auto()    # -0.2
    STRAIGHT = auto()       # 0.0
    SLIGHT_RIGHT = auto()   # +0.2
    RIGHT = auto()          # +0.5
    HARD_RIGHT = auto()     # +1.0


class ThrottleAction(Enum):
    """
    Throttle/acceleration actions for the vehicle.

    Values range from 0.0 (no throttle/coast) to 1.0 (full throttle).
    """
    FULL = auto()           # 1.0
    HEAVY = auto()          # 0.7
    MODERATE = auto()       # 0.5
    LIGHT = auto()          # 0.3
    COAST = auto()          # 0.0


class BrakeAction(Enum):
    """
    Braking actions for the vehicle.

    Values range from 0.0 (no brake) to 1.0 (emergency/full brake).
    """
    EMERGENCY = auto()      # 1.0
    HEAVY = auto()          # 0.7
    MODERATE = auto()       # 0.5
    LIGHT = auto()          # 0.3
    NONE = auto()           # 0.0


class CruiseAction(Enum):
    """Cruise control actions."""
    INCREASE_SPEED = auto()   # Increase set speed
    DECREASE_SPEED = auto()   # Decrease set speed
    CANCEL = auto()           # Cancel cruise control
    MAIN_TOGGLE = auto()      # Toggle cruise main button


class SignalAction(Enum):
    """Turn signal/blinker actions."""
    LEFT = auto()    # Left turn signal
    RIGHT = auto()   # Right turn signal
    OFF = auto()     # Turn off signals


class SystemAction(Enum):
    """System-level simulation actions."""
    IGNITION_TOGGLE = auto()  # Toggle ignition on/off
    RESET = auto()            # Reset simulation to initial state
    QUIT = auto()             # Exit simulation


class Maneuver(Enum):
    """Pre-defined composite driving maneuvers."""
    LANE_CHANGE_LEFT = auto()
    LANE_CHANGE_RIGHT = auto()
    U_TURN_LEFT = auto()
    U_TURN_RIGHT = auto()
    EMERGENCY_STOP = auto()
    ACCELERATE_STRAIGHT = auto()
    GENTLE_STOP = auto()


# ============================================================================
# ACTION VALUE MAPPINGS
# ============================================================================

STEER_VALUES: dict[SteerAction, float] = {
    SteerAction.HARD_LEFT: -1.0,
    SteerAction.LEFT: -0.5,
    SteerAction.SLIGHT_LEFT: -0.2,
    SteerAction.STRAIGHT: 0.0,
    SteerAction.SLIGHT_RIGHT: 0.2,
    SteerAction.RIGHT: 0.5,
    SteerAction.HARD_RIGHT: 1.0,
}

THROTTLE_VALUES: dict[ThrottleAction, float] = {
    ThrottleAction.FULL: 1.0,
    ThrottleAction.HEAVY: 0.7,
    ThrottleAction.MODERATE: 0.5,
    ThrottleAction.LIGHT: 0.3,
    ThrottleAction.COAST: 0.0,
}

BRAKE_VALUES: dict[BrakeAction, float] = {
    BrakeAction.EMERGENCY: 1.0,
    BrakeAction.HEAVY: 0.7,
    BrakeAction.MODERATE: 0.5,
    BrakeAction.LIGHT: 0.3,
    BrakeAction.NONE: 0.0,
}

CRUISE_COMMANDS: dict[CruiseAction, str] = {
    CruiseAction.INCREASE_SPEED: "cruise_up",
    CruiseAction.DECREASE_SPEED: "cruise_down",
    CruiseAction.CANCEL: "cruise_cancel",
    CruiseAction.MAIN_TOGGLE: "cruise_main",
}

SIGNAL_COMMANDS: dict[SignalAction, str] = {
    SignalAction.LEFT: "blinker_left",
    SignalAction.RIGHT: "blinker_right",
    SignalAction.OFF: "blinker_off",
}

SYSTEM_COMMANDS: dict[SystemAction, str] = {
    SystemAction.IGNITION_TOGGLE: "ignition",
    SystemAction.RESET: "reset",
    SystemAction.QUIT: "quit",
}


# ============================================================================
# CAR STATE
# ============================================================================

@dataclass
class CarState:
    """
    Represents the current commanded state of the car.

    This tracks what commands have been sent, not necessarily the actual
    vehicle state (which would come from the simulator).
    """
    steer: float = 0.0
    throttle: float = 0.0
    brake: float = 0.0
    left_blinker: bool = False
    right_blinker: bool = False

    def __repr__(self) -> str:
        return (
            f"CarState(steer={self.steer:.2f}, throttle={self.throttle:.2f}, "
            f"brake={self.brake:.2f}, left_blinker={self.left_blinker}, "
            f"right_blinker={self.right_blinker})"
        )


# ============================================================================
# CAR CONTROLLER
# ============================================================================

class CarController:
    """
    High-level car controller that translates enums to simulator commands.

    This controller provides a clean, type-safe API for controlling a vehicle
    in the simulation environment. It accepts enum-based actions and converts
    them to the appropriate queue commands.

    Example:
        from multiprocessing import Queue
        from lib.car_actions import CarController, SteerAction, ThrottleAction

        queue = Queue()
        car = CarController(queue)

        # Turn left while accelerating
        car.steer(SteerAction.LEFT)
        car.throttle(ThrottleAction.MODERATE)

        # Or use combined action
        car.drive(steer=SteerAction.LEFT, throttle=ThrottleAction.MODERATE)

        # Emergency stop
        car.stop()

    Attributes:
        queue: The multiprocessing Queue to send commands to the simulator.
        state: Current commanded CarState (tracks what we've commanded).
    """

    def __init__(self, queue: 'Queue[QueueMessage]'):
        """
        Initialize the car controller.

        Args:
            queue: Multiprocessing Queue connected to the simulator bridge.
        """
        self.queue = queue
        self.state = CarState()

    # -------------------------------------------------------------------------
    # Steering Controls
    # -------------------------------------------------------------------------

    def steer(self, action: SteerAction) -> None:
        """
        Apply a steering action.

        Args:
            action: SteerAction enum value (e.g., SteerAction.LEFT)
        """
        value = STEER_VALUES[action]
        self.state.steer = value
        self.queue.put(control_cmd_gen(f"steer_{value}"))

    def steer_custom(self, value: float) -> None:
        """
        Apply a custom steering value.

        Args:
            value: Steering value from -1.0 (full left) to 1.0 (full right).
        """
        value = max(-1.0, min(1.0, value))
        self.state.steer = value
        self.queue.put(control_cmd_gen(f"steer_{value}"))

    # -------------------------------------------------------------------------
    # Throttle Controls
    # -------------------------------------------------------------------------

    def throttle(self, action: ThrottleAction) -> None:
        """
        Apply a throttle/acceleration action.

        Automatically releases the brake when throttle is applied.

        Args:
            action: ThrottleAction enum value (e.g., ThrottleAction.MODERATE)
        """
        value = THROTTLE_VALUES[action]
        self.state.throttle = value
        self.state.brake = 0.0  # Release brake when accelerating
        self.queue.put(control_cmd_gen(f"throttle_{value}"))

    def throttle_custom(self, value: float) -> None:
        """
        Apply a custom throttle value.

        Args:
            value: Throttle value from 0.0 (no throttle) to 1.0 (full throttle).
        """
        value = max(0.0, min(1.0, value))
        self.state.throttle = value
        self.queue.put(control_cmd_gen(f"throttle_{value}"))

    # -------------------------------------------------------------------------
    # Brake Controls
    # -------------------------------------------------------------------------

    def brake(self, action: BrakeAction) -> None:
        """
        Apply a braking action.

        Automatically releases the throttle when brake is applied.

        Args:
            action: BrakeAction enum value (e.g., BrakeAction.MODERATE)
        """
        value = BRAKE_VALUES[action]
        self.state.brake = value
        self.state.throttle = 0.0  # Release throttle when braking
        self.queue.put(control_cmd_gen(f"brake_{value}"))

    def brake_custom(self, value: float) -> None:
        """
        Apply a custom brake value.

        Args:
            value: Brake value from 0.0 (no brake) to 1.0 (full brake).
        """
        value = max(0.0, min(1.0, value))
        self.state.brake = value
        self.queue.put(control_cmd_gen(f"brake_{value}"))

    # -------------------------------------------------------------------------
    # Combined Actions
    # -------------------------------------------------------------------------

    def drive(self,
              steer: Optional[SteerAction] = None,
              throttle: Optional[ThrottleAction] = None,
              brake: Optional[BrakeAction] = None) -> None:
        """
        Apply multiple control actions simultaneously.

        Args:
            steer: Optional steering action
            throttle: Optional throttle action
            brake: Optional brake action
        """
        if steer is not None:
            self.steer(steer)
        if throttle is not None:
            self.throttle(throttle)
        if brake is not None:
            self.brake(brake)

    def stop(self) -> None:
        """
        Perform an emergency stop.

        Applies full braking, releases throttle, and centers steering.
        """
        self.steer(SteerAction.STRAIGHT)
        self.brake(BrakeAction.EMERGENCY)

    def coast(self) -> None:
        """
        Release all controls and coast.

        Sets throttle and brake to zero, allowing the vehicle to coast freely.
        """
        self.throttle(ThrottleAction.COAST)
        self.brake(BrakeAction.NONE)

    # -------------------------------------------------------------------------
    # Cruise Control
    # -------------------------------------------------------------------------

    def cruise(self, action: CruiseAction) -> None:
        """Apply a cruise control action."""
        cmd = CRUISE_COMMANDS[action]
        self.queue.put(control_cmd_gen(cmd))

    # -------------------------------------------------------------------------
    # Turn Signals
    # -------------------------------------------------------------------------

    def signal(self, action: SignalAction) -> None:
        """Apply a turn signal action."""
        cmd = SIGNAL_COMMANDS[action]
        self.state.left_blinker = (action == SignalAction.LEFT)
        self.state.right_blinker = (action == SignalAction.RIGHT)
        self.queue.put(control_cmd_gen(cmd))

    # -------------------------------------------------------------------------
    # System Actions
    # -------------------------------------------------------------------------

    def system(self, action: SystemAction) -> None:
        """Apply a system-level action."""
        cmd = SYSTEM_COMMANDS[action]
        self.queue.put(control_cmd_gen(cmd))

    def reset(self) -> None:
        """Reset the simulation to initial state."""
        self.state = CarState()
        self.system(SystemAction.RESET)

    def quit(self) -> None:
        """Quit/exit the simulation."""
        self.system(SystemAction.QUIT)

    def ignition(self) -> None:
        """Toggle the ignition on/off."""
        self.system(SystemAction.IGNITION_TOGGLE)


# ============================================================================
# MANEUVER SEQUENCES
# ============================================================================

ManeuverAction = Callable[[CarController], None]
ManeuverSequence = List[Tuple[ManeuverAction, int]]


def get_maneuver_sequence(maneuver: Maneuver,
                          duration_steps: int = 50) -> ManeuverSequence:
    """
    Get the action sequence for a pre-defined maneuver.

    Args:
        maneuver: The Maneuver enum value to execute.
        duration_steps: Duration for variable-length maneuvers (default: 50).

    Returns:
        List of (action_function, steps) tuples.
    """
    sequences: dict[Maneuver, ManeuverSequence] = {
        Maneuver.LANE_CHANGE_LEFT: [
            (lambda c: c.signal(SignalAction.LEFT), 10),
            (lambda c: c.drive(steer=SteerAction.LEFT, throttle=ThrottleAction.MODERATE), 30),
            (lambda c: c.drive(steer=SteerAction.STRAIGHT, throttle=ThrottleAction.MODERATE), 20),
            (lambda c: c.signal(SignalAction.OFF), 1),
        ],
        Maneuver.LANE_CHANGE_RIGHT: [
            (lambda c: c.signal(SignalAction.RIGHT), 10),
            (lambda c: c.drive(steer=SteerAction.RIGHT, throttle=ThrottleAction.MODERATE), 30),
            (lambda c: c.drive(steer=SteerAction.STRAIGHT, throttle=ThrottleAction.MODERATE), 20),
            (lambda c: c.signal(SignalAction.OFF), 1),
        ],
        Maneuver.U_TURN_LEFT: [
            (lambda c: c.signal(SignalAction.LEFT), 10),
            (lambda c: c.drive(steer=SteerAction.HARD_LEFT, throttle=ThrottleAction.LIGHT), 100),
            (lambda c: c.drive(steer=SteerAction.STRAIGHT, throttle=ThrottleAction.MODERATE), 20),
            (lambda c: c.signal(SignalAction.OFF), 1),
        ],
        Maneuver.U_TURN_RIGHT: [
            (lambda c: c.signal(SignalAction.RIGHT), 10),
            (lambda c: c.drive(steer=SteerAction.HARD_RIGHT, throttle=ThrottleAction.LIGHT), 100),
            (lambda c: c.drive(steer=SteerAction.STRAIGHT, throttle=ThrottleAction.MODERATE), 20),
            (lambda c: c.signal(SignalAction.OFF), 1),
        ],
        Maneuver.EMERGENCY_STOP: [
            (lambda c: c.stop(), 50),
        ],
        Maneuver.ACCELERATE_STRAIGHT: [
            (lambda c: c.drive(steer=SteerAction.STRAIGHT, throttle=ThrottleAction.FULL), duration_steps),
        ],
        Maneuver.GENTLE_STOP: [
            (lambda c: c.drive(steer=SteerAction.STRAIGHT, brake=BrakeAction.LIGHT), 20),
            (lambda c: c.drive(steer=SteerAction.STRAIGHT, brake=BrakeAction.MODERATE), 30),
            (lambda c: c.drive(steer=SteerAction.STRAIGHT, brake=BrakeAction.HEAVY), 20),
        ],
    }
    return sequences.get(maneuver, [])


def execute_maneuver(controller: CarController,
                     maneuver: Maneuver,
                     step_delay: float = 0.01,
                     duration_steps: int = 50) -> None:
    """
    Execute a pre-defined maneuver synchronously.

    This function blocks until the entire maneuver is complete.

    Args:
        controller: CarController instance to use.
        maneuver: The Maneuver enum value to execute.
        step_delay: Delay between control steps in seconds (default: 0.01 = 100Hz).
        duration_steps: Duration for variable-length maneuvers.
    """
    import time

    sequence = get_maneuver_sequence(maneuver, duration_steps)
    for action_fn, steps in sequence:
        for _ in range(steps):
            action_fn(controller)
            time.sleep(step_delay)


# ============================================================================
# UTILITY FUNCTIONS
# ============================================================================

def steer_value_to_action(value: float) -> SteerAction:
    """Convert a numeric steering value to the nearest SteerAction enum."""
    closest_action = SteerAction.STRAIGHT
    closest_diff = float('inf')

    for action, enum_value in STEER_VALUES.items():
        diff = abs(value - enum_value)
        if diff < closest_diff:
            closest_diff = diff
            closest_action = action

    return closest_action


def throttle_value_to_action(value: float) -> ThrottleAction:
    """Convert a numeric throttle value to the nearest ThrottleAction enum."""
    closest_action = ThrottleAction.COAST
    closest_diff = float('inf')

    for action, enum_value in THROTTLE_VALUES.items():
        diff = abs(value - enum_value)
        if diff < closest_diff:
            closest_diff = diff
            closest_action = action

    return closest_action


def brake_value_to_action(value: float) -> BrakeAction:
    """Convert a numeric brake value to the nearest BrakeAction enum."""
    closest_action = BrakeAction.NONE
    closest_diff = float('inf')

    for action, enum_value in BRAKE_VALUES.items():
        diff = abs(value - enum_value)
        if diff < closest_diff:
            closest_diff = diff
            closest_action = action

    return closest_action
