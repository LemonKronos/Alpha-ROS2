"""
A toy trainner to test pipeline behavior without the need of AI core.
"""

import numpy as np
import time
import threading
import traceback
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.node import Node
from acrobatic_oa.environment import GzEnvironment
from acrobatic_oa.simulation_recovery import SimulationRecovery

from alpha_ai_core.interface import (
    EpisodeConfiguration,
    SpawnCondition, Action, StepResult,
    TaskType,
    Observation, GroundTruth,
    EnvironmentFailure
)

from python_utils.utils import *


MAX_LINEAR_SPEED = 10.0   # m/s, total speed
MAX_ANGULAR_SPEED = 6.0  # rad/s, total rate
MAX_TILT_ANGLE = 1.57    # rad, angle between body z-axis and world z-axis
MAX_WIND = 5.0

HOVER_BIAS_ACTION = (0.060402685, 0.040268456, 0.060402685, 0.040268456, 0.0, 0.0, -1.0, -1.0)

def random_vector(rng: np.random.Generator, max_norm: float) -> np.ndarray:
    """Random direction, magnitude uniform in [0, max_norm]. Total norm never exceeds max_norm."""
    direction = rng.normal(size=3)
    direction /= np.linalg.norm(direction)
    return direction * rng.uniform(0.0, max_norm)

def random_spawn_attitude(rng: np.random.Generator, max_tilt: float) -> list[float]:
    """
    Returns [roll, pitch, yaw] compatible with Rotation.from_euler('xyz', ...).
    Tilt (body z vs world z) is in [0, max_tilt], tilt direction and yaw are uniform over 360 deg.
    """
    tilt = rng.uniform(0.0, max_tilt)
    tilt_azimuth = rng.uniform(0.0, 2.0 * np.pi)
    yaw = rng.uniform(0.0, 2.0 * np.pi)

    tilt_axis = np.array([np.cos(tilt_azimuth), np.sin(tilt_azimuth), 0.0])
    rotation = Rotation.from_euler('z', yaw) * Rotation.from_rotvec(tilt * tilt_axis)
    return rotation.as_euler('xyz').tolist()

def random_spawn_condition(rng: np.random.Generator, position) -> SpawnCondition:
    return SpawnCondition(
        position=list(position), # pyright: ignore[reportArgumentType]
        linear_velocity=random_vector(rng, MAX_LINEAR_SPEED).tolist(),
        angular_velocity=random_vector(rng, MAX_ANGULAR_SPEED).tolist(),
        roll_pitch_yaw=random_spawn_attitude(rng, MAX_TILT_ANGLE), # pyright: ignore[reportArgumentType]
    )

def format_step_result(step_result: StepResult) -> str:
    """Formats a StepResult dataclass into a perfectly aligned text table string."""
    obs: Observation = step_result.observation
    info: GroundTruth = step_result.ground_truth

    # Check spatial boxes
    coarse_status = "Empty (All Zeros)" if np.all(obs.spatial_coarse == 0) else f"Occupied ({np.count_nonzero(obs.spatial_coarse)} active elements)"
    detail_status = "Empty (All Zeros)" if np.all(obs.spatial_detail == 0) else f"Occupied ({np.count_nonzero(obs.spatial_detail)} active elements)"

    # Format arrays compactly with fixed decimal places
    state_str = "[" + ", ".join(f"{x:6.2f}" for x in obs.state) + "]"
    intent_str = "[" + ", ".join(f"{x:5.2f}" for x in obs.intent) + "]"
    pos_str = "[" + ", ".join(f"{x:6.2f}" for x in info.position) + "]"

    # Column widths designed to fit long array strings comfortably
    col1 = 17
    col2 = 76
    total_width = col1 + col2 + 3  

    def make_row(label, val):
        return f"│ {label:<{col1}} │ {val:<{col2}} │"

    top_border = "┌" + "─" * (total_width + 2) + "┐"
    header_sep = "├" + "─" * (total_width + 2) + "┤"
    mid_border = "├" + "─" * (col1 + 2) + "┬" + "─" * (col2 + 2) + "┤"
    data_sep   = "├" + "─" * (col1 + 2) + "┼" + "─" * (col2 + 2) + "┤"
    bot_border = "└" + "─" * (total_width + 2) + "┘"
    
    title_line = f"│ {'STEP RESULT LOG':^{total_width}} │"

    return "\n".join([
        top_border,
        title_line,
        header_sep,
        make_row("Sim Time", f"{info.simulation_time_us} us"),
        make_row("Position (x,y,z)", pos_str),
        make_row("Body Contact", str(info.body_contact)),
        make_row("Propeller Contact", str(info.propeller_contact)),
        data_sep,
        make_row("State", state_str),
        make_row("Intent", intent_str),
        make_row("Spatial Coarse", coarse_status),
        make_row("Spatial Detail", detail_status),
        bot_border
    ])


class ToyTrainer:
    def __init__(self, the_node: Node):
        self.the_node = the_node

        self.gz_environment = GzEnvironment(the_node, HOVER_BIAS_ACTION)
        self.simulation_recovery = SimulationRecovery(the_node, self.gz_environment.world_handling)

        self.step_result: StepResult = None # pyright: ignore[reportAttributeAccessIssue]
        
        self.stop_event = threading.Event()

        self.analyzer = TimeAnalyzer(the_node)


    def _is_stop_requested(self) -> bool:
        return self.stop_event.is_set() or not rclpy.ok()


    def stop(self):
        self.stop_event.set()


    def training_loop(self):
        """Thread entry point. Any error that gets out of here is fatal: log it and shut the node down."""
        try:
            self._run_episodes()
        except Exception:
            if self._is_stop_requested():
                return
            
            self.the_node.get_logger().fatal(f"{RED} Toy trainer stopped:\n{traceback.format_exc()} {RESET}")
            self.the_node.request_shutdown_after_failure() # pyright: ignore[reportAttributeAccessIssue]


    def _run_episodes(self):
        time.sleep(1)
        rng = np.random.default_rng()
        while not self._is_stop_requested():
            try:
                self._run_one_episode(rng)
            except EnvironmentFailure as failure:
                if self._is_stop_requested():
                    return
                
                self.the_node.get_logger().error(f"{RED} Environment failure: {failure} {RESET}")
                if not self.simulation_recovery.handle(failure):
                    raise

                continue
            self.simulation_recovery.report_success()
    

    def _run_one_episode(self, rng: np.random.Generator):
        spawn = random_spawn_condition(rng, position=[0.0, 0.0, 3.0])
        ep_conf = EpisodeConfiguration(
            task=TaskType.HOVER,
            seed=9,
            spawn=spawn,
            wind=random_vector(rng, MAX_WIND), # pyright: ignore[reportArgumentType]
            condition_index=0,
            repeat_index=0,
            episode_index=0
        )
        
        # 1. Reset with timing
        self.analyzer.start_segment("Reset")
        self.step_result = self.gz_environment.reset(episode_config=ep_conf)
        self.analyzer.stop_segment("Reset")
        
        self.the_node.get_logger().info(format_step_result(self.step_result))

        # 2. Step loop with timing (30 steps)
        counter = 0.0
        flip = -1
        for _ in range(0, 300):
            if self._is_stop_requested():
                return
            
            self.analyzer.start_segment("Step")
            if flip > 0 and counter >= 1.0:
                flip = -1
            elif flip < 0 and counter <= -1.0:
                flip = 1

            counter += 0.1 * flip
            # dummy_actions = np.array([counter, counter, counter, counter, counter, counter, -counter, -counter])
            dummy_actions = np.array(HOVER_BIAS_ACTION)

            self.step_result = self.gz_environment.step(Action(values=dummy_actions))
            self.the_node.get_logger().info(format_step_result(self.step_result))
            self.analyzer.stop_segment("Step")
