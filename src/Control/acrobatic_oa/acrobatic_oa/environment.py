"""
Wrapper for the AI core environment
"""

import threading
import time
from dataclasses import dataclass
from collections.abc import Sequence

import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, qos_profile_system_default
from nav_msgs.msg import Odometry
from alpha_msgs.msg import FusePerception, ContactSensor
from acrobatic_oa.world_handling import WorldHandling
from alpha_ai_core.interface import (
    Action, EpisodeConfiguration, StepResult,
    TaskType, FloatArray, Observation, GroundTruth,
    EnvironmentFailure
)
from python_utils.utils import *

# Timing
CONTROL_STEP_NANOSECONDS = round(Clock.LOOP_CYCLE_FAST_NANOSEC)
STAMP_TOLERANCE_NANOSECONDS = CONTROL_STEP_NANOSECONDS // 2

#: Reset warm-up. Fixed in the wrapper, so training, evaluation and the PX4 baseline see the same start.
WARM_UP_STEP_COUNT = 3 # These number of start frame will be ignored by the Observation
# Oldest accepted fuse perception, in control steps behind the expected stamp (the training pipeline latency is 2 to 3)
FUSE_PERCEPTION_MAXIMUM_AGE_STEPS = 3

# Waiting policy, timeouts are WALL-CLOCK seconds (the simulation is paused while we wait)
STEP_WAIT_TIMEOUT_SECONDS = 0.5
RESET_WAIT_TIMEOUT_SECONDS = 1.0
MAXIMUM_CONSECUTIVE_MISSES_PER_STEP = 2
MAXIMUM_CONSECUTIVE_MISSES_AT_RESET = 0
RESET_MAXIMUM_ATTEMPTS = 3
PIPELINE_CONNECTION_TIMEOUT_SECONDS = 2.0

ACTION_VALUE_COUNT = 8

SOURCE_FUSE_PERCEPTION = "fuse_perception"
SOURCE_GROUND_TRUTH = "ground_truth"

MINIMUM_QUATERNION_NORM = 1e-6


def stamp_to_nanoseconds(stamp) -> int:
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@dataclass(frozen=True)
class TimedMessage:
    message: object
    stamp_nanoseconds: int


class WorldServiceFailure(EnvironmentFailure):
    """A Gazebo world call failed or timed out: Gazebo is down, hung or unreachable."""

class ObservationTimeoutFailure(EnvironmentFailure):
    """World calls work but the pipeline did not deliver the observation: a pipeline node is down or stuck."""

class PhysicsInvalidFailure(EnvironmentFailure):
    """The observation/ground truth holds NaN or infinity: the physics most likely diverged. A plain reset fixes it."""

class PipelineNodeMissingFailure(EnvironmentFailure):
    """A node the episode depends on is not connected, so the episode would silently be wrong."""

class ObservationSnapshot:
    """
    Thread-safe box between the ROS callbacks (spin thread) and the training thread.

    Keeps the latest message of every required source. The training thread blocks until every
    source holds a message stamped for the step we just took, then reads them all at once.
    """
    def __init__(self, source_names: list[str], maximum_age_nanoseconds: dict[str, int]):
        if set(maximum_age_nanoseconds) != set(source_names):
            raise ValueError("maximum_age_nanoseconds needs exactly one entry per source")
        
        self.source_names = list(source_names)
        self.maximum_age_nanoseconds = dict(maximum_age_nanoseconds)
        self.condition = threading.Condition()
        self.latest_messages: dict[str, TimedMessage | None] = {name: None for name in self.source_names}
        self.consecutive_misses: dict[str, int] = {name: 0 for name in self.source_names}

    def store(self, source_name: str, message) -> None:
        timed_message = TimedMessage(message, stamp_to_nanoseconds(message.header.stamp))
        with self.condition:
            self.latest_messages[source_name] = timed_message
            self.condition.notify_all()

    def clear(self) -> None:
        with self.condition:
            for source_name in self.source_names:
                self.latest_messages[source_name] = None
                self.consecutive_misses[source_name] = 0

    def _is_matching(self, source_name: str, expected_stamp_nanoseconds: int) -> bool:
        """The caller must hold the condition lock."""
        timed_message = self.latest_messages[source_name]
        if timed_message is None:
            return False
        # Age = how many nanoseconds the message is behind the expected stamp. A message stamped AFTER the
        # expected time (beyond a small tolerance) is never fresh: it comes from the previous episode's clock.
        age_nanoseconds = expected_stamp_nanoseconds - timed_message.stamp_nanoseconds
        return -STAMP_TOLERANCE_NANOSECONDS <= age_nanoseconds <= self.maximum_age_nanoseconds[source_name]

    def wait_for_sources(
        self, source_names: list[str], expected_stamp_nanoseconds: int, timeout_seconds: float
    ) -> None:
        """Waits (wall clock) until the named sources are fresh. Used by the warm-up, which needs no fuse perception."""
        with self.condition:
            arrived = self.condition.wait_for(
                lambda: all(self._is_matching(name, expected_stamp_nanoseconds) for name in source_names),
                timeout_seconds
            )
            if not arrived:
                missing_names = [
                    name for name in source_names if not self._is_matching(name, expected_stamp_nanoseconds)
                ]
                raise ObservationTimeoutFailure(
                    f"Warm-up: {missing_names} not fresh for expected stamp {expected_stamp_nanoseconds} ns"
                )

    def wait_and_collect(
        self,
        expected_stamp_nanoseconds: int,
        timeout_seconds: float,
        maximum_consecutive_misses: int
    ) -> tuple[dict[str, TimedMessage], list[str]]:
        """
        Wait (wall clock) until every source has a message stamped for the expected simulation time.

        A source that did not arrive in time is a "miss": its previous message is reused, unless it
        has missed more than maximum_consecutive_misses times in a row or has no previous message.
        Raises ObservationTimeoutFailure in that case.

        Returns the collected messages and the names of the sources that were reused (missed).
        """
        with self.condition:
            self.condition.wait_for(
                lambda: all(self._is_matching(name, expected_stamp_nanoseconds) for name in self.source_names),
                timeout_seconds
            )

            collected_messages: dict[str, TimedMessage] = {}
            missed_source_names: list[str] = []
            failure_descriptions: list[str] = []

            for source_name in self.source_names:
                timed_message = self.latest_messages[source_name]

                if self._is_matching(source_name, expected_stamp_nanoseconds):
                    self.consecutive_misses[source_name] = 0
                    collected_messages[source_name] = timed_message # pyright: ignore[reportArgumentType]
                    continue

                self.consecutive_misses[source_name] += 1
                missed_source_names.append(source_name)

                too_many_misses = self.consecutive_misses[source_name] > maximum_consecutive_misses
                is_from_future = (
                    timed_message is not None
                    and timed_message.stamp_nanoseconds > expected_stamp_nanoseconds + STAMP_TOLERANCE_NANOSECONDS
                )
                if too_many_misses or timed_message is None or is_from_future:
                    latest_stamp = "none" if timed_message is None else timed_message.stamp_nanoseconds
                    failure_descriptions.append(
                        f"{source_name}: expected stamp {expected_stamp_nanoseconds} ns, "
                        f"latest stamp {latest_stamp} ns, "
                        f"consecutive misses {self.consecutive_misses[source_name]}"
                    )
                else:
                    collected_messages[source_name] = timed_message

            if failure_descriptions:
                raise ObservationTimeoutFailure("Observation not ready: " + "; ".join(failure_descriptions))

            return collected_messages, missed_source_names

class GzEnvironment:
    """
    This is the concrete class for the AI_core environment protocol
    """
    def __init__(self, the_node: Node, warm_up_action: Sequence[float]):
        self.the_node = the_node
        self.world_handling = WorldHandling(the_node)

        # The command held during the reset warm-up (the AI core's initial_action, a roughly hovering command)
        self.warm_up_action = np.asarray(warm_up_action, dtype=np.float32)
        if (
            self.warm_up_action.shape != (ACTION_VALUE_COUNT,)
            or not np.all(np.isfinite(self.warm_up_action))
            or np.any(np.abs(self.warm_up_action) > 1.0)
        ):
            raise ValueError(f"warm_up_action must be {ACTION_VALUE_COUNT} numbers in [-1, 1], got {warm_up_action}")

        self.body_contact = False
        self.propeller_contact = False

        # Simulation time we expect the next observation to be stamped with (nanoseconds since reset)
        self.expected_stamp_nanoseconds = 0

        self.observation_snapshot = ObservationSnapshot(
            [SOURCE_FUSE_PERCEPTION, SOURCE_GROUND_TRUTH],
            maximum_age_nanoseconds={
                SOURCE_FUSE_PERCEPTION: FUSE_PERCEPTION_MAXIMUM_AGE_STEPS * CONTROL_STEP_NANOSECONDS,
                SOURCE_GROUND_TRUTH: STAMP_TOLERANCE_NANOSECONDS,   # unchanged behavior: no pipeline between Gazebo and it
            },
        )

        #: Subscribers
        self.SUB_fuse_perception = self.the_node.create_subscription(
            FusePerception,
            Topic.FUSE_PERCEPTION,
            lambda message: self.observation_snapshot.store(SOURCE_FUSE_PERCEPTION, message),
            qos_profile_sensor_data
        )

        self.SUB_ground_truth = self.the_node.create_subscription(
            Odometry,
            Topic.DRONE_ODOMETRY,
            lambda message: self.observation_snapshot.store(SOURCE_GROUND_TRUTH, message),
            qos_profile_system_default
        )

        self.drone_contact = self.the_node.create_subscription(
            ContactSensor,
            Topic.CONTACT_PARSER,
            self.drone_contact_callback,
            qos_profile_sensor_data
        )


    def drone_contact_callback(self, msg: ContactSensor):
        self.body_contact = msg.bearable_contact
        self.propeller_contact = msg.critical_contact


    @staticmethod
    def _require(succeeded: bool, description: str) -> None:
        if not succeeded:
            raise WorldServiceFailure(f"Failed to {description}")


    def _collect_step_result(self, timeout_seconds: float, maximum_consecutive_misses: int) -> StepResult:
        timed_messages, missed_source_names = self.observation_snapshot.wait_and_collect(
            self.expected_stamp_nanoseconds, timeout_seconds, maximum_consecutive_misses
        )
        if missed_source_names:
            self.the_node.get_logger().warn(f"{YELLOW} Reused previous message of: {missed_source_names} {RESET}")

        fuse_state: FusePerception = timed_messages[SOURCE_FUSE_PERCEPTION].message # pyright: ignore[reportAssignmentType]
        ground_truth: Odometry = timed_messages[SOURCE_GROUND_TRUTH].message # pyright: ignore[reportAssignmentType]

        # fuse_lag_steps = (
        #     self.expected_stamp_nanoseconds - timed_messages[SOURCE_FUSE_PERCEPTION].stamp_nanoseconds
        # ) / CONTROL_STEP_NANOSECONDS
        # self.the_node.get_logger().debug(f"Fuse perception lag: {fuse_lag_steps:.1f} step(s)")

        #: Observation from Fuse Perception
        #TODO this is for Hover only 
        intent: FloatArray = np.zeros(6, dtype=np.float32)

        quaternion = np.asarray(fuse_state.quaternion_wxyz, dtype=np.float64)
        if not np.all(np.isfinite(quaternion)) or np.linalg.norm(quaternion) < MINIMUM_QUATERNION_NORM:
            raise PhysicsInvalidFailure(f"Observation quaternion is not valid yet: {quaternion}")
        rotation = Rotation.from_quat(quaternion, scalar_first=True)
        
        gravity_norm = np.asarray(-rotation.as_matrix()[2, :], dtype=np.float32)

        velocity_linear_norm = np.asarray(fuse_state.velocity_flu, dtype=np.float32) / Physics.Drone.REF_LINEAR_VELOCITY
        velocity_angular_norm = np.asarray(fuse_state.sweep_flu, dtype=np.float32) / Physics.Drone.REF_ANGULAR_VELOCITY

        #TODO need actual sampling logic later 
        spatial_coarse = np.zeros((2, 12, 12, 12), dtype=np.float32)
        spatial_detail = np.zeros((3, 12, 12, 12), dtype=np.float32)

        state = np.concatenate((velocity_linear_norm, velocity_angular_norm, gravity_norm), dtype=np.float32)
        if not np.all(np.isfinite(state)):
            raise PhysicsInvalidFailure(f"Observation is not finite: state={state}")

        #: Ground Truth information
        truth_position: FloatArray = np.array(
            [
                ground_truth.pose.pose.position.x,
                ground_truth.pose.pose.position.y,
                ground_truth.pose.pose.position.z
            ],
            dtype=np.float32
        )

        truth_quaternion = np.asarray(
            [
                ground_truth.pose.pose.orientation.w,
                ground_truth.pose.pose.orientation.x,
                ground_truth.pose.pose.orientation.y,
                ground_truth.pose.pose.orientation.z
            ],
            dtype=np.float64
        )

        if not np.all(np.isfinite(truth_quaternion)) or np.linalg.norm(truth_quaternion) < MINIMUM_QUATERNION_NORM:
            raise PhysicsInvalidFailure(f"Ground truth quaternion is not valid yet: {truth_quaternion}")
        
        truth_rotation = Rotation.from_quat(truth_quaternion, scalar_first=True)
        truth_gravity_norm = np.asarray(-truth_rotation.as_matrix()[2, :], dtype=np.float32)

        truth_velocity_linear_norm = np.asarray(
            [
                ground_truth.twist.twist.linear.x,
                ground_truth.twist.twist.linear.y,
                ground_truth.twist.twist.linear.z
            ],
            dtype=np.float32
        ) / Physics.Drone.REF_LINEAR_VELOCITY

        truth_velocity_angular_norm = np.asarray(
            [
                ground_truth.twist.twist.angular.x,
                ground_truth.twist.twist.angular.y,
                ground_truth.twist.twist.angular.z
            ],
            dtype=np.float32
        ) / Physics.Drone.REF_ANGULAR_VELOCITY

        truth_state = np.concatenate((truth_velocity_linear_norm, truth_velocity_angular_norm, truth_gravity_norm), dtype=np.float32)
        if not (np.all(np.isfinite(truth_state)) and np.all(np.isfinite(truth_position))):
            raise PhysicsInvalidFailure(f"Ground truth is not finite: state={truth_state}, position={truth_position}")

        #: Exact by construction, and unaffected by a tolerated missed message
        simulation_time_us: int = self.expected_stamp_nanoseconds // 1_000

        return StepResult(
            Observation(
                state=state,
                intent=intent,
                spatial_coarse=spatial_coarse,
                spatial_detail=spatial_detail
            ),
            GroundTruth(
                position=truth_position,
                state=truth_state,
                body_contact=self.body_contact,
                propeller_contact=self.propeller_contact,
                simulation_time_us=simulation_time_us
            )
        )
    

    def reset(self, episode_config: EpisodeConfiguration) -> StepResult:
        if episode_config.task != TaskType.HOVER:
            #TODO later
            raise NotImplementedError("Task has not been implemented yet")

        last_failure: EnvironmentFailure | None = None
        for attempt_number in range(1, RESET_MAXIMUM_ATTEMPTS + 1):
            try:
                return self._attempt_reset(episode_config)
            except EnvironmentFailure as failure:
                if not rclpy.ok():
                    raise
                last_failure = failure
                self.the_node.get_logger().warn(
                    f"{YELLOW} Reset attempt {attempt_number}/{RESET_MAXIMUM_ATTEMPTS} failed: {failure} {RESET}"
                )

        self.the_node.get_logger().error(f"Reset failed {RESET_MAXIMUM_ATTEMPTS} times")
        raise last_failure # pyright: ignore[reportGeneralTypeIssues]


    def _require_pipeline_connected(self) -> None:
        """
        Fail loudly when nobody receives our actions or nobody publishes contacts.
        Waits a short wall-clock time first, because discovery lags right after a pipeline restart.
        """
        deadline = time.monotonic() + PIPELINE_CONNECTION_TIMEOUT_SECONDS
        while True:
            if self.the_node.PUB_acrobatic.get_subscription_count() == 0: # pyright: ignore[reportAttributeAccessIssue]
                missing_description = "nobody subscribes to the action topic (finalize_control down?)"
            elif self.drone_contact.get_publisher_count() == 0:
                missing_description = "nobody publishes contacts (contact_parser down?)"
            else:
                return

            if time.monotonic() >= deadline:
                raise PipelineNodeMissingFailure(f"Pipeline not connected: {missing_description}")
            time.sleep(0.05)


    def _attempt_reset(self, episode_config: EpisodeConfiguration) -> StepResult:
        #: Ensure the pipeline is running
        self._require_pipeline_connected()

        spawn = episode_config.spawn

        #: Reset world
        self._require(self.world_handling.pause(), "pause the world")
        self._require(self.world_handling.reset_all(episode_config.seed), "reset the world")
        self.expected_stamp_nanoseconds = 0

        #: Hover-bias actuators, so no command from the previous episode is acting
        self.the_node.publish_action(self.warm_up_action) # pyright: ignore[reportAttributeAccessIssue]

        #: Set spawn condition
        # Pose
        rotation = Rotation.from_euler('xyz', spawn.roll_pitch_yaw) # pyright: ignore[reportOptionalMemberAccess]
        qx, qy, qz, qw = rotation.as_quat()

        self._require(
            self.world_handling.teleport_drone(
                spawn.position[0], spawn.position[1], spawn.position[2], # pyright: ignore[reportOptionalMemberAccess]
                qw, qx, qy, qz
            ),
            "teleport the drone"
        )

        # Velocity -> force and torque
        rotation_matrix = rotation.as_matrix()
        inertia = rotation_matrix @ Drone.INERTIA @ rotation_matrix.T
        linear_velocity = np.array(spawn.linear_velocity) # pyright: ignore[reportOptionalMemberAccess]
        angular_velocity = np.array(spawn.angular_velocity) # pyright: ignore[reportOptionalMemberAccess]
        force = Drone.MASS * linear_velocity / Physics.STEP_SIZE
        torque = (inertia @ angular_velocity) / Physics.STEP_SIZE
        self._require(self.world_handling.set_drone_wrench(*force, *torque), "apply the spawn wrench")

        #: Wind condition
        self._require(self.world_handling.set_wind(*episode_config.wind), "set epsisode wind")

        #: More Difficulty handling
        #TODO later

        #: Warm-up. The observation is only recorded after it.
        self._run_warm_up()

        return self._collect_step_result(RESET_WAIT_TIMEOUT_SECONDS, MAXIMUM_CONSECUTIVE_MISSES_AT_RESET)
    
    def _run_warm_up(self) -> None:
        """
        Steps the world WARM_UP_STEP_COUNT times with the warm-up action, one control step at a time, so the
        pipeline gets wall time between sim ticks. Nothing is recorded here: the agent's episode starts after it.
        Only ground truth is awaited. Fuse perception is allowed to lag, and it is the first observation after
        the warm-up that has to find it fresh.
        """
        # Anything cached from the previous episode must not leak in.
        self.observation_snapshot.clear()
        self.body_contact = False
        self.propeller_contact = False

        for _ in range(WARM_UP_STEP_COUNT):
            self.the_node.publish_action(self.warm_up_action) # pyright: ignore[reportAttributeAccessIssue]
            self._require(self.world_handling.step(), "step the world during the warm-up")
            self.expected_stamp_nanoseconds += CONTROL_STEP_NANOSECONDS
            self.observation_snapshot.wait_for_sources(
                [SOURCE_GROUND_TRUTH], self.expected_stamp_nanoseconds, STEP_WAIT_TIMEOUT_SECONDS
            )

    def step(self, action: Action) -> StepResult:
        #: Ensure the pipeline is running
        self._require_pipeline_connected()

        #: Step action
        self.the_node.publish_action(action.values) # pyright: ignore[reportAttributeAccessIssue]
        self._require(self.world_handling.step(), "step the world")
        self.expected_stamp_nanoseconds += CONTROL_STEP_NANOSECONDS

        return self._collect_step_result(STEP_WAIT_TIMEOUT_SECONDS, MAXIMUM_CONSECUTIVE_MISSES_PER_STEP)
        




    