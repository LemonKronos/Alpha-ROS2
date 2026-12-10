"""
The parallel worker: runs the simulator for a learner in another process.

Like RealTrainer, this file only connects existing pieces:
    GzEnvironment, SimulationRecovery, RecoveringEnvironment   (acrobatic_oa)  the simulator side, same as in training
    WorkerClient                                                (alpha_ai_core) rollouts into the learner's shared memory

Start the learner first (or after: the worker waits for it). Instance number, ROS domain and Gazebo partition belong
to the simulation scripts. The AI core only needs the run `name` in the TOML to find the learner.
"""

import threading
import traceback

import rclpy
from rclpy.node import Node

from alpha_ai_core.configuration import load_configuration
from alpha_ai_core.distributed.worker_client import WorkerClient

from acrobatic_oa.environment import GzEnvironment
from acrobatic_oa.recovering_environment import RecoveringEnvironment, TrainingStopRequested
from acrobatic_oa.simulation_recovery import SimulationRecovery

from python_utils.utils import *


CONFIGURATION_PATH: str = Path.Dynamic.ACROBATIC_OA_AI_CONFIG().get()
STARTUP_DELAY_SECONDS = 1.0


class ParallelWorker:
    def __init__(self, the_node: Node):
        self.the_node = the_node

        self.stop_event = threading.Event()
        self.analyzer = TimeAnalyzer(the_node)

        configuration = load_configuration(CONFIGURATION_PATH)
        gz_environment = GzEnvironment(the_node, configuration.policy_network.initial_action)
        simulation_recovery = SimulationRecovery(the_node, gz_environment.world_handling)
        environment = RecoveringEnvironment(
            the_node, gz_environment, simulation_recovery, self.stop_event, self.analyzer
        )

        self.client = WorkerClient(
            environment=environment,
            configuration_path=CONFIGURATION_PATH,
            stop_event=self.stop_event,
        )

    def stop(self) -> None:
        self.stop_event.set()

    def training_loop(self) -> None:
        """Thread entry point. Any error that gets out of here is fatal: log it and shut the node down."""
        try:
            time.sleep(STARTUP_DELAY_SECONDS)
            self.client.run()
        except TrainingStopRequested:
            self.stop_event.set()
            self.the_node.get_logger().warn(f"{YELLOW} Stop requested, worker interrupted {RESET}")
            return
        except Exception:
            if self.stop_event.is_set():
                return
            self.the_node.get_logger().fatal(f"{RED} Parallel worker stopped:\n{traceback.format_exc()} {RESET}")
            self.the_node.request_shutdown_after_failure() # pyright: ignore[reportAttributeAccessIssue]
            return

        if not self.stop_event.is_set():
            rclpy.try_shutdown()