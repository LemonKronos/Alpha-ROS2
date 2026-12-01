"""
The evaluator: evaluates the untrained baseline (optional), THEN a checkpoint, on the Gazebo environment.
No learning happens.

It has the same interface as RealTrainer and ToyTrainer (training_loop, stop, analyzer), so the node can
use it in the same place:  self.trainer = Evaluator(self)

What it does:
    1. Builds the same policy, curriculum and Trainer as RealTrainer (the Trainer is only used for its
       evaluate(): no exploration noise, the deployment path, fixed evaluation seed from the TOML).
       Two Trainers are built: one for the checkpoint, and (if BASELINE_EVALUATION) one that is never
       loaded, so it keeps the untrained weights.
    2. Loads the checkpoint into its Trainer and reads the difficulty the checkpoint had reached.
    3. Runs Trainer.evaluate() on the untrained baseline, then on the checkpoint, both at that difficulty.
    4. Logs both results and the difference, and shuts the node down.

Simulation problems are handled exactly as in training (RecoveringEnvironment): an episode the
simulator lost is run again from the start, so every result comes from a complete episode.

The baseline starts from the same random weights as a training run, because the same seed is set before
the policy is created.
"""

import os
from pathlib import Path as PythonPath
import logging
import threading
import time
import traceback

import rclpy
from rclpy.node import Node

import torch

from alpha_ai_core.configuration import load_configuration
from alpha_ai_core.utils.factory import build_policy
from alpha_ai_core.utils.run_resolver import RunMode
from alpha_ai_core.models.spatial_cnn import ZeroSpatialEncoder
from alpha_ai_core.training.curriculum import Curriculum
from alpha_ai_core.training.trainer import Trainer

from acrobatic_oa.environment import GzEnvironment
from acrobatic_oa.recovering_environment import RecoveringEnvironment, TrainingStopRequested
from acrobatic_oa.simulation_recovery import SimulationRecovery

from python_utils.utils import *


CONFIGURATION_PATH: str = Path.Dynamic.ACROBATIC_OA_AI_CONFIG().get()
STARTUP_DELAY_SECONDS = 1.0


class Evaluator:
    def __init__(self, the_node: Node):
        self.the_node = the_node

        self.stop_event = threading.Event()

        # Simulation side
        self.gz_environment = GzEnvironment(the_node)
        self.simulation_recovery = SimulationRecovery(the_node, self.gz_environment.world_handling)
        self.environment = RecoveringEnvironment(
            the_node, self.gz_environment, self.simulation_recovery, self.stop_event
        )

        # Learning side. A strict configuration error stops here, before any simulation step.
        self.configuration = load_configuration(CONFIGURATION_PATH)

        # The checkpoint Trainer: loaded now, because its difficulty is needed for both evaluations
        self.checkpoint_evaluator = self._build_trainer("acrobatic_oa_evaluator")

        self.checkpoint_evaluator.load_checkpoint(self.checkpoint_file)
        the_node.get_logger().warn(
            f"Loaded {self.checkpoint_file} (trained for {self.checkpoint_evaluator.update_count} updates)"
        )

        the_node.get_logger().warn(f"Evaluation difficulty (baseline and checkpoint): {self.difficulty}")


    def _build_trainer(self, log_file_name: str) -> Trainer:
        # Same seed as training, so an untouched Trainer holds the policy a training run starts from
        torch.manual_seed(self.configuration.trainer.seed)
        policy = build_policy(self.configuration)
        zero_cnn = ZeroSpatialEncoder(self.configuration.observation.spatial_feature_size)
        curriculum = Curriculum(self.configuration.curriculum, seed=self.configuration.trainer.seed)

        return Trainer(
            policy=policy,
            environment=self.environment,
            curriculum=curriculum,
            configuration=self.configuration,
            spatial_encoder=zero_cnn,
            dashboard_hook=None,
            log_file_name="acrobatic_oa_evaluator",
            configuration_path=CONFIGURATION_PATH,
            mode=RunMode.EVALUATE,
        )

    def stop(self) -> None:
        self.stop_event.set()

    def training_loop(self) -> None:
        """Thread entry point (the name matches the trainers). Any error that gets out of here is fatal."""
        try:
            time.sleep(STARTUP_DELAY_SECONDS)

            checkpoint_results = self._run_evaluation(self.checkpoint_evaluator)
            self._log_results(f"Checkpoint ({self.checkpoint_file.name})", checkpoint_results)
        except TrainingStopRequested:
            self.stop_event.set()
            self.the_node.get_logger().warn(f"{YELLOW} Stop requested, evaluation interrupted {RESET}")
            return
        except Exception:
            self.the_node.get_logger().fatal(f"{RED} Evaluator stopped:\n{traceback.format_exc()} {RESET}")
            self.the_node.request_shutdown_after_failure()
            return
        rclpy.try_shutdown()

    def _run_evaluation(self, trainer: Trainer) -> dict:
        # The number of episodes and the seed come from the TOML (evaluation_episodes, evaluation_seed)
        # Always an explicit difficulty, and a fresh copy each time
        return trainer.evaluate(difficulty=dict(self.difficulty))

    def _log_results(self, title: str, results: dict) -> None:
        lines = [f"{GREEN} Evaluation finished: {title} {RESET}"]
        for name, value in results.items():
            lines.append(f"    {name}: {value:.4f}" if isinstance(value, float) else f"    {name}: {value}")
        self.the_node.get_logger().warn("\n".join(lines))
