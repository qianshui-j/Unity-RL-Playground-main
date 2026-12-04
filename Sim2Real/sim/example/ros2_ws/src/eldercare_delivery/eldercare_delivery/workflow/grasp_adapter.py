"""Bind per-target parameters while retaining the pinned SDK action lifecycle."""

import json

from x2_grasp import grasp_node as sdk

from ..runtime.paths import config_directory
from .grasp_profile import parameters_for_target


def main(argv=None):
    settings = json.loads((config_directory() / 'grasp/handoff.json').read_text())
    process_goal = sdk._process_goal

    def adapted_goal(
        work,
        node,
        publisher,
        grounding_listener,
        apriltag_listener,
        result_listener,
        localizer_listener,
        audio_player,
        rclpy_mod,
        args,
        mode_ready,
    ):
        return process_goal(
            work,
            node,
            publisher,
            grounding_listener,
            apriltag_listener,
            result_listener,
            localizer_listener,
            audio_player,
            rclpy_mod,
            parameters_for_target(args, work.target, settings),
            mode_ready,
        )

    # The immutable SDK baseline has no goal-parameter hook. Keep this single
    # private compatibility boundary here; reuse its queue, IK, execution,
    # cancellation and shutdown rather than copying its action server.
    sdk._process_goal = adapted_goal
    try:
        return sdk.main(argv)
    finally:
        sdk._process_goal = process_goal
