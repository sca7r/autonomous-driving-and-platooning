"""Bring-up launch for the Platoon supervision layer.

Starts the cross-cutting layer that the rest of the stack relies on:

* ``world_model``           (lifecycle) — perception aggregation
* ``safety_supervisor``     (lifecycle) — e-stop / override
* ``command_arbiter``                    — single writer of /ackermann_cmd
* ``diagnostics_aggregator``             — heartbeat -> /diagnostics

The two lifecycle nodes are configured and then activated automatically on start, so
``ros2 launch`` brings the layer all the way up. Launch the perception, decision, and
control nodes from their own packages (or extend this file) alongside it.

Parameter files are loaded from each package's ``config/`` directory; override them by
editing those files or passing your own with the standard ``--ros-args`` mechanism.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, EmitEvent
from launch.events import matches_action
from launch_ros.actions import Node, LifecycleNode
from launch_ros.events.lifecycle import ChangeState
from launch_ros.event_handlers import OnStateTransition
import lifecycle_msgs.msg


def generate_launch_description():
    wm_params = os.path.join(
        get_package_share_directory('platoon_world_model'), 'config', 'world_model.yaml')
    safety_params = os.path.join(
        get_package_share_directory('platoon_safety'), 'config', 'safety.yaml')

    world_model = LifecycleNode(
        package='platoon_world_model', executable='world_model',
        name='world_model', namespace='', parameters=[wm_params], output='screen')

    safety = LifecycleNode(
        package='platoon_safety', executable='safety_supervisor',
        name='safety_supervisor', namespace='', parameters=[safety_params], output='screen')

    arbiter = Node(
        package='platoon_safety', executable='command_arbiter',
        name='command_arbiter', parameters=[safety_params], output='screen')

    diagnostics = Node(
        package='platoon_safety', executable='diagnostics_aggregator',
        name='diagnostics_aggregator', parameters=[safety_params], output='screen')

    # Auto-transition each lifecycle node: unconfigured -> inactive -> active.
    def auto_activate(node):
        configure = EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(node),
            transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE))
        on_inactive = RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=node, goal_state='inactive',
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(node),
                transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE))]))
        return [on_inactive, configure]

    actions = [world_model, safety, arbiter, diagnostics]
    actions += auto_activate(world_model)
    actions += auto_activate(safety)
    return LaunchDescription(actions)
