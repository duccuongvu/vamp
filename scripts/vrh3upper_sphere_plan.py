import numpy as np
from pathlib import Path

from fire import Fire

import vamp
from vamp import pybullet_interface as vpb

# 16 DOF: waist_yaw, waist_roll,
#         left_shoulder_pitch/roll/yaw, left_elbow_pitch, left_wrist_yaw/roll/pitch,
#         right_shoulder_pitch/roll/yaw, right_elbow_pitch, right_wrist_yaw/roll/pitch
START = [0.0] * 16
GOAL = [
    0.291, -0.031,
    -3.055, 1.499, 0.228, 0.339, -0.781, -0.576, -0.497,
    -2.195, -1.91, -1.954, -0.183, -2.083, -0.456, -0.732,
]
OBSTACLE_CENTER = [0.3, 0.3, 0.5]
OBSTACLE_RADIUS = 0.2


def main(
    planner: str = "rrtc",
    sampler_name: str = "halton",
    visualize: bool = False,
    **kwargs,
):
    (vamp_module, planner_func, plan_settings, simp_settings) = (
        vamp.configure_robot_and_planner_with_kwargs("vrh3upper", planner, **kwargs)
    )

    sampler = getattr(vamp_module, sampler_name)()
    environment = vamp.Environment()
    environment.add_sphere(vamp.Sphere(OBSTACLE_CENTER, OBSTACLE_RADIUS))

    start_valid = vamp.vrh3upper.validate(START, environment)
    goal_valid = vamp.vrh3upper.validate(GOAL, environment)
    print(f"Start valid: {start_valid}")
    print(f"Goal valid:  {goal_valid}")

    if not start_valid or not goal_valid:
        raise RuntimeError("Start or goal configuration is in collision.")

    result = planner_func(START, GOAL, environment, plan_settings, sampler)
    print(f"Solved: {result.solved}")
    print(f"Planning iterations: {result.iterations}")
    print(f"Initial path waypoints: {len(result.path)}")

    if not result.solved:
        return

    simplified = vamp_module.simplify(result.path, environment, simp_settings, sampler)
    stats = vamp.results_to_dict(result, simplified)
    print(
        f"""
Planning Time: {stats['planning_time'].microseconds:8d}μs
Simplify Time: {stats['simplification_time'].microseconds:8d}μs
   Total Time: {stats['total_time'].microseconds:8d}μs

Planning Iters: {stats['planning_iterations']}

Path Length:
   Initial: {stats['initial_path_cost']:5.3f}
Simplified: {stats['simplified_path_cost']:5.3f}
"""
    )

    if visualize:
        robot_dir = Path(__file__).parent.parent / "resources" / "vrh3upper"
        sim = vpb.PyBulletSimulator(
            str(robot_dir / "vrh3upper.urdf"),
            vamp_module.joint_names(),
            True,
        )
        sim.add_sphere(OBSTACLE_RADIUS, OBSTACLE_CENTER)

        path = simplified.path
        path.interpolate_to_resolution(vamp_module.resolution())
        sim.animate(path)


if __name__ == "__main__":
    Fire(main)
