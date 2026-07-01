import re
from pathlib import Path

import numpy as np
from fire import Fire

import viser
import yourdfpy
from viser.extras import ViserUrdf

import vamp
from viser_utils import add_spheres, add_trajectory


def patch_urdf_for_viser(robot_dir, robot_urdf_name):
    # yourdfpy has no <capsule> geometry parser, so rewrite each capsule as a
    # cylinder (same radius/length attrs) for visualization only. Written next to
    # the original so relative mesh paths still resolve.
    src = (robot_dir / robot_urdf_name).read_text()
    patched = re.sub(r"<capsule\b", "<cylinder", src)
    patched = patched.replace("</capsule>", "</cylinder>")
    out = robot_dir / f".viz_{robot_urdf_name}"
    out.write_text(patched)
    return out.name


def setup_viser_collision_robot(robot_dir, robot_urdf_name):
    # This robot's URDF has no visual meshes (collision geometry only),
    # so render the collision geometry to actually see the robot.
    robot_urdf_name = patch_urdf_for_viser(robot_dir, robot_urdf_name)
    server = viser.ViserServer()
    urdf = yourdfpy.URDF.load(
        str(robot_dir / robot_urdf_name),
        build_collision_scene_graph = True,
        load_collision_meshes = True,
        )
    robot = ViserUrdf(
        server,
        urdf,
        load_meshes = False,
        load_collision_meshes = True,
        root_node_name = "/robot",
        )
    return server, robot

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
    obstacle_radius: float = OBSTACLE_RADIUS,
    planner: str = "prm",
    sampler_name: str = "halton",
    **kwargs,
):
    (vamp_module, planner_func, plan_settings, simp_settings) = (
        vamp.configure_robot_and_planner_with_kwargs("vrh3upper", planner, **kwargs)
    )

    robot_dir = Path(__file__).parent.parent / "resources" / "vrh3upper"
    server, robot = setup_viser_collision_robot(robot_dir, "vrh3upper.urdf")
    robot.update_cfg(START)

    environment = vamp.Environment()
    environment.add_sphere(vamp.Sphere(OBSTACLE_CENTER, obstacle_radius))

    add_spheres(
        server,
        np.array([OBSTACLE_CENTER]),
        np.array([obstacle_radius]),
        colors = [[255, 0, 0]],
        prefix = "obstacle",
        )

    if not vamp.vrh3upper.validate(START, environment) or not vamp.vrh3upper.validate(GOAL, environment):
        raise RuntimeError("Start or goal configuration is in collision.")

    sampler = getattr(vamp_module, sampler_name)()
    result = planner_func(START, GOAL, environment, plan_settings, sampler)
    if not result.solved:
        raise RuntimeError("Planning failed.")

    simplified = vamp_module.simplify(result.path, environment, simp_settings, sampler)
    simplified.path.interpolate_to_resolution(vamp_module.resolution())

    stats = vamp.results_to_dict(result, simplified)
    print(
        f"""Solved in {stats['planning_iterations']} iterations
Initial path cost:   {stats['initial_path_cost']:.3f}
Simplified path cost: {stats['simplified_path_cost']:.3f}
Open http://localhost:8080 in a browser to view the trajectory."""
    )

    add_trajectory(server, simplified.path.numpy(), robot, [], [[]])

    while True:
        continue


if __name__ == "__main__":
    Fire(main)
