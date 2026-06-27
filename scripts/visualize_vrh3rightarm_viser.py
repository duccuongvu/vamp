from pathlib import Path

import numpy as np
from fire import Fire

import viser
import yourdfpy
from viser.extras import ViserUrdf

import vamp
from viser_utils import add_spheres, add_trajectory


def setup_viser_collision_robot(robot_dir, robot_urdf_name):
    # This robot's URDF has no visual meshes (collision spheres only),
    # so render the collision geometry to actually see the arm.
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

START = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
GOAL = [-0.18, -0.393, 0.297, 0.325, 0.138, -0.468, 0.766]
OBSTACLE_CENTER = [0.501, -0.255, 0.151]
OBSTACLE_RADIUS = 0.06


def main(
    obstacle_radius: float = OBSTACLE_RADIUS,
    planner: str = "prm",
    sampler_name: str = "halton",
    **kwargs,
):
    (vamp_module, planner_func, plan_settings, simp_settings) = (
        vamp.configure_robot_and_planner_with_kwargs("vrh3rightarm", planner, **kwargs)
    )

    robot_dir = Path(__file__).parent.parent / "resources" / "vrh3rightarm"
    server, robot = setup_viser_collision_robot(robot_dir, "vrh3rightarm.urdf")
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

    if not vamp.vrh3rightarm.validate(START, environment) or not vamp.vrh3rightarm.validate(GOAL, environment):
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
