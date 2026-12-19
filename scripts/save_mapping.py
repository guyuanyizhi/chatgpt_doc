#!/usr/bin/env python3
"""Finish one mapping session on the ROS host. Never overwrite a previous run."""

import argparse
import math
from pathlib import Path
import subprocess


def save(directory, trajectory, resolution, call, run=subprocess.run):
    directory = Path(directory).resolve()
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("Resolution must be positive and finite")
    states = call("get_trajectory_states").trajectory_states
    active = [i for i, s in zip(states.trajectory_id, states.trajectory_state)
              if s == states.ACTIVE]
    if active != [trajectory]:
        raise RuntimeError(f"Expected only active trajectory {trajectory}, found {active}")
    directory.mkdir(parents=True, exist_ok=False)

    def write(name):
        path = directory / name
        call("write_state", filename=str(path), include_unfinished_submaps=True)
        if not path.is_file() or path.stat().st_size == 0:
            raise RuntimeError(f"Missing {path}. Run on the same filesystem as Cartographer.")
        return path

    write("before_finish.pbstream")
    call("finish_trajectory", trajectory_id=trajectory)
    # The patched write_state waits for queued optimization, even if the
    # finish callback returned before the trajectory became FINISHED.
    final = write("map.pbstream")
    run(["ros2", "run", "cartographer_ros", "cartographer_pbstream_to_ros_map",
         "--pbstream_filename=" + str(final), "--map_filestem=map",
         "--resolution=" + str(resolution)], cwd=str(directory), check=True)
    for name in ("map.pgm", "map.yaml"):
        if (directory / name).stat().st_size == 0:
            raise RuntimeError(f"Empty {name}")
    print(f"Saved {directory}. Check SUBMAP_TAIL logs before deploying.")


def main():
    import rclpy
    from cartographer_ros_msgs.srv import FinishTrajectory, GetTrajectoryStates, WriteState

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", help="New directory on the Cartographer host")
    parser.add_argument("--trajectory", type=int, required=True)
    parser.add_argument("--resolution", type=float, default=0.05)
    parser.add_argument("--timeout", type=float, default=180.)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("timeout must be positive and finite")
    services = {"finish_trajectory": FinishTrajectory, "write_state": WriteState,
                "get_trajectory_states": GetTrajectoryStates}
    rclpy.init(args=[])
    node = rclpy.create_node("save_mapping_snapshot")
    try:
        clients = {name: node.create_client(kind, name) for name, kind in services.items()}
        for name, client in clients.items():
            if not client.wait_for_service(timeout_sec=10.):
                raise RuntimeError(f"Unavailable service: {name}")

        def call(name, **kwargs):
            future = clients[name].call_async(services[name].Request(**kwargs))
            rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
            if not future.done():
                raise TimeoutError(f"{name} may still be running. Check state before retrying.")
            response = future.result()
            if response.status.code != 0:
                raise RuntimeError(f"{name}: {response.status.message}")
            return response

        save(args.directory, args.trajectory, args.resolution, call)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
