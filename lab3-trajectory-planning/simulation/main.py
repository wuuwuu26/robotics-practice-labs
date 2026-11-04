"""Main program for ZeroMQ-based co-simulation with CoppeliaSim.

This file plays the role of the external scheduler:
1. Connect to CoppeliaSim through the ZeroMQ remote API.
2. Create the robot controller, suction controller, and environment randomizer.
3. Run the simulation in stepping mode, so the external Python program and
   CoppeliaSim advance in lockstep.
"""

import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

from robot_controller import RobotController
from suction_controller import SuctionController
from env_randomizer import randomize_environment


# Connection settings for the ZeroMQ remote API server.
HOST = 'localhost'
PORT = 23000

# Random seed used by the environment randomizer.
GROUP = 0

# Stop the demo after TOTAL_TIME seconds of simulation time.
TOTAL_TIME = 20.0

# Enable graph output in the CoppeliaSim scene if the graph objects exist.
ENABLE_GRAPHS = True

# Root aliases of the robot and the platform in the scene tree.
ROBOT_PATH = '/Robot'
PLATFORM_PATH = '/Platform1'


def main():
    """Run the external co-simulation loop."""
    # Create the remote API client and obtain the sim API object.
    client = RemoteAPIClient(host=HOST, port=PORT)
    sim = client.require('sim')

    # Create the two external controllers.
    robot = RobotController(sim, robot_path=ROBOT_PATH, enable_graphs=ENABLE_GRAPHS)
    suction = SuctionController(sim, robot_path=ROBOT_PATH, platform_path=PLATFORM_PATH, enable_graphs=ENABLE_GRAPHS)

    # Resolve all required scene handles before the simulation starts.
    robot.setup_handles()
    suction.setup_handles()

    # Randomize the initial poses of the blocks.
    randomize_environment(sim, group=GROUP, platform_path=PLATFORM_PATH)

    # Initialize controller-side state variables and graph streams.
    robot.init_state()
    suction.init_state()

    # Pass the suction-point handles to the robot controller so it can print
    # the target poses and prepare the demo target joint vectors.
    point_handles = getattr(suction, 'point_handles', suction.pointHandles)
    robot.prepare_task_targets(point_handles)

    # Use stepping mode so the external program controls each simulation step.
    sim.setStepping(True)
    sim.startSimulation()

    try:
        while True:
            # Read the current simulation time from CoppeliaSim.
            t = float(sim.getSimulationTime())
            if t > TOTAL_TIME:
                print('[INFO] Total time reached.')
                break

            # Compute the desired joint command and suction state for this step.
            q, suction_on = robot.compute_command(t)

            # Send the joint targets to the robot.
            ok = robot.move(q)
            if not ok:
                robot.error = True
                sim.pauseSimulation()
                break

            # Update the suction attachment logic before advancing one step.
            suction.update_suction_logic(suction_on)

            # Advance the simulation by exactly one step.
            sim.step()
            
            # Read back sensing information after the step.
            robot.sensing()
            suction.sensing(suction_on)

            if robot.error:
                sim.pauseSimulation()
                break

    finally:
        # Always release the suction cup and reset local controller states.
        suction.cleanup()
        robot.cleanup()

        # Stop the simulation gracefully.
        try:
            sim.stopSimulation()
        except Exception:
            pass

        # Wait until the simulation is fully stopped.
        for _ in range(100):
            try:
                state = sim.getSimulationState()
                if state == sim.simulation_stopped:
                    break
            except Exception:
                break
            time.sleep(0.05)

        print('[INFO] Simulation finished.')


if __name__ == '__main__':
    main()
