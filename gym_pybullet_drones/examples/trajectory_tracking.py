"""Script demonstrating the joint use of simulation and control.

The simulation is run by a `CtrlAviary` environment.
The control is given by the PID implementation in `DSLPIDControl`.

Example
-------
In a terminal, run as:

    $ python trajectory_tracking.py

Notes
-----
The drones move along cicular or diamond trajectories 
in the space.

"""
import os
import time
import argparse
from datetime import datetime
import pdb
import math
import random
import numpy as np
import pybullet as p
import matplotlib.pyplot as plt

from gym_pybullet_drones.utils.enums import DroneModel, Physics
from gym_pybullet_drones.envs.CtrlAviary import CtrlAviary
from gym_pybullet_drones.control.DSLPIDControl import DSLPIDControl
from gym_pybullet_drones.control.LQRControl import LQRControl
from gym_pybullet_drones.utils.Logger import Logger
from gym_pybullet_drones.utils.utils import sync, str2bool

from gym_pybullet_drones.trajectory import circle, diamond

DEFAULT_DRONES = DroneModel("cf2x")
DEFAULT_NUM_DRONES = 1
DEFAULT_PHYSICS = Physics("pyb")
DEFAULT_GUI = True
DEFAULT_RECORD_VISION = False
DEFAULT_PLOT = True
DEFAULT_USER_DEBUG_GUI = False
DEFAULT_OBSTACLES = False
DEFAULT_SIMULATION_FREQ_HZ = 240
DEFAULT_CONTROL_FREQ_HZ = 48
DEFAULT_DURATION_SEC = 15
DEFAULT_OUTPUT_FOLDER = 'results'
DEFAULT_COLAB = False

def run(
        drone=DEFAULT_DRONES,
        num_drones=DEFAULT_NUM_DRONES,
        physics=DEFAULT_PHYSICS,
        gui=DEFAULT_GUI,
        record_video=DEFAULT_RECORD_VISION,
        plot=DEFAULT_PLOT,
        user_debug_gui=DEFAULT_USER_DEBUG_GUI,
        obstacles=DEFAULT_OBSTACLES,
        simulation_freq_hz=DEFAULT_SIMULATION_FREQ_HZ,
        control_freq_hz=DEFAULT_CONTROL_FREQ_HZ,
        duration_sec=DEFAULT_DURATION_SEC,
        output_folder=DEFAULT_OUTPUT_FOLDER,
        colab=DEFAULT_COLAB
        ):
    #### Initialize the simulation #############################
    H = .1
    H_STEP = .05
    R = .3
    INIT_XYZS = np.array([[R*np.cos((i/6)*2*np.pi+np.pi/2), R*np.sin((i/6)*2*np.pi+np.pi/2)-R, H+i*H_STEP] for i in range(num_drones)])
    INIT_RPYS = np.array([[0, 0,  i * (np.pi/2)/num_drones] for i in range(num_drones)])

    #### Initialize a circular trajectory ######################
    PERIOD = 8
    NUM_WP = control_freq_hz*PERIOD
    TARGET_POS = np.zeros((NUM_WP,3))
    for i in range(NUM_WP):
        TARGET_POS[i, :] = R*np.cos((i/NUM_WP)*(2*np.pi)+np.pi/2)+INIT_XYZS[0, 0], R*np.sin((i/NUM_WP)*(2*np.pi)+np.pi/2)-R+INIT_XYZS[0, 1], H
    wp_counters = np.array([0])

    #### Create the environment ################################
    env = CtrlAviary(drone_model=drone,
                        num_drones=num_drones,
                        initial_xyzs=INIT_XYZS,
                        initial_rpys=INIT_RPYS,
                        physics=physics,
                        neighbourhood_radius=10,
                        pyb_freq=simulation_freq_hz,
                        ctrl_freq=control_freq_hz,
                        gui=gui,
                        record=record_video,
                        obstacles=obstacles,
                        user_debug_gui=user_debug_gui
                        )

    #### Obtain the PyBullet Client ID from the environment ####
    PYB_CLIENT = env.getPyBulletClient()

    #### Initialize the logger #################################
    logger = Logger(logging_freq_hz=control_freq_hz,
                    num_drones=num_drones,
                    output_folder=output_folder,
                    colab=colab
                    )

    #### Initialize the controllers ############################
    if drone in [DroneModel.CF2X, DroneModel.CF2P]:
        ctrl = [DSLPIDControl(drone_model=drone) for i in range(num_drones)]

    #### Run the simulation ####################################
    action = np.zeros((num_drones,4))
    START = time.time()
    elapsed = 0

    # Initialize arrays to store tracking error data
    actual_positions = []
    desired_positions = []
    actual_velocities = []
    desired_velocities = []

    for i in range(0, int(duration_sec*env.CTRL_FREQ)):

        #### Step the simulation ###################################
        obs, reward, terminated, truncated, info = env.step(action)

        # des_st = circle.circle(elapsed)
        des_st = diamond.diamond(elapsed)
        pos = des_st["pos"]
        vel = des_st["vel"]
        acc = des_st["acc"]
        #### Compute control for the current way point #############
        for j in range(num_drones):
            action[j, :], _, des_rpy = ctrl[j].computeControlFromState(control_timestep=env.CTRL_TIMESTEP,
                                                                    state=obs[j],
                                                                    target_pos=pos,
                                                                    target_vel=vel,
                                                                    target_rpy=INIT_RPYS[j, :],
                                                                    target_acc=acc
                                                                    )
        #### Go to the next way point and loop #####################
        for j in range(num_drones):
            wp_counters[j] = wp_counters[j] + 1 if wp_counters[j] < (NUM_WP-1) else 0

        #### Log the simulation ####################################
        for j in range(num_drones):
            logger.log(drone=j,
                       timestamp=i/env.CTRL_FREQ,
                       state=obs[j],
                       des_state=np.hstack([pos, vel, des_rpy, np.array([0, 0, 0])]),
                       control=np.hstack([pos, INIT_RPYS[j, :], np.zeros(6)])
                       )

        # Store positions and velocities for RMSE calculation
        actual_positions.append(obs[0][0:3])  # XYZ position of drone 0
        desired_positions.append(pos)
        actual_velocities.append(obs[0][10:13])  # XYZ velocity of drone 0
        desired_velocities.append(vel)

        #### Printout ##############################################
        env.render()

        #### Sync the simulation ###################################
        if gui:
            sync(i, START, env.CTRL_TIMESTEP)
        
        elapsed = elapsed + 1/env.CTRL_FREQ

    #### Close the environment #################################
    env.close()

    #### Calculate tracking error (RMSE) #######################
    actual_positions = np.array(actual_positions)
    desired_positions = np.array(desired_positions)
    actual_velocities = np.array(actual_velocities)
    desired_velocities = np.array(desired_velocities)

    # Calculate position errors
    position_errors = actual_positions - desired_positions

    # Calculate velocity errors
    velocity_errors = actual_velocities - desired_velocities

    # Calculate RMSE for position (each axis)
    rmse_pos_x = np.sqrt(np.mean(position_errors[:, 0]**2))
    rmse_pos_y = np.sqrt(np.mean(position_errors[:, 1]**2))
    rmse_pos_z = np.sqrt(np.mean(position_errors[:, 2]**2))
    rmse_pos_total = np.sqrt(np.mean(np.sum(position_errors**2, axis=1)))

    # Calculate RMSE for velocity (each axis)
    rmse_vel_x = np.sqrt(np.mean(velocity_errors[:, 0]**2))
    rmse_vel_y = np.sqrt(np.mean(velocity_errors[:, 1]**2))
    rmse_vel_z = np.sqrt(np.mean(velocity_errors[:, 2]**2))
    rmse_vel_total = np.sqrt(np.mean(np.sum(velocity_errors**2, axis=1)))

    # Calculate maximum errors
    max_error_pos_x = np.max(np.abs(position_errors[:, 0]))
    max_error_pos_y = np.max(np.abs(position_errors[:, 1]))
    max_error_pos_z = np.max(np.abs(position_errors[:, 2]))
    max_error_pos_total = np.max(np.sqrt(np.sum(position_errors**2, axis=1)))

    max_error_vel_x = np.max(np.abs(velocity_errors[:, 0]))
    max_error_vel_y = np.max(np.abs(velocity_errors[:, 1]))
    max_error_vel_z = np.max(np.abs(velocity_errors[:, 2]))
    max_error_vel_total = np.max(np.sqrt(np.sum(velocity_errors**2, axis=1)))

    # Print results
    print("\n" + "="*60)
    print("TRACKING ERROR ANALYSIS")
    print("="*60)
    print(f"\nPOSITION RMSE (Root Mean Square Error):")
    print(f"  X-axis: {rmse_pos_x:.6f} m")
    print(f"  Y-axis: {rmse_pos_y:.6f} m")
    print(f"  Z-axis: {rmse_pos_z:.6f} m")
    print(f"  Total:  {rmse_pos_total:.6f} m")
    print(f"\nVELOCITY RMSE (Root Mean Square Error):")
    print(f"  X-axis: {rmse_vel_x:.6f} m/s")
    print(f"  Y-axis: {rmse_vel_y:.6f} m/s")
    print(f"  Z-axis: {rmse_vel_z:.6f} m/s")
    print(f"  Total:  {rmse_vel_total:.6f} m/s")
    print(f"\nMaximum Absolute POSITION Error:")
    print(f"  X-axis: {max_error_pos_x:.6f} m")
    print(f"  Y-axis: {max_error_pos_y:.6f} m")
    print(f"  Z-axis: {max_error_pos_z:.6f} m")
    print(f"  Total:  {max_error_pos_total:.6f} m")
    print(f"\nMaximum Absolute VELOCITY Error:")
    print(f"  X-axis: {max_error_vel_x:.6f} m/s")
    print(f"  Y-axis: {max_error_vel_y:.6f} m/s")
    print(f"  Z-axis: {max_error_vel_z:.6f} m/s")
    print(f"  Total:  {max_error_vel_total:.6f} m/s")
    print("="*60 + "\n")

    # Save tracking error data to file
    error_file = os.path.join(output_folder, f"tracking_error_{datetime.now().strftime('%m.%d.%Y_%H.%M.%S')}.txt")
    with open(error_file, 'w') as f:
        f.write("TRACKING ERROR ANALYSIS\n")
        f.write("="*60 + "\n\n")
        f.write(f"POSITION RMSE (Root Mean Square Error):\n")
        f.write(f"  X-axis: {rmse_pos_x:.6f} m\n")
        f.write(f"  Y-axis: {rmse_pos_y:.6f} m\n")
        f.write(f"  Z-axis: {rmse_pos_z:.6f} m\n")
        f.write(f"  Total:  {rmse_pos_total:.6f} m\n\n")
        f.write(f"VELOCITY RMSE (Root Mean Square Error):\n")
        f.write(f"  X-axis: {rmse_vel_x:.6f} m/s\n")
        f.write(f"  Y-axis: {rmse_vel_y:.6f} m/s\n")
        f.write(f"  Z-axis: {rmse_vel_z:.6f} m/s\n")
        f.write(f"  Total:  {rmse_vel_total:.6f} m/s\n\n")
        f.write(f"Maximum Absolute POSITION Error:\n")
        f.write(f"  X-axis: {max_error_pos_x:.6f} m\n")
        f.write(f"  Y-axis: {max_error_pos_y:.6f} m\n")
        f.write(f"  Z-axis: {max_error_pos_z:.6f} m\n")
        f.write(f"  Total:  {max_error_pos_total:.6f} m\n\n")
        f.write(f"Maximum Absolute VELOCITY Error:\n")
        f.write(f"  X-axis: {max_error_vel_x:.6f} m/s\n")
        f.write(f"  Y-axis: {max_error_vel_y:.6f} m/s\n")
        f.write(f"  Z-axis: {max_error_vel_z:.6f} m/s\n")
        f.write(f"  Total:  {max_error_vel_total:.6f} m/s\n")
    print(f"Tracking error saved to: {error_file}")

    ### Save the simulation results ###########################
    logger.save()
    logger.save_as_csv("pid") # Optional CSV save

    #### Plot the simulation results ###########################
    if plot:
        logger.plot()


if __name__ == "__main__":
    #### Define and parse (optional) arguments for the script ##
    parser = argparse.ArgumentParser(description='Helix flight script using CtrlAviary and DSLPIDControl')
    parser.add_argument('--drone',              default=DEFAULT_DRONES,     type=DroneModel,    help='Drone model (default: CF2X)', metavar='', choices=DroneModel)
    parser.add_argument('--num_drones',         default=DEFAULT_NUM_DRONES,          type=int,           help='Number of drones (default: 3)', metavar='')
    parser.add_argument('--physics',            default=DEFAULT_PHYSICS,      type=Physics,       help='Physics updates (default: PYB)', metavar='', choices=Physics)
    parser.add_argument('--gui',                default=DEFAULT_GUI,       type=str2bool,      help='Whether to use PyBullet GUI (default: True)', metavar='')
    parser.add_argument('--record_video',       default=DEFAULT_RECORD_VISION,      type=str2bool,      help='Whether to record a video (default: False)', metavar='')
    parser.add_argument('--plot',               default=DEFAULT_PLOT,       type=str2bool,      help='Whether to plot the simulation results (default: True)', metavar='')
    parser.add_argument('--user_debug_gui',     default=DEFAULT_USER_DEBUG_GUI,      type=str2bool,      help='Whether to add debug lines and parameters to the GUI (default: False)', metavar='')
    parser.add_argument('--obstacles',          default=DEFAULT_OBSTACLES,       type=str2bool,      help='Whether to add obstacles to the environment (default: True)', metavar='')
    parser.add_argument('--simulation_freq_hz', default=DEFAULT_SIMULATION_FREQ_HZ,        type=int,           help='Simulation frequency in Hz (default: 240)', metavar='')
    parser.add_argument('--control_freq_hz',    default=DEFAULT_CONTROL_FREQ_HZ,         type=int,           help='Control frequency in Hz (default: 48)', metavar='')
    parser.add_argument('--duration_sec',       default=DEFAULT_DURATION_SEC,         type=int,           help='Duration of the simulation in seconds (default: 5)', metavar='')
    parser.add_argument('--output_folder',     default=DEFAULT_OUTPUT_FOLDER, type=str,           help='Folder where to save logs (default: "results")', metavar='')
    parser.add_argument('--colab',              default=DEFAULT_COLAB, type=bool,           help='Whether example is being run by a notebook (default: "False")', metavar='')
    ARGS = parser.parse_args()

    run(**vars(ARGS))
