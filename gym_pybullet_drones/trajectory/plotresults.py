#!/usr/bin/env python3
"""
Plot results for both circular and diamond trajectories.

"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from circle import circle
from diamond import diamond


def plot_trajectory(traj_func, t_max, name, color_scheme='blue'):
    """
    Generate and plot trajectory data.

    Parameters:
        traj_func: Trajectory function (circle or diamond)
        t_max: Maximum time to simulate
        name: Name of trajectory for titles
        color_scheme: Color scheme for plots

    Returns:
        time, positions, velocities, accelerations arrays
    """
    dt = 0.01
    time = np.arange(0, t_max, dt)

    positions = np.zeros((len(time), 3))
    velocities = np.zeros((len(time), 3))
    accelerations = np.zeros((len(time), 3))

    print(f"Generating {name} trajectory...")
    for i, t in enumerate(time):
        state = traj_func(t)
        positions[i] = state['pos']
        velocities[i] = state['vel']
        accelerations[i] = state['acc']

    return time, positions, velocities, accelerations


def plot_circle_trajectory():
    """Generate comprehensive plots for circular trajectory."""
    print("=" * 80)
    print("CIRCULAR TRAJECTORY")
    print("=" * 80)

    t_max = 16.0
    time, positions, velocities, accelerations = plot_trajectory(circle, t_max, "Circular", "blue")

    # Create figure with subplots
    fig = plt.figure(figsize=(18, 12))
    fig.suptitle('Circular Trajectory Analysis', fontsize=16, fontweight='bold')

    # 1. 3D Trajectory
    ax1 = fig.add_subplot(3, 4, 1, projection='3d')
    ax1.plot(positions[:, 0], positions[:, 1], positions[:, 2], 'b-', linewidth=2)
    ax1.scatter([0], [0], [0.5], c='g', marker='o', s=100, label='Start/End')
    ax1.set_xlabel('X (m)')
    ax1.set_ylabel('Y (m)')
    ax1.set_zlabel('Z (m)')
    ax1.set_title('3D Trajectory')
    ax1.legend()
    ax1.grid(True)

    # 2. X-Y plane view
    ax2 = fig.add_subplot(3, 4, 2)
    ax2.plot(positions[:, 0], positions[:, 1], 'b-', linewidth=2)
    ax2.scatter([0], [0], c='g', marker='o', s=100, label='Start/End')
    ax2.set_xlabel('X (m)')
    ax2.set_ylabel('Y (m)')
    ax2.set_title('Top View (X-Y Plane)')
    ax2.axis('equal')
    ax2.grid(True)
    ax2.legend()

    # 3. X position vs time
    ax3 = fig.add_subplot(3, 4, 3)
    ax3.plot(time, positions[:, 0], 'r-', linewidth=2)
    ax3.axvline(x=5, color='k', linestyle='--', alpha=0.3, label='Phase transitions')
    ax3.axvline(x=10, color='k', linestyle='--', alpha=0.3)
    ax3.axvline(x=15, color='k', linestyle='--', alpha=0.3)
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('X (m)')
    ax3.set_title('X Position vs Time')
    ax3.grid(True)
    ax3.legend()

    # 4. Y position vs time
    ax4 = fig.add_subplot(3, 4, 4)
    ax4.plot(time, positions[:, 1], 'g-', linewidth=2)
    ax4.axvline(x=5, color='k', linestyle='--', alpha=0.3)
    ax4.axvline(x=10, color='k', linestyle='--', alpha=0.3)
    
    ax4.axvline(x=15, color='k', linestyle='--', alpha=0.3)
    ax4.set_xlabel('Time (s)')
    ax4.set_ylabel('Y (m)')
    ax4.set_title('Y Position vs Time')
    ax4.grid(True)

    # 5. Z position vs time
    ax5 = fig.add_subplot(3, 4, 5)
    ax5.plot(time, positions[:, 2], 'b-', linewidth=2)
    ax5.axvline(x=5, color='k', linestyle='--', alpha=0.3)
    ax5.axvline(x=10, color='k', linestyle='--', alpha=0.3)
    
    ax5.axvline(x=15, color='k', linestyle='--', alpha=0.3)
    ax5.set_xlabel('Time (s)')
    ax5.set_ylabel('Z (m)')
    ax5.set_title('Z Position vs Time')
    ax5.grid(True)

    # 6. Velocity X vs time
    ax6 = fig.add_subplot(3, 4, 6)
    ax6.plot(time, velocities[:, 0], 'r-', linewidth=2)
    ax6.axvline(x=5, color='k', linestyle='--', alpha=0.3)
    ax6.axvline(x=10, color='k', linestyle='--', alpha=0.3)
    
    ax6.axvline(x=15, color='k', linestyle='--', alpha=0.3)
    ax6.set_xlabel('Time (s)')
    ax6.set_ylabel('vx (m/s)')
    ax6.set_title('X Velocity vs Time')
    ax6.grid(True)

    # 7. Velocity Y vs time
    ax7 = fig.add_subplot(3, 4, 7)
    ax7.plot(time, velocities[:, 1], 'g-', linewidth=2)
    ax7.axvline(x=5, color='k', linestyle='--', alpha=0.3)
    ax7.axvline(x=10, color='k', linestyle='--', alpha=0.3)
    
    ax7.axvline(x=15, color='k', linestyle='--', alpha=0.3)
    ax7.set_xlabel('Time (s)')
    ax7.set_ylabel('vy (m/s)')
    ax7.set_title('Y Velocity vs Time')
    ax7.grid(True)

    # 8. Velocity Z vs time
    ax8 = fig.add_subplot(3, 4, 8)
    ax8.plot(time, velocities[:, 2], 'b-', linewidth=2)
    ax8.axvline(x=5, color='k', linestyle='--', alpha=0.3)
    ax8.axvline(x=10, color='k', linestyle='--', alpha=0.3)
    
    ax8.axvline(x=15, color='k', linestyle='--', alpha=0.3)
    ax8.set_xlabel('Time (s)')
    ax8.set_ylabel('vz (m/s)')
    ax8.set_title('Z Velocity vs Time')
    ax8.grid(True)

    # 9. Acceleration X vs time
    ax9 = fig.add_subplot(3, 4, 9)
    ax9.plot(time, accelerations[:, 0], 'r-', linewidth=2)
    ax9.axvline(x=5, color='k', linestyle='--', alpha=0.3)
    ax9.axvline(x=10, color='k', linestyle='--', alpha=0.3)
    
    ax9.axvline(x=15, color='k', linestyle='--', alpha=0.3)
    ax9.set_xlabel('Time (s)')
    ax9.set_ylabel('ax (m/s²)')
    ax9.set_title('X Acceleration vs Time')
    ax9.grid(True)

    # 10. Acceleration Y vs time
    ax10 = fig.add_subplot(3, 4, 10)
    ax10.plot(time, accelerations[:, 1], 'g-', linewidth=2)
    ax10.axvline(x=5, color='k', linestyle='--', alpha=0.3)
    ax10.axvline(x=10, color='k', linestyle='--', alpha=0.3)
    
    ax10.axvline(x=15, color='k', linestyle='--', alpha=0.3)
    ax10.set_xlabel('Time (s)')
    ax10.set_ylabel('ay (m/s²)')
    ax10.set_title('Y Acceleration vs Time')
    ax10.grid(True)

    # 11. Acceleration Z vs time
    ax11 = fig.add_subplot(3, 4, 11)
    ax11.plot(time, accelerations[:, 2], 'b-', linewidth=2)
    ax11.axvline(x=5, color='k', linestyle='--', alpha=0.3)
    ax11.axvline(x=10, color='k', linestyle='--', alpha=0.3)
    
    ax11.axvline(x=15, color='k', linestyle='--', alpha=0.3)
    ax11.set_xlabel('Time (s)')
    ax11.set_ylabel('az (m/s²)')
    ax11.set_title('Z Acceleration vs Time')
    ax11.grid(True)

    # 12. Speed and acceleration magnitude
    ax12 = fig.add_subplot(3, 4, 12)
    speed = np.linalg.norm(velocities, axis=1)
    ax12.plot(time, speed, 'purple', linewidth=2, label='Speed')
    ax12.axvline(x=5, color='k', linestyle='--', alpha=0.3)
    ax12.axvline(x=10, color='k', linestyle='--', alpha=0.3)
    
    ax12.axvline(x=15, color='k', linestyle='--', alpha=0.3)
    ax12.set_xlabel('Time (s)')
    ax12.set_ylabel('Speed (m/s)')
    ax12.set_title('Speed vs Time')
    ax12.grid(True)
    ax12.legend()

    plt.tight_layout()
    plt.savefig('circle_trajectory_results.png', dpi=300, bbox_inches='tight')
    print("Circle trajectory plot saved to: circle_trajectory_results.png")

    # Print summary statistics
    print(f"\nCircular Trajectory Statistics:")
    print(f"  Duration: {t_max}s")
    print(f"  Max speed: {np.max(speed):.4f} m/s")
    print(f"  Max acceleration: {np.max(np.linalg.norm(accelerations, axis=1)):.4f} m/s²")

    return fig


def plot_diamond_trajectory():
    """Generate comprehensive plots for diamond trajectory."""
    print("\n" + "=" * 80)
    print("DIAMOND TRAJECTORY")
    print("=" * 80)

    t_max = 10.0
    time, positions, velocities, accelerations = plot_trajectory(diamond, t_max, "Diamond", "red")

    fig = plt.figure(figsize=(18, 12))
    fig.suptitle('Diamond Trajectory Analysis', fontsize=16, fontweight='bold')

    # 1. 3D Trajectory
    ax1 = fig.add_subplot(3, 4, 1, projection='3d')
    ax1.plot(positions[:, 0], positions[:, 1], positions[:, 2], 'b-', linewidth=2)
    ax1.scatter([0], [0], [0], c='g', marker='o', s=100, label='Start')
    ax1.scatter([1], [0], [0], c='r', marker='x', s=100, label='End')
    # Mark waypoints
    u = 1.0 / np.sqrt(2)
    waypoints_3d = np.array([
        [0, 0, 0],
        [0.25, u, u],
        [0.5, 0, 2*u],
        [0.75, -u, u],
        [1, 0, 0]
    ])
    ax1.scatter(waypoints_3d[:, 0], waypoints_3d[:, 1], waypoints_3d[:, 2],
                c='orange', marker='s', s=50, alpha=0.6, label='Waypoints')
    ax1.set_xlabel('X (m)')
    ax1.set_ylabel('Y (m)')
    ax1.set_zlabel('Z (m)')
    ax1.set_title('3D Trajectory')
    ax1.legend()
    ax1.grid(True)

    # 2. Y-Z plane view (diamond shape)
    ax2 = fig.add_subplot(3, 4, 2)
    ax2.plot(positions[:, 1], positions[:, 2], 'b-', linewidth=2)
    ax2.scatter([0], [0], c='g', marker='o', s=100, label='Start/End')
    ax2.scatter(waypoints_3d[1:-1, 1], waypoints_3d[1:-1, 2],
                c='orange', marker='s', s=50, alpha=0.6, label='Vertices')
    ax2.set_xlabel('Y (m)')
    ax2.set_ylabel('Z (m)')
    ax2.set_title('Diamond Shape (Y-Z Plane)')
    ax2.axis('equal')
    ax2.grid(True)
    ax2.legend()

    # 3. X position vs time
    ax3 = fig.add_subplot(3, 4, 3)
    ax3.plot(time, positions[:, 0], 'r-', linewidth=2)
    ax3.axvline(x=2, color='k', linestyle='--', alpha=0.3, label='Segment transitions')
    ax3.axvline(x=4, color='k', linestyle='--', alpha=0.3)
    ax3.axvline(x=6, color='k', linestyle='--', alpha=0.3)
    ax3.axvline(x=8, color='k', linestyle='--', alpha=0.3)
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('X (m)')
    ax3.set_title('X Position vs Time')
    ax3.grid(True)
    ax3.legend()

    # 4. Y position vs time
    ax4 = fig.add_subplot(3, 4, 4)
    ax4.plot(time, positions[:, 1], 'g-', linewidth=2)
    ax4.axvline(x=2, color='k', linestyle='--', alpha=0.3)
    ax4.axvline(x=4, color='k', linestyle='--', alpha=0.3)
    ax4.axvline(x=6, color='k', linestyle='--', alpha=0.3)
    ax4.axvline(x=8, color='k', linestyle='--', alpha=0.3)
    ax4.set_xlabel('Time (s)')
    ax4.set_ylabel('Y (m)')
    ax4.set_title('Y Position vs Time')
    ax4.grid(True)

    # 5. Z position vs time
    ax5 = fig.add_subplot(3, 4, 5)
    ax5.plot(time, positions[:, 2], 'b-', linewidth=2)
    ax5.axvline(x=2, color='k', linestyle='--', alpha=0.3)
    ax5.axvline(x=4, color='k', linestyle='--', alpha=0.3)
    ax5.axvline(x=6, color='k', linestyle='--', alpha=0.3)
    ax5.axvline(x=8, color='k', linestyle='--', alpha=0.3)
    ax5.set_xlabel('Time (s)')
    ax5.set_ylabel('Z (m)')
    ax5.set_title('Z Position vs Time')
    ax5.grid(True)

    # 6. Velocity X vs time
    ax6 = fig.add_subplot(3, 4, 6)
    ax6.plot(time, velocities[:, 0], 'r-', linewidth=2)
    ax6.axvline(x=2, color='k', linestyle='--', alpha=0.3)
    ax6.axvline(x=4, color='k', linestyle='--', alpha=0.3)
    ax6.axvline(x=6, color='k', linestyle='--', alpha=0.3)
    ax6.axvline(x=8, color='k', linestyle='--', alpha=0.3)
    ax6.set_xlabel('Time (s)')
    ax6.set_ylabel('vx (m/s)')
    ax6.set_title('X Velocity vs Time')
    ax6.grid(True)

    # 7. Velocity Y vs time
    ax7 = fig.add_subplot(3, 4, 7)
    ax7.plot(time, velocities[:, 1], 'g-', linewidth=2)
    ax7.axvline(x=2, color='k', linestyle='--', alpha=0.3)
    ax7.axvline(x=4, color='k', linestyle='--', alpha=0.3)
    ax7.axvline(x=6, color='k', linestyle='--', alpha=0.3)
    ax7.axvline(x=8, color='k', linestyle='--', alpha=0.3)
    ax7.set_xlabel('Time (s)')
    ax7.set_ylabel('vy (m/s)')
    ax7.set_title('Y Velocity vs Time')
    ax7.grid(True)

    # 8. Velocity Z vs time
    ax8 = fig.add_subplot(3, 4, 8)
    ax8.plot(time, velocities[:, 2], 'b-', linewidth=2)
    ax8.axvline(x=2, color='k', linestyle='--', alpha=0.3)
    ax8.axvline(x=4, color='k', linestyle='--', alpha=0.3)
    ax8.axvline(x=6, color='k', linestyle='--', alpha=0.3)
    ax8.axvline(x=8, color='k', linestyle='--', alpha=0.3)
    ax8.set_xlabel('Time (s)')
    ax8.set_ylabel('vz (m/s)')
    ax8.set_title('Z Velocity vs Time')
    ax8.grid(True)

    # 9. Acceleration X vs time
    ax9 = fig.add_subplot(3, 4, 9)
    ax9.plot(time, accelerations[:, 0], 'r-', linewidth=2)
    ax9.axvline(x=2, color='k', linestyle='--', alpha=0.3)
    ax9.axvline(x=4, color='k', linestyle='--', alpha=0.3)
    ax9.axvline(x=6, color='k', linestyle='--', alpha=0.3)
    ax9.axvline(x=8, color='k', linestyle='--', alpha=0.3)
    ax9.set_xlabel('Time (s)')
    ax9.set_ylabel('ax (m/s²)')
    ax9.set_title('X Acceleration vs Time')
    ax9.grid(True)

    # 10. Acceleration Y vs time
    ax10 = fig.add_subplot(3, 4, 10)
    ax10.plot(time, accelerations[:, 1], 'g-', linewidth=2)
    ax10.axvline(x=2, color='k', linestyle='--', alpha=0.3)
    ax10.axvline(x=4, color='k', linestyle='--', alpha=0.3)
    ax10.axvline(x=6, color='k', linestyle='--', alpha=0.3)
    ax10.axvline(x=8, color='k', linestyle='--', alpha=0.3)
    ax10.set_xlabel('Time (s)')
    ax10.set_ylabel('ay (m/s²)')
    ax10.set_title('Y Acceleration vs Time')
    ax10.grid(True)

    # 11. Acceleration Z vs time
    ax11 = fig.add_subplot(3, 4, 11)
    ax11.plot(time, accelerations[:, 2], 'b-', linewidth=2)
    ax11.axvline(x=2, color='k', linestyle='--', alpha=0.3)
    ax11.axvline(x=4, color='k', linestyle='--', alpha=0.3)
    ax11.axvline(x=6, color='k', linestyle='--', alpha=0.3)
    ax11.axvline(x=8, color='k', linestyle='--', alpha=0.3)
    ax11.set_xlabel('Time (s)')
    ax11.set_ylabel('az (m/s²)')
    ax11.set_title('Z Acceleration vs Time')
    ax11.grid(True)

    # 12. Speed and acceleration magnitude
    ax12 = fig.add_subplot(3, 4, 12)
    speed = np.linalg.norm(velocities, axis=1)
    ax12.plot(time, speed, 'purple', linewidth=2, label='Speed')
    ax12.axvline(x=2, color='k', linestyle='--', alpha=0.3)
    ax12.axvline(x=4, color='k', linestyle='--', alpha=0.3)
    ax12.axvline(x=6, color='k', linestyle='--', alpha=0.3)
    ax12.axvline(x=8, color='k', linestyle='--', alpha=0.3)
    ax12.set_xlabel('Time (s)')
    ax12.set_ylabel('Speed (m/s)')
    ax12.set_title('Speed vs Time')
    ax12.grid(True)
    ax12.legend()

    plt.tight_layout()
    plt.savefig('diamond_trajectory_results.png', dpi=300, bbox_inches='tight')
    print("Diamond trajectory plot saved to: diamond_trajectory_results.png")

    # Print summary statistics
    print(f"\nDiamond Trajectory Statistics:")
    print(f"  Duration: {t_max}s")
    print(f"  Max speed: {np.max(speed):.4f} m/s")
    print(f"  Max acceleration: {np.max(np.linalg.norm(accelerations, axis=1)):.4f} m/s²")

    return fig


if __name__ == "__main__":
    print("RBE 502 - Trajectory Planning Results")
    print("=" * 80)

    fig_circle = plot_circle_trajectory()
    fig_diamond = plot_diamond_trajectory()

    print("\n" + "=" * 80)
    print("All plots generated successfully!")
    print("Files saved:")
    print("  - circle_trajectory_results.png")
    print("  - diamond_trajectory_results.png")
    print("=" * 80)

    plt.show()
