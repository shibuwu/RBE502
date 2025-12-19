#!/usr/bin/env python3
"""
Analyze flight logs and generate plots for RBE 502 Final Report.
Compares baseline PID controller vs. Kd reduced by 30%.
"""

import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation
import ast

def quaternion_to_euler(quat):
    """Convert quaternion [qx, qy, qz, qw] to Euler angles [roll, pitch, yaw]."""
    r = Rotation.from_quat(quat)
    return r.as_euler('xyz', degrees=False)

def load_flight_log(filepath):
    """Load flight log CSV and parse arrays."""
    data = {
        'time': [],
        'des_pos': [],
        'des_vel': [],
        'curr_pos': [],
        'curr_vel': [],
        'curr_rpy': [],
        'curr_ang_vel': []
    }

    with open(filepath, 'r') as f:
        lines = f.readlines()[1:]  # Skip header

        for line in lines:
            parts = line.strip().split(',', 1)
            time = float(parts[0])
            rest = parts[1]

            # Parse arrays using ast.literal_eval
            arrays = []
            bracket_count = 0
            current_array = ""

            for char in rest:
                if char == '[':
                    bracket_count += 1
                    current_array += char
                elif char == ']':
                    current_array += char
                    bracket_count -= 1
                    if bracket_count == 0:
                        # Parse space-separated array using numpy
                        array_str = current_array.strip('[]')
                        values = [float(x) for x in array_str.split() if x]
                        arrays.append(np.array(values))
                        current_array = ""
                elif bracket_count > 0:
                    current_array += char

            data['time'].append(time)
            data['des_pos'].append(arrays[0])
            data['des_vel'].append(arrays[1])
            data['curr_pos'].append(arrays[2])
            data['curr_vel'].append(arrays[3])

            # Convert quaternion to Euler angles
            quat = arrays[4]  # [qx, qy, qz, qw]
            rpy = quaternion_to_euler(quat)
            data['curr_rpy'].append(rpy)

    # Convert lists to numpy arrays
    for key in data:
        if key != 'time':
            data[key] = np.array(data[key])
        else:
            data[key] = np.array(data[key])

    # Compute angular velocities from attitude time derivatives
    dt = np.diff(data['time'])
    drpy = np.diff(data['curr_rpy'], axis=0)

    # Angular velocity approximation: ω ≈ dθ/dt for small angles
    ang_vel = np.zeros_like(data['curr_rpy'])
    ang_vel[1:] = drpy / dt[:, np.newaxis]
    ang_vel[0] = ang_vel[1]  # Use second value for first timestep

    data['curr_ang_vel'] = ang_vel

    return data

def compute_rmse(desired, actual):
    """Compute Root Mean Square Error."""
    error = desired - actual
    rmse = np.sqrt(np.mean(error**2, axis=0))
    return rmse

def plot_individual(data, label, color='blue'):
    """Generate plots for a single flight log."""

    fig = plt.figure(figsize=(20, 12))

    # ==================== POSITION PLOTS ====================
    # X Position
    ax1 = plt.subplot(4, 3, 1)
    ax1.plot(data['time'], data['des_pos'][:, 0], 'k--', linewidth=2, label='Desired')
    ax1.plot(data['time'], data['curr_pos'][:, 0], color=color, linewidth=1.5, label='Actual')
    ax1.set_ylabel('X Position (m)', fontsize=11)
    ax1.set_xlabel('Time (s)', fontsize=11)
    ax1.legend(fontsize=9)
    ax1.grid(True, alpha=0.3)
    ax1.set_title('X Position vs Time', fontsize=12, fontweight='bold')

    # Y Position
    ax2 = plt.subplot(4, 3, 2)
    ax2.plot(data['time'], data['des_pos'][:, 1], 'k--', linewidth=2, label='Desired')
    ax2.plot(data['time'], data['curr_pos'][:, 1], color=color, linewidth=1.5, label='Actual')
    ax2.set_ylabel('Y Position (m)', fontsize=11)
    ax2.set_xlabel('Time (s)', fontsize=11)
    ax2.legend(fontsize=9)
    ax2.grid(True, alpha=0.3)
    ax2.set_title('Y Position vs Time', fontsize=12, fontweight='bold')

    # Z Position
    ax3 = plt.subplot(4, 3, 3)
    ax3.plot(data['time'], data['des_pos'][:, 2], 'k--', linewidth=2, label='Desired')
    ax3.plot(data['time'], data['curr_pos'][:, 2], color=color, linewidth=1.5, label='Actual')
    ax3.set_ylabel('Z Position (m)', fontsize=11)
    ax3.set_xlabel('Time (s)', fontsize=11)
    ax3.legend(fontsize=9)
    ax3.grid(True, alpha=0.3)
    ax3.set_title('Z Position vs Time', fontsize=12, fontweight='bold')

    # ==================== VELOCITY PLOTS ====================
    # X Velocity
    ax4 = plt.subplot(4, 3, 4)
    ax4.plot(data['time'], data['des_vel'][:, 0], 'k--', linewidth=2, label='Desired')
    ax4.plot(data['time'], data['curr_vel'][:, 0], color=color, linewidth=1.5, label='Actual')
    ax4.set_ylabel('X Velocity (m/s)', fontsize=11)
    ax4.set_xlabel('Time (s)', fontsize=11)
    ax4.legend(fontsize=9)
    ax4.grid(True, alpha=0.3)
    ax4.set_title('X Velocity vs Time', fontsize=12, fontweight='bold')

    # Y Velocity
    ax5 = plt.subplot(4, 3, 5)
    ax5.plot(data['time'], data['des_vel'][:, 1], 'k--', linewidth=2, label='Desired')
    ax5.plot(data['time'], data['curr_vel'][:, 1], color=color, linewidth=1.5, label='Actual')
    ax5.set_ylabel('Y Velocity (m/s)', fontsize=11)
    ax5.set_xlabel('Time (s)', fontsize=11)
    ax5.legend(fontsize=9)
    ax5.grid(True, alpha=0.3)
    ax5.set_title('Y Velocity vs Time', fontsize=12, fontweight='bold')

    # Z Velocity
    ax6 = plt.subplot(4, 3, 6)
    ax6.plot(data['time'], data['des_vel'][:, 2], 'k--', linewidth=2, label='Desired')
    ax6.plot(data['time'], data['curr_vel'][:, 2], color=color, linewidth=1.5, label='Actual')
    ax6.set_ylabel('Z Velocity (m/s)', fontsize=11)
    ax6.set_xlabel('Time (s)', fontsize=11)
    ax6.legend(fontsize=9)
    ax6.grid(True, alpha=0.3)
    ax6.set_title('Z Velocity vs Time', fontsize=12, fontweight='bold')

    # ==================== ATTITUDE PLOTS ====================
    # Roll
    ax7 = plt.subplot(4, 3, 7)
    ax7.plot(data['time'], np.degrees(data['curr_rpy'][:, 0]), color=color, linewidth=1.5, label='Actual')
    ax7.axhline(y=0, color='k', linestyle='--', linewidth=2, label='Desired (0°)')
    ax7.set_ylabel('Roll (deg)', fontsize=11)
    ax7.set_xlabel('Time (s)', fontsize=11)
    ax7.legend(fontsize=9)
    ax7.grid(True, alpha=0.3)
    ax7.set_title('Roll Angle vs Time', fontsize=12, fontweight='bold')

    # Pitch
    ax8 = plt.subplot(4, 3, 8)
    ax8.plot(data['time'], np.degrees(data['curr_rpy'][:, 1]), color=color, linewidth=1.5, label='Actual')
    ax8.axhline(y=0, color='k', linestyle='--', linewidth=2, label='Desired (0°)')
    ax8.set_ylabel('Pitch (deg)', fontsize=11)
    ax8.set_xlabel('Time (s)', fontsize=11)
    ax8.legend(fontsize=9)
    ax8.grid(True, alpha=0.3)
    ax8.set_title('Pitch Angle vs Time', fontsize=12, fontweight='bold')

    # Yaw
    ax9 = plt.subplot(4, 3, 9)
    ax9.plot(data['time'], np.degrees(data['curr_rpy'][:, 2]), color=color, linewidth=1.5, label='Actual')
    ax9.axhline(y=0, color='k', linestyle='--', linewidth=2, label='Desired (0°)')
    ax9.set_ylabel('Yaw (deg)', fontsize=11)
    ax9.set_xlabel('Time (s)', fontsize=11)
    ax9.legend(fontsize=9)
    ax9.grid(True, alpha=0.3)
    ax9.set_title('Yaw Angle vs Time', fontsize=12, fontweight='bold')

    # ==================== ANGULAR VELOCITY PLOTS ====================
    # Roll Rate (ωx)
    ax10 = plt.subplot(4, 3, 10)
    ax10.plot(data['time'], np.degrees(data['curr_ang_vel'][:, 0]), color=color, linewidth=1.5, label='Actual')
    ax10.axhline(y=0, color='k', linestyle='--', linewidth=2, label='Desired (0°/s)')
    ax10.set_ylabel('Roll Rate (deg/s)', fontsize=11)
    ax10.set_xlabel('Time (s)', fontsize=11)
    ax10.legend(fontsize=9)
    ax10.grid(True, alpha=0.3)
    ax10.set_title('Roll Rate (ωx) vs Time', fontsize=12, fontweight='bold')

    # Pitch Rate (ωy)
    ax11 = plt.subplot(4, 3, 11)
    ax11.plot(data['time'], np.degrees(data['curr_ang_vel'][:, 1]), color=color, linewidth=1.5, label='Actual')
    ax11.axhline(y=0, color='k', linestyle='--', linewidth=2, label='Desired (0°/s)')
    ax11.set_ylabel('Pitch Rate (deg/s)', fontsize=11)
    ax11.set_xlabel('Time (s)', fontsize=11)
    ax11.legend(fontsize=9)
    ax11.grid(True, alpha=0.3)
    ax11.set_title('Pitch Rate (ωy) vs Time', fontsize=12, fontweight='bold')

    # Yaw Rate (ωz)
    ax12 = plt.subplot(4, 3, 12)
    ax12.plot(data['time'], np.degrees(data['curr_ang_vel'][:, 2]), color=color, linewidth=1.5, label='Actual')
    ax12.axhline(y=0, color='k', linestyle='--', linewidth=2, label='Desired (0°/s)')
    ax12.set_ylabel('Yaw Rate (deg/s)', fontsize=11)
    ax12.set_xlabel('Time (s)', fontsize=11)
    ax12.legend(fontsize=9)
    ax12.grid(True, alpha=0.3)
    ax12.set_title('Yaw Rate (ωz) vs Time', fontsize=12, fontweight='bold')

    plt.suptitle(f'{label} - Flight Performance', fontsize=14, fontweight='bold', y=0.995)
    plt.tight_layout()
    return fig


def plot_comparison(data1, data2, label1, label2):
    """Generate comparison plots for both flight logs."""

    fig = plt.figure(figsize=(20, 12))

    # ==================== POSITION PLOTS ====================
    # X Position
    ax1 = plt.subplot(4, 3, 1)
    ax1.plot(data1['time'], data1['des_pos'][:, 0], 'k--', linewidth=2, label='Desired')
    ax1.plot(data1['time'], data1['curr_pos'][:, 0], 'b-', linewidth=1.5, label=label1)
    ax1.plot(data2['time'], data2['curr_pos'][:, 0], 'r-', linewidth=1.5, label=label2)
    ax1.set_ylabel('X Position (m)', fontsize=10)
    ax1.set_xlabel('Time (s)', fontsize=10)
    ax1.legend(fontsize=8)
    ax1.grid(True, alpha=0.3)
    ax1.set_title('X Position vs Time', fontsize=11, fontweight='bold')

    # Y Position
    ax2 = plt.subplot(4, 3, 2)
    ax2.plot(data1['time'], data1['des_pos'][:, 1], 'k--', linewidth=2, label='Desired')
    ax2.plot(data1['time'], data1['curr_pos'][:, 1], 'b-', linewidth=1.5, label=label1)
    ax2.plot(data2['time'], data2['curr_pos'][:, 1], 'r-', linewidth=1.5, label=label2)
    ax2.set_ylabel('Y Position (m)', fontsize=10)
    ax2.set_xlabel('Time (s)', fontsize=10)
    ax2.legend(fontsize=8)
    ax2.grid(True, alpha=0.3)
    ax2.set_title('Y Position vs Time', fontsize=11, fontweight='bold')

    # Z Position
    ax3 = plt.subplot(4, 3, 3)
    ax3.plot(data1['time'], data1['des_pos'][:, 2], 'k--', linewidth=2, label='Desired')
    ax3.plot(data1['time'], data1['curr_pos'][:, 2], 'b-', linewidth=1.5, label=label1)
    ax3.plot(data2['time'], data2['curr_pos'][:, 2], 'r-', linewidth=1.5, label=label2)
    ax3.set_ylabel('Z Position (m)', fontsize=10)
    ax3.set_xlabel('Time (s)', fontsize=10)
    ax3.legend(fontsize=8)
    ax3.grid(True, alpha=0.3)
    ax3.set_title('Z Position vs Time', fontsize=11, fontweight='bold')

    # ==================== VELOCITY PLOTS ====================
    # X Velocity
    ax4 = plt.subplot(4, 3, 4)
    ax4.plot(data1['time'], data1['des_vel'][:, 0], 'k--', linewidth=2, label='Desired')
    ax4.plot(data1['time'], data1['curr_vel'][:, 0], 'b-', linewidth=1.5, label=label1)
    ax4.plot(data2['time'], data2['curr_vel'][:, 0], 'r-', linewidth=1.5, label=label2)
    ax4.set_ylabel('X Velocity (m/s)', fontsize=10)
    ax4.set_xlabel('Time (s)', fontsize=10)
    ax4.legend(fontsize=8)
    ax4.grid(True, alpha=0.3)
    ax4.set_title('X Velocity vs Time', fontsize=11, fontweight='bold')

    # Y Velocity
    ax5 = plt.subplot(4, 3, 5)
    ax5.plot(data1['time'], data1['des_vel'][:, 1], 'k--', linewidth=2, label='Desired')
    ax5.plot(data1['time'], data1['curr_vel'][:, 1], 'b-', linewidth=1.5, label=label1)
    ax5.plot(data2['time'], data2['curr_vel'][:, 1], 'r-', linewidth=1.5, label=label2)
    ax5.set_ylabel('Y Velocity (m/s)', fontsize=10)
    ax5.set_xlabel('Time (s)', fontsize=10)
    ax5.legend(fontsize=8)
    ax5.grid(True, alpha=0.3)
    ax5.set_title('Y Velocity vs Time', fontsize=11, fontweight='bold')

    # Z Velocity
    ax6 = plt.subplot(4, 3, 6)
    ax6.plot(data1['time'], data1['des_vel'][:, 2], 'k--', linewidth=2, label='Desired')
    ax6.plot(data1['time'], data1['curr_vel'][:, 2], 'b-', linewidth=1.5, label=label1)
    ax6.plot(data2['time'], data2['curr_vel'][:, 2], 'r-', linewidth=1.5, label=label2)
    ax6.set_ylabel('Z Velocity (m/s)', fontsize=10)
    ax6.set_xlabel('Time (s)', fontsize=10)
    ax6.legend(fontsize=8)
    ax6.grid(True, alpha=0.3)
    ax6.set_title('Z Velocity vs Time', fontsize=11, fontweight='bold')

    # ==================== ATTITUDE PLOTS ====================
    # Roll
    ax7 = plt.subplot(4, 3, 7)
    ax7.plot(data1['time'], np.degrees(data1['curr_rpy'][:, 0]), 'b-', linewidth=1.5, label=label1)
    ax7.plot(data2['time'], np.degrees(data2['curr_rpy'][:, 0]), 'r-', linewidth=1.5, label=label2)
    ax7.axhline(y=0, color='k', linestyle='--', linewidth=2, label='Desired (0°)')
    ax7.set_ylabel('Roll (deg)', fontsize=10)
    ax7.set_xlabel('Time (s)', fontsize=10)
    ax7.legend(fontsize=8)
    ax7.grid(True, alpha=0.3)
    ax7.set_title('Roll Angle vs Time', fontsize=11, fontweight='bold')

    # Pitch
    ax8 = plt.subplot(4, 3, 8)
    ax8.plot(data1['time'], np.degrees(data1['curr_rpy'][:, 1]), 'b-', linewidth=1.5, label=label1)
    ax8.plot(data2['time'], np.degrees(data2['curr_rpy'][:, 1]), 'r-', linewidth=1.5, label=label2)
    ax8.axhline(y=0, color='k', linestyle='--', linewidth=2, label='Desired (0°)')
    ax8.set_ylabel('Pitch (deg)', fontsize=10)
    ax8.set_xlabel('Time (s)', fontsize=10)
    ax8.legend(fontsize=8)
    ax8.grid(True, alpha=0.3)
    ax8.set_title('Pitch Angle vs Time', fontsize=11, fontweight='bold')

    # Yaw
    ax9 = plt.subplot(4, 3, 9)
    ax9.plot(data1['time'], np.degrees(data1['curr_rpy'][:, 2]), 'b-', linewidth=1.5, label=label1)
    ax9.plot(data2['time'], np.degrees(data2['curr_rpy'][:, 2]), 'r-', linewidth=1.5, label=label2)
    ax9.axhline(y=0, color='k', linestyle='--', linewidth=2, label='Desired (0°)')
    ax9.set_ylabel('Yaw (deg)', fontsize=10)
    ax9.set_xlabel('Time (s)', fontsize=10)
    ax9.legend(fontsize=8)
    ax9.grid(True, alpha=0.3)
    ax9.set_title('Yaw Angle vs Time', fontsize=11, fontweight='bold')

    # ==================== 3D TRAJECTORY PLOT ====================
    ax10 = plt.subplot(4, 3, 10, projection='3d')
    ax10.plot(data1['des_pos'][:, 0], data1['des_pos'][:, 1], data1['des_pos'][:, 2],
              'k--', linewidth=2, label='Desired')
    ax10.plot(data1['curr_pos'][:, 0], data1['curr_pos'][:, 1], data1['curr_pos'][:, 2],
              'b-', linewidth=1.5, label=label1)
    ax10.plot(data2['curr_pos'][:, 0], data2['curr_pos'][:, 1], data2['curr_pos'][:, 2],
              'r-', linewidth=1.5, label=label2)
    ax10.set_xlabel('X (m)', fontsize=9)
    ax10.set_ylabel('Y (m)', fontsize=9)
    ax10.set_zlabel('Z (m)', fontsize=9)
    ax10.legend(fontsize=8)
    ax10.set_title('3D Trajectory', fontsize=11, fontweight='bold')

    # ==================== POSITION ERROR MAGNITUDE ====================
    ax11 = plt.subplot(4, 3, 11)
    pos_error1 = np.linalg.norm(data1['des_pos'] - data1['curr_pos'], axis=1)
    pos_error2 = np.linalg.norm(data2['des_pos'] - data2['curr_pos'], axis=1)
    ax11.plot(data1['time'], pos_error1, 'b-', linewidth=1.5, label=label1)
    ax11.plot(data2['time'], pos_error2, 'r-', linewidth=1.5, label=label2)
    ax11.set_ylabel('Position Error (m)', fontsize=10)
    ax11.set_xlabel('Time (s)', fontsize=10)
    ax11.legend(fontsize=8)
    ax11.grid(True, alpha=0.3)
    ax11.set_title('Position Error Magnitude vs Time', fontsize=11, fontweight='bold')

    # ==================== XY TRAJECTORY (TOP VIEW) ====================
    ax12 = plt.subplot(4, 3, 12)
    ax12.plot(data1['des_pos'][:, 0], data1['des_pos'][:, 1], 'k--', linewidth=2, label='Desired')
    ax12.plot(data1['curr_pos'][:, 0], data1['curr_pos'][:, 1], 'b-', linewidth=1.5, label=label1)
    ax12.plot(data2['curr_pos'][:, 0], data2['curr_pos'][:, 1], 'r-', linewidth=1.5, label=label2)
    ax12.set_xlabel('X (m)', fontsize=10)
    ax12.set_ylabel('Y (m)', fontsize=10)
    ax12.legend(fontsize=8)
    ax12.grid(True, alpha=0.3)
    ax12.axis('equal')
    ax12.set_title('XY Trajectory (Top View)', fontsize=11, fontweight='bold')

    plt.tight_layout()
    return fig

def generate_report_summary(data1, data2, label1, label2):
    """Generate RMSE summary for the report."""

    # Compute RMSE for both datasets
    rmse1_pos = compute_rmse(data1['des_pos'], data1['curr_pos'])
    rmse2_pos = compute_rmse(data2['des_pos'], data2['curr_pos'])

    rmse1_vel = compute_rmse(data1['des_vel'], data1['curr_vel'])
    rmse2_vel = compute_rmse(data2['des_vel'], data2['curr_vel'])

    # Overall position RMSE (magnitude)
    rmse1_pos_total = np.sqrt(np.sum(rmse1_pos**2))
    rmse2_pos_total = np.sqrt(np.sum(rmse2_pos**2))

    print("\n" + "="*80)
    print("REAL-WORLD FLIGHT TEST RESULTS - RBE 502 Final Report")
    print("="*80)

    print(f"\n{label1}:")
    print("-" * 80)
    print(f"  Position RMSE:")
    print(f"    X: {rmse1_pos[0]:.6f} m")
    print(f"    Y: {rmse1_pos[1]:.6f} m")
    print(f"    Z: {rmse1_pos[2]:.6f} m")
    print(f"    Total: {rmse1_pos_total:.6f} m")
    print(f"\n  Velocity RMSE:")
    print(f"    Vx: {rmse1_vel[0]:.6f} m/s")
    print(f"    Vy: {rmse1_vel[1]:.6f} m/s")
    print(f"    Vz: {rmse1_vel[2]:.6f} m/s")

    print(f"\n{label2}:")
    print("-" * 80)
    print(f"  Position RMSE:")
    print(f"    X: {rmse2_pos[0]:.6f} m")
    print(f"    Y: {rmse2_pos[1]:.6f} m")
    print(f"    Z: {rmse2_pos[2]:.6f} m")
    print(f"    Total: {rmse2_pos_total:.6f} m")
    print(f"\n  Velocity RMSE:")
    print(f"    Vx: {rmse2_vel[0]:.6f} m/s")
    print(f"    Vy: {rmse2_vel[1]:.6f} m/s")
    print(f"    Vz: {rmse2_vel[2]:.6f} m/s")

    print("\n" + "="*80)
    print("GAIN TUNING ANALYSIS")
    print("="*80)

    improvement_x = ((rmse1_pos[0] - rmse2_pos[0]) / rmse1_pos[0]) * 100
    improvement_y = ((rmse1_pos[1] - rmse2_pos[1]) / rmse1_pos[1]) * 100
    improvement_z = ((rmse1_pos[2] - rmse2_pos[2]) / rmse1_pos[2]) * 100
    improvement_total = ((rmse1_pos_total - rmse2_pos_total) / rmse1_pos_total) * 100

    print(f"\nEffect of reducing Kd by 30%:")
    print(f"  X Position RMSE: {improvement_x:+.2f}% ({'improved' if improvement_x > 0 else 'degraded'})")
    print(f"  Y Position RMSE: {improvement_y:+.2f}% ({'improved' if improvement_y > 0 else 'degraded'})")
    print(f"  Z Position RMSE: {improvement_z:+.2f}% ({'improved' if improvement_z > 0 else 'degraded'})")
    print(f"  Total Position RMSE: {improvement_total:+.2f}% ({'improved' if improvement_total > 0 else 'degraded'})")
    print("\n" + "="*80 + "\n")

    return {
        'baseline': {'pos': rmse1_pos, 'vel': rmse1_vel, 'total': rmse1_pos_total},
        'reduced_kd': {'pos': rmse2_pos, 'vel': rmse2_vel, 'total': rmse2_pos_total}
    }

if __name__ == "__main__":
    # Load flight logs
    print("Loading flight logs...")
    data1 = load_flight_log("Shibani Senthilbabu/flight_log_20251209_140617.csv")
    data2 = load_flight_log("Shibani Senthilbabu/flight_log_20251209_140843.csv")

    # Generate individual plots for baseline
    print("Generating baseline plot...")
    fig1 = plot_individual(data1, "Baseline PID Controller", color='blue')
    output_path1 = "Shibani Senthilbabu/baseline_flight_performance.png"
    plt.savefig(output_path1, dpi=300, bbox_inches='tight')
    print(f"Saved baseline plot to: {output_path1}")
    plt.close(fig1)

    # Generate individual plots for reduced Kd
    print("Generating reduced Kd plot...")
    fig2 = plot_individual(data2, "PID with Kd Reduced by 30%", color='red')
    output_path2 = "Shibani Senthilbabu/reduced_kd_flight_performance.png"
    plt.savefig(output_path2, dpi=300, bbox_inches='tight')
    print(f"Saved reduced Kd plot to: {output_path2}")
    plt.close(fig2)

    # Generate comparison plot
    print("Generating comparison plot...")
    fig3 = plot_comparison(data1, data2,
                          label1="Baseline PID",
                          label2="Kd Reduced 30%")
    output_path3 = "Shibani Senthilbabu/flight_comparison_plots.png"
    plt.savefig(output_path3, dpi=300, bbox_inches='tight')
    print(f"Saved comparison plot to: {output_path3}")
    plt.close(fig3)

    # Generate RMSE report
    rmse_results = generate_report_summary(data1, data2,
                                          label1="Baseline PID Controller",
                                          label2="PID with Kd Reduced by 30%")

    print("\nAnalysis complete!")
    print("\nGenerated files:")
    print(f"  1. {output_path1}")
    print(f"  2. {output_path2}")
    print(f"  3. {output_path3}")
