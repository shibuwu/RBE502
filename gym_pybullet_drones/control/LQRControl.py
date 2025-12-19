import math
import numpy as np
import pybullet as p
from scipy.linalg import solve_continuous_are
from gym_pybullet_drones.control.BaseControl import BaseControl
from gym_pybullet_drones.utils.enums import DroneModel


class LQRControl(BaseControl):
    """LQR control class for Crazyflies.

    Implements infinite-horizon Linear Quadratic Regulator (LQR) for quadrotor
    control linearized around hover equilibrium.
    """

    def __init__(self,
                 drone_model: DroneModel,
                 g: float = 9.8
                 ):
        """Initialize LQR controller.

        Parameters
        ----------
        drone_model : DroneModel
            The type of drone to control (detailed in an .urdf file in folder `assets`).
        g : float, optional
            The gravitational acceleration in m/s^2.
        """
        super().__init__(drone_model=drone_model, g=g)
        if self.DRONE_MODEL not in [DroneModel.CF2X, DroneModel.CF2P]:
            print("[ERROR] in LQRControl.__init__(), LQRControl requires DroneModel.CF2X or DroneModel.CF2P")
            exit()

        self.g = g

        self.mass = self._getURDFParameter('m')
        self.L = self._getURDFParameter('arm')
        Ixx = self._getURDFParameter('ixx')
        Iyy = self._getURDFParameter('iyy')
        Izz = self._getURDFParameter('izz')
        self.J = np.diag([Ixx, Iyy, Izz])  # Inertia matrix

        # Linearize dynamics around hover and compute LQR gain
        self.K = self._computeLQRGain()


        self.PWM2RPM_SCALE = 0.2685
        self.PWM2RPM_CONST = 4070.3
        self.MIN_PWM = 20000
        self.MAX_PWM = 65535

        if self.DRONE_MODEL == DroneModel.CF2X:
            self.MIXER_MATRIX = np.array([
                [-.5, -.5, -1],
                [-.5,  .5,  1],
                [ .5,  .5, -1],
                [ .5, -.5,  1]
            ])
        elif self.DRONE_MODEL == DroneModel.CF2P:
            self.MIXER_MATRIX = np.array([
                [0, -1,  -1],
                [1,  0,   1],
                [0,  1,  -1],
                [-1, 0,   1]
            ])


        self.MAX_THRUST_PERTURB_FRACTION = 0.5   # |ΔF| <= 0.5 * mg


        self.TORQUE_TO_PWM_SCALE = 4500.0        # Scaling factor: N·m → PWM units (tuned empirically)
        self.MAX_TORQUE_PWM = 3200.0             # Max torque in PWM units (matches DSLPID)

        self.reset()

    def reset(self):
        """Reset the control class."""
        super().reset()

    def _computeLQRGain(self):
        """Compute LQR gain matrix by linearizing around hover.

        State vector:
            x = [x, y, z, phi, theta, psi, vx, vy, vz, wx, wy, wz]^T (12 states)
        Input vector:
            u = [u1, tau_phi, tau_theta, tau_psi]^T (4 inputs),
        where u1 is thrust perturbation (total_thrust - m*g).

        Hover equilibrium:
            x_eq = [0, 0, 0, 0, 0, psi_0, 0, 0, 0, 0, 0, 0]^T
            u_eq = [0, 0, 0, 0]^T

        Returns
        -------
        K : ndarray
            (4, 12) LQR gain matrix
        """
        m = self.mass
        g = self.g
        Ixx, Iyy, Izz = self.J[0, 0], self.J[1, 1], self.J[2, 2]

        # Linearized continuous-time dynamics: x_dot = A*x + B*u
        # State: [x, y, z, phi, theta, psi, vx, vy, vz, wx, wy, wz]
        # Input: [u1, tau_phi, tau_theta, tau_psi]

        A = np.zeros((12, 12))

        # Position derivatives = velocity
        A[0, 6] = 1.0   # x_dot = vx
        A[1, 7] = 1.0   # y_dot = vy
        A[2, 8] = 1.0   # z_dot = vz

        # Angle derivatives from body angular velocities (Z-X-Y Euler angles)
        # From PDF: [wx, wy, wz]^T = T(phi,theta) * [phi_dot, theta_dot, psi_dot]^T
        # For small angles (cos≈1, sin≈0), T ≈ I, so:
        # phi_dot ≈ wx, theta_dot ≈ wy, psi_dot ≈ wz
        A[3, 9] = 1.0   # phi_dot ≈ wx (small angle)
        A[4, 10] = 1.0  # theta_dot ≈ wy (small angle)
        A[5, 11] = 1.0  # psi_dot ≈ wz (small angle)

        # Translational acceleration (hover linearization)
        # From Newton's equation: m*a = F_gravity + R*F_thrust
        # Linearizing R*[0,0,u1]^T around hover gives:
        # vx_dot = g * theta
        # vy_dot = -g * phi
        # vz_dot = u1 / m
        A[6, 4] = g      # vx_dot depends on theta
        A[7, 3] = -g     # vy_dot depends on phi

        # Control input matrix B
        B = np.zeros((12, 4))
        B[8, 0] = 1.0 / m        # vz_dot = u1 / m (thrust perturbation)
        B[9, 1] = 1.0 / Ixx      # wx_dot = tau_phi / Ixx (roll torque)
        B[10, 2] = 1.0 / Iyy     # wy_dot = tau_theta / Iyy (pitch torque)
        B[11, 3] = 1.0 / Izz     # wz_dot = tau_psi / Izz (yaw torque)


        ###################################################################
        # LQR weighting matrices (tuned for trajectory tracking)
        # ###################################################################

        Q = np.diag([
            70500.0, 70500.0, 300.0,  # x, y, z (position) 
            8.0, 8.0, 1.5,        # phi, theta, psi (orientation) 
            35.0, 50.0, 27.0,     # vx, vy, vz (velocity) 
            21.0, 21.0, 3.5       # wx, wy, wz (angular velocity) 
        ])


        R = np.diag([
            10.5,  # u1 (thrust perturbation) 
            8.5,   # tau_phi (roll torque) 
            8.5,   # tau_theta (pitch torque) 
            4.2    # tau_psi (yaw torque) 

        try:
            P = solve_continuous_are(A, B, Q, R)
            K = np.linalg.inv(R) @ B.T @ P
            print("[INFO] LQR gain computed successfully")
            print(f"[INFO] Gain matrix shape: {K.shape}")
            print("[INFO] Thrust gain (K[0,:]): position gains = [{K[0,0]:.2f}, {K[0,1]:.2f}, {K[0,2]:.2f}]")
            print(f"[INFO] Roll torque gain (K[1,:]): phi gain = {K[1,3]:.4f} N·m/rad")
            print(f"[INFO] Pitch torque gain (K[2,:]): theta gain = {K[2,4]:.4f} N·m/rad")
            return K

        except Exception as e:
            print(f"[ERROR] Failed to compute LQR gain: {e}")
            print("[WARNING] Using default gain matrix")
            return np.zeros((4, 12))

    def computeControl(self,
                       control_timestep,
                       cur_pos,
                       cur_quat,
                       cur_vel,
                       cur_ang_vel,
                       target_pos,
                       target_rpy=np.zeros(3),
                       target_vel=np.zeros(3),
                       target_rpy_rates=np.zeros(3),
                       target_acc=np.zeros(3)
                       ):
        """Computes the LQR control action (as RPMs) for a single drone."""
        self.control_counter += 1

        # Current orientation and rotation matrix
        cur_rpy = np.array(p.getEulerFromQuaternion(cur_quat))
        cur_rotation = np.array(p.getMatrixFromQuaternion(cur_quat)).reshape(3, 3)

        # Convert angular velocity from world frame to body frame
        cur_ang_vel_body = cur_rotation.T @ cur_ang_vel

        # Build state error: x - x_d
        # [x, y, z, phi, theta, psi, vx, vy, vz, wx, wy, wz]
        state_error = np.zeros(12)

        # Position error (world frame)
        state_error[0:3] = cur_pos - target_pos

        # Orientation error (small angles)
        state_error[3:6] = cur_rpy - target_rpy

        # Velocity error (world frame)
        state_error[6:9] = cur_vel - target_vel

        # Angular velocity error (body frame)
        state_error[9:12] = cur_ang_vel_body - target_rpy_rates

        # LQR control: u = -K e
        # u = [u1 (thrust perturbation in N), tau_phi (N·m), tau_theta (N·m), tau_psi (N·m)]
        u = -self.K @ state_error


        # Thrust perturbation (in Newtons)
        max_dF = self.MAX_THRUST_PERTURB_FRACTION * self.mass * self.g
        u0 = np.clip(u[0], -max_dF, max_dF)  # thrust perturbation

        thrust_total = self.mass * self.g + u0
        # Ensure we never ask for negative total thrust
        thrust_total = max(0.0, thrust_total)

        # Torques: Convert from N·m to PWM units and saturate
        torques_Nm = u[1:4]  # LQR outputs in N·m
        torques_pwm = torques_Nm * self.TORQUE_TO_PWM_SCALE  # Scale to PWM units
        torques_pwm = np.clip(torques_pwm, -self.MAX_TORQUE_PWM, self.MAX_TORQUE_PWM)



        F_des_world = np.array([0.0, 0.0, thrust_total])
        scalar_thrust = max(0.0, np.dot(F_des_world, cur_rotation[:, 2]))


        # scalar_thrust is *total* thrust, evenly split across 4 rotors
        thrust_pwm = (math.sqrt(scalar_thrust / (4.0 * self.KF))
                      - self.PWM2RPM_CONST) / self.PWM2RPM_SCALE

    
        pwm = thrust_pwm + np.dot(self.MIXER_MATRIX, torques_pwm)

        # Clip to allowed PWM range
        pwm = np.clip(pwm, self.MIN_PWM, self.MAX_PWM)

        
        rpm = self.PWM2RPM_SCALE * pwm + self.PWM2RPM_CONST

        # Return RPM, position error, and target orientation
        return rpm, state_error[0:3], target_rpy

    def computeControlFromState(self,
                                control_timestep,
                                state,
                                target_pos,
                                target_rpy=np.zeros(3),
                                target_vel=np.zeros(3),
                                target_rpy_rates=np.zeros(3),
                                target_acc=np.zeros(3)
                                ):
        """Interface function using a 20D state vector (gym-pybullet-drones format)."""
        return self.computeControl(control_timestep=control_timestep,
                                   cur_pos=state[0:3],
                                   cur_quat=state[3:7],
                                   cur_vel=state[10:13],
                                   cur_ang_vel=state[13:16],
                                   target_pos=target_pos,
                                   target_rpy=target_rpy,
                                   target_vel=target_vel,
                                   target_rpy_rates=target_rpy_rates,
                                   target_acc=target_acc
                                   )
