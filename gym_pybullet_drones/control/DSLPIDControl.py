import math
import numpy as np
import pybullet as p
from scipy.spatial.transform import Rotation
from gym_pybullet_drones.control.BaseControl import BaseControl
from gym_pybullet_drones.utils.enums import DroneModel

class DSLPIDControl(BaseControl):
    """PID control class for Crazyflies.
    Contributors: SiQi Zhou, James Xu, Tracy Du, Mario Vukosavljev, Calvin Ngan, and Jingyuan Hou.
    """

    ################################################################################

    def __init__(self,
                 drone_model: DroneModel,
                 g: float=9.8
                 ):
        """Common control classes __init__ method.

        Parameters
        ----------
        drone_model : DroneModel
            The type of drone to control (detailed in an .urdf file in folder `assets`).
        g : float, optional
            The gravitational acceleration in m/s^2.

        """
        super().__init__(drone_model=drone_model, g=g)
        if self.DRONE_MODEL != DroneModel.CF2X and self.DRONE_MODEL != DroneModel.CF2P:
            print("[ERROR] in DSLPIDControl.__init__(), DSLPIDControl requires DroneModel.CF2X or DroneModel.CF2P")
            exit()
        
        # You can initialize more parameters here
        # gravitational acceleration constant
        self.g = g


        # BASELINE GAINS 
        
        BASELINE_P_COEFF_FOR = np.array([0.55, 0.55, 1.2])
        BASELINE_D_COEFF_FOR = np.array([0.336, 0.336, 0.63])
        BASELINE_P_COEFF_TOR = np.array([50000., 50000., 45000.])
        BASELINE_D_COEFF_TOR = np.array([2800., 2800., 4900.])

        # BASELINE 
        self.P_COEFF_FOR = BASELINE_P_COEFF_FOR
        self.D_COEFF_FOR = BASELINE_D_COEFF_FOR
        self.P_COEFF_TOR = BASELINE_P_COEFF_TOR
        self.D_COEFF_TOR = BASELINE_D_COEFF_TOR

        # Your code ends here
        ######################################################
        # Do not change these parameters below
        self.PWM2RPM_SCALE = 0.2685
        self.PWM2RPM_CONST = 4070.3
        self.MIN_PWM = 20000
        self.MAX_PWM = 65535
        if self.DRONE_MODEL == DroneModel.CF2X:
            self.MIXER_MATRIX = np.array([ 
                                    [-.5, -.5, -1],
                                    [-.5,  .5,  1],
                                    [.5, .5, -1],
                                    [.5, -.5,  1]
                                    ])
        elif self.DRONE_MODEL == DroneModel.CF2P:
            self.MIXER_MATRIX = np.array([
                                    [0, -1,  -1],
                                    [+1, 0, 1],
                                    [0,  1,  -1],
                                    [-1, 0, 1]
                                    ])
        self.reset()

    ################################################################################

    def reset(self):
        """Resets the control classes.

        The previous step's and integral errors for both position and attitude are set to zero.

        """
        super().reset()
        #### Store the last roll, pitch, and yaw ###################
        self.last_rpy = np.zeros(3)
        #### Initialized PID control variables #####################
        self.last_pos_e = np.zeros(3)
        self.integral_pos_e = np.zeros(3)
        self.last_rpy_e = np.zeros(3)
        self.integral_rpy_e = np.zeros(3)
    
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
                       target_acc = np.zeros(3)
                       ):
        """Computes the PID control action (as RPMs) for a single drone.

        This methods sequentially calls `_dslPIDPositionControl()` and `_dslPIDAttitudeControl()`.

        Parameters
        ----------
        control_timestep : float
            The time step at which control is computed.
        cur_pos : ndarray
            (3,1)-shaped array of floats containing the current position.
        cur_quat : ndarray
            (4,1)-shaped array of floats containing the current orientation as a quaternion.
        cur_vel : ndarray
            (3,1)-shaped array of floats containing the current velocity.
        cur_ang_vel : ndarray
            (3,1)-shaped array of floats containing the current angular velocity.
        target_pos : ndarray
            (3,1)-shaped array of floats containing the desired position.
        target_rpy : ndarray, optional
            (3,1)-shaped array of floats containing the desired orientation as roll, pitch, yaw.
        target_vel : ndarray, optional
            (3,1)-shaped array of floats containing the desired velocity.
        target_rpy_rates : ndarray, optional
            (3,1)-shaped array of floats containing the desired roll, pitch, and yaw rates.

        Returns
        -------
        ndarray
            (4,1)-shaped array of integers containing the RPMs to apply to each of the 4 motors.
        ndarray
            (3,1)-shaped array of floats containing the current XYZ position error.
        float
            The current yaw error.

        """
        self.control_counter += 1
        mass = self._getURDFParameter('m')
        target_thrust, computed_target_rpy, pos_e, cur_rotation = self._dslPIDPositionControl(control_timestep,
                                                                         cur_pos,
                                                                         cur_quat,
                                                                         cur_vel,
                                                                         target_pos,
                                                                         target_rpy,
                                                                         target_vel,
                                                                         target_acc,
                                                                         mass=mass
                                                                         )
        scalar_thrust = max(0., np.dot(target_thrust, cur_rotation[:,2]))
        thrust = (math.sqrt(scalar_thrust / (4*self.KF)) - self.PWM2RPM_CONST) / self.PWM2RPM_SCALE
        rpm = self._dslPIDAttitudeControl(control_timestep,
                                          thrust,
                                          cur_quat,
                                          cur_ang_vel,
                                          computed_target_rpy,
                                          target_rpy_rates
                                          )
        return rpm, pos_e, computed_target_rpy
    
    def _dslPIDPositionControl(self,
                               control_timestep,
                               cur_pos,
                               cur_quat,
                               cur_vel,
                               target_pos,
                               target_rpy,
                               target_vel,
                               target_acc,
                               mass = 0.29
                               ):
        """DSL's CF2.x PID position control.

        Parameters
        ----------
        control_timestep : float
            The time step at which control is computed.
        cur_pos : ndarray
            (3,1)-shaped array of floats containing the current position.
        cur_quat : ndarray
            (4,1)-shaped array of floats containing the current orientation as a quaternion.
        cur_vel : ndarray
            (3,1)-shaped array of floats containing the current velocity.
        target_pos : ndarray
            (3,1)-shaped array of floats containing the desired position.
        target_rpy : ndarray
            (3,1)-shaped array of floats containing the desired orientation as roll, pitch, yaw.
        target_vel : ndarray
            (3,1)-shaped array of floats containing the desired velocity.
        target_acc : ndarray
            (3,1)-shaped array of floats containing the desired acceleration.

        Returns
        -------
        float
            The target thrust along the drone z-axis.
        ndarray
            (3,1)-shaped array of floats containing the target roll, pitch, and yaw.
        float
            The current position error.
        ndarray
            (3,3)-shaped array of floats representing the current rotation matrix (from quaternion).

        """
        # Write your code here
        
        # position error
        pos_e = target_pos - cur_pos
        
        # velocity error
        vel_e = target_vel - cur_vel
        
        # Gravity compensation
        F_g = np.array([0., 0., mass * self.g])
        
        target_thrust = (self.P_COEFF_FOR * pos_e + 
                        self.D_COEFF_FOR * vel_e + 
                        mass * target_acc + 
                        F_g)
        
        cur_rotation = np.array(p.getMatrixFromQuaternion(cur_quat)).reshape(3, 3)
        
        thrust_magnitude = np.linalg.norm(target_thrust)
        if thrust_magnitude > 0:
            z_b_des = target_thrust / thrust_magnitude
        else:
            z_b_des = np.array([0., 0., 1.])
        
    
        x_c_des = np.array([np.cos(target_rpy[2]), np.sin(target_rpy[2]), 0.])
        
        y_b_des_cross = np.cross(z_b_des, x_c_des)
        y_b_des_norm = np.linalg.norm(y_b_des_cross)
        if y_b_des_norm > 1e-6:
            y_b_des = y_b_des_cross / y_b_des_norm
        else:
            y_b_des = np.array([0., 1., 0.])
        
        x_b_des = np.cross(y_b_des, z_b_des)
        
        R_des = np.column_stack([x_b_des, y_b_des, z_b_des])
        
        computed_target_rpy = np.zeros(3)
        
        sin_theta = -R_des[2, 0]
        if abs(sin_theta) >= 1:
            computed_target_rpy[1] = np.copysign(np.pi/2, sin_theta)
            computed_target_rpy[0] = 0
            computed_target_rpy[2] = np.arctan2(-R_des[0, 1], R_des[1, 1])
        else:
            computed_target_rpy[0] = np.arctan2(R_des[2, 1], R_des[2, 2])  # roll (phi)
            computed_target_rpy[1] = np.arcsin(-R_des[2, 0])  # pitch (theta)
            computed_target_rpy[2] = np.arctan2(R_des[1, 0], R_des[0, 0])  # yaw (psi)
        
        
        max_angle = np.pi / 7.2 

        computed_target_rpy[0] = np.clip(computed_target_rpy[0], -max_angle, max_angle)
        computed_target_rpy[1] = np.clip(computed_target_rpy[1], -max_angle, max_angle)
        
        # Your code ends here
        return target_thrust, computed_target_rpy, pos_e, cur_rotation

    def _dslPIDAttitudeControl(self,
                               control_timestep,
                               thrust,
                               cur_quat,
                               cur_ang_vel,
                               target_euler,
                               target_rpy_rates
                               ):
        """DSL's CF2.x PID attitude control.

        Parameters
        ----------
        control_timestep : float
            The time step at which control is computed.
        thrust : float
            The target thrust along the drone z-axis.
        cur_quat : ndarray
            (4,1)-shaped array of floats containing the current orientation as a quaternion.
        target_euler : ndarray
            (3,1)-shaped array of floats containing the computed target Euler angles.
        target_rpy_rates : ndarray
            (3,1)-shaped array of floats containing the desired roll, pitch, and yaw rates.

        Returns
        -------
        ndarray
            (4,1)-shaped array of integers containing the RPMs to apply to each of the 4 motors.

        """
        # Write your code here
        
        cur_rotation = np.array(p.getMatrixFromQuaternion(cur_quat)).reshape(3, 3)
        
        # Z-X-Y Euler angle sequence
        psi_d = target_euler[2]  # yaw
        phi_d = target_euler[0]  # roll
        theta_d = target_euler[1]  # pitch
        
        cos_psi = np.cos(psi_d)
        sin_psi = np.sin(psi_d)
        cos_phi = np.cos(phi_d)
        sin_phi = np.sin(phi_d)
        cos_theta = np.cos(theta_d)
        sin_theta = np.sin(theta_d)
        
        R_des = np.array([
            [cos_psi*cos_theta - sin_phi*sin_psi*sin_theta, 
             -cos_phi*sin_psi, 
             cos_psi*sin_theta + cos_theta*sin_phi*sin_psi],
            [cos_theta*sin_psi + cos_psi*sin_phi*sin_theta, 
             cos_phi*cos_psi, 
             sin_psi*sin_theta - cos_psi*cos_theta*sin_phi],
            [-cos_phi*sin_theta, 
             sin_phi, 
             cos_phi*cos_theta]
        ])
        
        R_e = R_des.T @ cur_rotation
        
        e_R = 0.5 * np.array([
            R_e[2, 1] - R_e[1, 2],
            R_e[0, 2] - R_e[2, 0],
            R_e[1, 0] - R_e[0, 1]
        ])
        

        cur_rpy = p.getEulerFromQuaternion(cur_quat)  # [roll, pitch, yaw]
        phi = cur_rpy[0]    # roll
        theta = cur_rpy[1]  # pitch

        c_phi = np.cos(phi)
        s_phi = np.sin(phi)
        c_theta = np.cos(theta)
        s_theta = np.sin(theta)

        W = np.array([
            [c_theta,  0,  -c_phi*s_theta],
            [0,        1,   s_phi],
            [s_theta,  0,   c_phi*c_theta]
        ])

        target_ang_vel_body = W @ target_rpy_rates

        cur_ang_vel_body = cur_rotation.T @ cur_ang_vel  # R^T transforms world→body

        e_omega = target_ang_vel_body - cur_ang_vel_body
        
        target_torques = -self.P_COEFF_TOR * e_R + self.D_COEFF_TOR * e_omega
        
        # Your code ends here
    ################################################################################
        target_torques = np.clip(target_torques, -3200, 3200)
        pwm = thrust + np.dot(self.MIXER_MATRIX, target_torques)
        pwm = np.clip(pwm, self.MIN_PWM, self.MAX_PWM)
        return self.PWM2RPM_SCALE * pwm + self.PWM2RPM_CONST
    
    ################################################################################

    def _one23DInterface(self,
                         thrust
                         ):
        """Utility function interfacing 1, 2, or 3D thrust input use cases.

        Parameters
        ----------
        thrust : ndarray
            Array of floats of length 1, 2, or 4 containing a desired thrust input.

        Returns
        -------
        ndarray
            (4,1)-shaped array of integers containing the PWM (not RPMs) to apply to each of the 4 motors.

        """
        DIM = len(np.array(thrust))
        pwm = np.clip((np.sqrt(np.array(thrust)/(self.KF*(4/DIM)))-self.PWM2RPM_CONST)/self.PWM2RPM_SCALE, self.MIN_PWM, self.MAX_PWM)
        if DIM in [1, 4]:
            return np.repeat(pwm, 4/DIM)
        elif DIM==2:
            return np.hstack([pwm, np.flip(pwm)])
        else:
            print("[ERROR] in DSLPIDControl._one23DInterface()")
            exit()