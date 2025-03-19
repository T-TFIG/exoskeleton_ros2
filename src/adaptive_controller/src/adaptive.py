#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Float32MultiArray, Float32

import sys
import time
import pyCandle
import numpy as np
from scipy import linalg
from scipy.integrate import odeint
from Filter import OneEuroFilter, LowPassFilter, AlphaBetaFilter  # Import your OneEuroFilter class


class AdaptiveController(Node):

    def __init__(self, initial_position=0.0, initial_velocity=0.0):
        super().__init__('adaptive_controller')
        
        # Subscriber to the reference position
        self.command_subscriber = self.create_subscription(
            Float32MultiArray, 'motion_state', self.command_callback, 10)
        self.reference_position = 0.0

        # Publishers
        self.publisher_velocity = self.create_publisher(
            Float32MultiArray, 'velocity_output', 10)
        self.publisher_reference_velocity = self.create_publisher(
            Float32, 'velocity', 10)

        # Timer
        timer_period = 0.0125  # seconds
        self.dt = timer_period
        self.timer = self.create_timer(timer_period, self.timer_callback)

        # Setpoint and system parameters
        self.setpoint = 0.0
        self.omega_n = 4.0
        self.zeta = 1.0

        self.Am_matrix = np.array([[0, 1],
                                   [-self.omega_n**2, -2*self.zeta*self.omega_n]])
        self.Bm_matrix = np.array([[0], [self.omega_n**2]])
        self.Cm_matrix = np.array([1, 0])
        self.Dm_matrix = np.array([0])
        self.sim = np.zeros(2)

        # Mechanical properties
        self.gravity = 9.81
        self.L = 0.115  # 11.5 cm

        # State variables
        self.x = np.zeros((2, 1))
        self.error_matrix = np.zeros((2, 1))
        self.position = initial_position
        self.past_position = initial_position
        self.velocity = initial_velocity
        self.last_position = initial_position
        self.velocity_list = []
    
        # Adaptation gains
        self.gain_kx = 1.0      
        self.gain_kr = 1.5       
        self.gain_T_static = 0
        self.gain_w1 = 5.0       
        self.gain_w2 = 0.0 

        # Sigma parameters
        self.sigma_x = 0.5      
        self.sigma_r = 0.5      
        self.sigma_T_static = 0.2 
        self.sigma_w1 = 0.5     
        self.sigma_w2 = 0.5

        # Adaptive parameter storage
        self.Kx = np.zeros((1, 2))
        self.Kr = 0.0
        self.T_static = 0.00            
        self.W1 = 0.3               
        self.W2 = 0.0 

        # Deadbands
        self.position_deadband = 0.01   
        self.velocity_deadband = 0.03

        # Initialize motor
        self.candle = self.initialize_motor()

        self.ref_pos = 0.0
        self.ref_vel = 0.0

        # Initialize the velocity filter.
        # Use the current time and the initial velocity.
        current_time = time.time()
        self.one_euro_filter = OneEuroFilter(
            current_time, self.velocity, dx0=0.0, 
            min_cutoff=15.0, beta=4.0, d_cutoff=0.1)
        self.low_pass_filter = LowPassFilter(alpha=0.1, initial_value=self.velocity)
        self.AlphaBetaFilter = AlphaBetaFilter(alpha=0.3, beta=0.05, initial_value=self.velocity)

    def initialize_motor(self):
        try:
            candle = pyCandle.Candle(pyCandle.CAN_BAUD_1M, True)
            ids = candle.ping()
            if len(ids) == 0:  # If no drives found, exit.
                sys.exit("EXIT FAILURE: No drives found")

            for id in ids:
                candle.addMd80(id)

            # Reset encoder to zero.
            start_time = time.time()
            timeout = 5.0  # 5 seconds timeout
            while abs(candle.md80s[0].getPosition()) > 0.05:
                print(candle.md80s[0].getPosition())
                candle.controlMd80SetEncoderZero(ids[0])
                if time.time() - start_time > timeout:
                    sys.exit("EXIT FAILURE: Timeout while zeroing encoder")

            # Set mode and enable motor
            candle.controlMd80Mode(ids[0], pyCandle.IMPEDANCE)
            candle.controlMd80Enable(ids[0], True)
            candle.md80s[0].setImpedanceControllerParams(0, 0)
            candle.begin()

            return candle

        except Exception as e:
            sys.exit(f"EXIT FAILURE: Motor initialization error - {str(e)}")

    def state_derivative(self, sim, t, u):
        return (self.Am_matrix @ sim.reshape(-1, 1) + self.Bm_matrix * u).flatten()

    def update_state(self, setpoint):
        t_span = [0, self.dt]
        sol = odeint(self.state_derivative, self.sim, t_span, args=(setpoint,))
        self.sim = sol[-1]
        return self.sim[0], self.sim[1]

    def radial_basis_T_static(self):
        return self.L * np.sign(self.velocity)

    def radial_basis_function_weight1(self):
        return self.gravity * self.L
    
    def radial_basis_function_weight2(self):
        return -self.velocity

    def finding_lyapunov_equation(self):
        Q = np.array([[1.0, 0],
                      [0, 1.0]])
        P = linalg.solve_continuous_lyapunov(self.Am_matrix.T, -Q)
        return P

    def update_laws(self, error, X, r):
        error = error.reshape(2, 1)
        X = X.reshape(2, 1)
        P = self.finding_lyapunov_equation()

        radial_T_static = self.radial_basis_T_static()
        radial_weight1 = self.radial_basis_function_weight1()
        radial_weight2 = self.radial_basis_function_weight2()
        
        delta_Kx = (-self.gain_kx * (self.Bm_matrix.T @ P @ error @ np.sign(X.T)) +
                    self.gain_kx * self.sigma_x * np.linalg.norm(error) * self.Kx)
        delta_Kr = (-self.gain_kr * float(self.Bm_matrix.T @ P @ error) * np.sign(r) +
                    self.gain_kr * self.sigma_r * np.linalg.norm(error) * self.Kr)
        delta_T_static = (-self.gain_T_static * float(self.Bm_matrix.T @ P @ error) * radial_T_static +
                          self.gain_T_static * self.sigma_T_static * np.linalg.norm(error) * self.T_static)
        delta_W1 = (-self.gain_w1 * float(self.Bm_matrix.T @ P @ error) * radial_weight1 +
                    self.gain_w1 * self.sigma_w1 * np.linalg.norm(error) * self.W1)
        delta_W2 = (-self.gain_w2 * float(self.Bm_matrix.T @ P @ error) * radial_weight2 +
                    self.gain_w2 * self.sigma_w2 * np.linalg.norm(error) * self.W2)

        self.Kx -= delta_Kx * self.dt
        self.Kr -= delta_Kr * self.dt
        self.T_static -= delta_T_static * self.dt
        self.W1 -= delta_W1 * self.dt
        self.W2 -= delta_W2 * self.dt
        
        return self.Kx, self.Kr, self.T_static, self.W1, self.W2
    
    def input_torque(self, Kx, Kr, T_static, W1, W2):
        radial_T_static = self.radial_basis_T_static()
        radial_weight1 = self.radial_basis_function_weight1()
        radial_weight2 = self.radial_basis_function_weight2()
        x = self.x.reshape(2, 1)
        torque = float((Kx @ x) + (Kr * self.setpoint) +
                       (T_static * radial_T_static) + (W1 * radial_weight1) + (W2 * radial_weight2))
        max_torque = 3.0
        return np.clip(torque, -max_torque, max_torque)

    def velocity_data(self):
        # Not used directly in this implementation but kept for reference.
        raw_velocity = (self.position - self.last_position) / self.dt
        self.velocity_list.append(raw_velocity)
        if len(self.velocity_list) > 100:
            self.velocity_list.pop(0)
        self.velocity = raw_velocity
        self.last_position = self.position
        return self.velocity

    def command_callback(self, msg):
        q = -msg.data[0]
        qd = -msg.data[1]
        self.ref_pos = round(q, 5)
        self.ref_vel = round(qd, 5)

    def timer_callback(self):
        current_time = time.time()
        self.position = round(self.candle.md80s[0].getPosition(), 5)
        raw_velocity = round(self.candle.md80s[0].getVelocity(), 5)
        # Use OneEuroFilter to smooth the raw velocity.
        self.velocity = self.one_euro_filter(current_time, raw_velocity)
        # self.velocity = self.AlphaBetaFilter(raw_velocity)
        # self.velocity = raw_velocity

        # Compute errors (with deadband)
        pos_error = self.ref_pos - self.position
        vel_error = self.ref_vel - self.velocity

        position_error = pos_error * (abs(pos_error) > self.position_deadband)
        velocity_error = vel_error * (abs(vel_error) > self.velocity_deadband)

        self.error_matrix = np.array([[position_error], [velocity_error]])
        self.x = np.array([[self.position], [self.velocity]])

        # Update adaptive laws and compute the torque command.
        Kx, Kr, T_static, W1, W2 = self.update_laws(self.error_matrix, self.x, self.ref_pos)
        input_torque = self.input_torque(Kx, Kr, T_static, W1, W2)
        self.get_logger().info('Torque: "%s"' % input_torque)
        self.get_logger().info('Kr: "%s"' % Kr)
        self.candle.md80s[0].setTargetTorque(input_torque)

        # Publish velocity information.
        vel_msg = Float32MultiArray()
        vel_msg.data = [float(self.ref_pos), float(self.ref_vel),
                        float(self.position), float(self.velocity), 
                        float(W1), float(Kr), float(Kx@self.x)]
        self.publisher_velocity.publish(vel_msg)

        ref_vel_msg = Float32()
        ref_vel_msg.data = float(self.velocity)
        self.publisher_reference_velocity.publish(ref_vel_msg)


def main():
    rclpy.init()
    node = AdaptiveController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
