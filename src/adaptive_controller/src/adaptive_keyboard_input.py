#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Float32, Float32MultiArray

import sys
import pyCandle
import time
import numpy as np
from scipy import linalg
from scipy.integrate import odeint
from Filter import OneEuroFilter, LowPassFilter, AlphaBetaFilter  # Import your OneEuroFilter class


class AdaptiveController(Node):

    def __init__(self, initial_position=0.0, initial_velocity=0.0):
        super().__init__('adaptive_controller')
        
        # Subscriber to the reference position
        self.command_subscriber = self.create_subscription(Float32, 'raw_force_sensor', self.command_callback, 10)
        self.reference_position = 0.0

        # Publisher
        self.publisher_velocity = self.create_publisher(
            Float32MultiArray, 'velocity_output', 10)
        self.publisher_reference_velocity = self.create_publisher(Float32, 'reference_velocity', 10)

        # Timer
        timer_period = 0.01  # seconds
        self.dt = timer_period
        self.timer = self.create_timer(timer_period, self.timer_callback)


        # Outer parameter used
        
        # setpoint
        self.setpoint = 0.0

        # second-order system properties
        self.omega_n = 4.0
        self.zeta = 1.0

        self.Am_matrix = np.array([[0, 1], [-self.omega_n**2, -2*self.zeta*self.omega_n]])
        self.Bm_matrix = np.array([[0], [self.omega_n**2]])
        self.Cm_matrix = np.array([1, 0])
        self.Dm_matrix = np.array([0])
        self.sim = np.zeros(2)

        # mechanical properties
        self.gravity = 9.81
        self.L = 0.12 # 11.5 cm

        # basic parameter properties
        self.x = np.zeros((2, 1))
        self.error_matrix = np.zeros((2, 1))
        self.position = initial_position
        self.past_position = initial_position
        self.velocity = initial_velocity
        self.last_position = initial_position
        self.velocity_list = []
    
        # Adaptation gains
        self.gain_kx = 1.75      
        self.gain_kr = 1.5       
        self.gain_T_static = 0
        self.gain_w1 = 2.5       
        self.gain_w2 = 0.0 

        # Sigma parameters
        self.sigma_x = 1.0
        self.sigma_r = 0.5      
        self.sigma_T_static = 0.2 
        self.sigma_w1 = 1.5     
        self.sigma_w2 = 0.5

        # For storing adaptive parameters
        self.Kx = np.zeros((1, 2))
        self.Kr = 0.0
        self.T_static = 0.00            
        self.W1 = 0.0               
        self.W2 = 0.0 

        # Deadbands
        self.position_deadband = 0.01   
        self.velocity_deadband = 0.05


        # initialize motor
        self.candle = self.initialize_motor()
        current_time = time.time()
        self.one_euro_filter = OneEuroFilter(
            current_time, self.velocity, dx0=0.0, 
            min_cutoff=15.0, beta=4.0, d_cutoff=0.1)



    # Initialize cubemars motor
    def initialize_motor(self):
        candle = pyCandle.Candle(pyCandle.CAN_BAUD_1M, True)
        ids = candle.ping()
        if len(ids) == 0:  # If no drives found -> quit
            sys.exit("EXIT FAILURE")

        for id in ids:
            candle.addMd80(id)

        # Reset encoder at current position
        candle.controlMd80SetEncoderZero(ids[0])

        candle.controlMd80Mode(ids[0], pyCandle.IMPEDANCE)
        candle.controlMd80Enable(ids[0], True)

        candle.md80s[0].setImpedanceControllerParams(0, 0)

        # let's begin the control
        candle.begin()

        return candle

    # State derivative
    def state_derivative(self, sim, t, u):
        return (self.Am_matrix @ sim.reshape(-1,1) + self.Bm_matrix * u).flatten()

    # Update the state of the system
    def update_state(self, setpoint):
        # Use scipy's odeint for stable integration
        t_span = [0, self.dt]
        sol = odeint(self.state_derivative, self.sim, t_span, args=(setpoint,))
        self.sim = sol[-1]  # Update state with final valuess
        return self.sim[0], self.sim[1]


    # Adaptive radial function
    def radial_basis_T_static(self):
        return self.L*np.sign(self.velocity)

    def radial_basis_function_weight1(self):
        return self.gravity * self.L
    
    def radial_basis_function_weight2(self):
        return -self.velocity


    def converted_to_real_weight(self, weight):
        return weight / np.sin(self.position)

    # Lyapunov function
    def finding_lyapunov_equation(self):
        """Solve the Lyapunov equation AT*P + PA = -Q"""
        Q = np.array([[1.0, 0],    # Increased Q matrix weights
                      [0, 1.0]])    # for faster adaptation
        P = linalg.solve_continuous_lyapunov(self.Am_matrix.T, -Q)
        return P
    
    def Lyapunov_dot_function(self):
        Q = np.array([[1.0, 0],    # Increased Q mat
                        [0, 1.0]])    # for faster adaptation
        return -0.5*self.error_matrix.T @ Q @ self.error_matrix




    # Update law
    def update_laws(self, error, X, r):
        """Update adaptive parameters"""
        # Reshape vectors for consistent matrix operations
        error = error.reshape(2, 1)
        X = X.reshape(2, 1)
        
        # Get Lyapunov matrix
        P = self.finding_lyapunov_equation()

        # Calculate RBF
        radial_T_static = self.radial_basis_T_static()
        radial_weight1 = self.radial_basis_function_weight1()
        radial_weight2 = self.radial_basis_function_weight2()
        
        #Norm factor
        norm_factor = 1.0 + r**2
        norm_X2 = 1.0 + float((X.T @ X))    # = 1 + x^2 + v^2

        
        # Compute adaptive laws with proper matrix operations
        # then
        delta_Kx = (-self.gain_kx * (self.Bm_matrix.T @ P @ error @ X.T) / norm_X2 + self.gain_kx * self.sigma_x * np.linalg.norm(error) * self.Kx)
        raw_Kr_update = float(self.Bm_matrix.T @ P @ error) * np.sign(r)
        delta_Kr = (-self.gain_kr * raw_Kr_update / norm_factor + self.gain_kr * self.sigma_r * np.linalg.norm(error) * self.Kr)
        delta_T_static = -self.gain_T_static * float(self.Bm_matrix.T @ P @ error) * radial_T_static + self.gain_T_static * self.sigma_T_static * np.linalg.norm(error) * self.T_static
        delta_W1 = -self.gain_w1 * float(self.Bm_matrix.T @ P @ error) * radial_weight1 + self.gain_w1 * self.sigma_w1 * np.linalg.norm(error) * self.W1
        delta_W2 = -self.gain_w2 * float(self.Bm_matrix.T @ P @ error) * radial_weight2 + self.gain_w2 * self.sigma_w2 * np.linalg.norm(error) * self.W2

        # Update parameters with integration
        self.Kx -= delta_Kx * self.dt
        self.Kr -= delta_Kr * self.dt
        self.T_static -= delta_T_static * self.dt
        self.W1 -= delta_W1 * self.dt
        self.W2 -= delta_W2 * self.dt
        
        return self.Kx, self.Kr, self.T_static, self.W1, self.W2
    

    # torque calculation
    def input_torque(self, Kx, Kr, T_static, W1, W2):
        """Calculate control input with saturation"""
        radial_T_static = self.radial_basis_T_static()
        radial_weight1 = self.radial_basis_function_weight1()
        radial_weight2 = self.radial_basis_function_weight2()
        x = self.x.reshape(2, 1)
        
        # Calculate torque with proper matrix operations
        torque = float((Kx @ x) + (Kr * self.setpoint) + (T_static * radial_T_static) + (W1 * radial_weight1) + (W2 * radial_weight2))
        
        # Apply saturation to protect the motor
        max_torque = 3.0
        return np.clip(torque, -max_torque, max_torque)


    
    # Velocity calculation
    def velocity_data(self):   
        raw_velocity = (self.position - self.last_position) / (self.dt)
        self.velocity_list.append(raw_velocity)
        if len(self.velocity_list) > 100:
            self.velocity_list.pop(0)

        # Gussian filtering for velocity
        # smoothened_velocity = gaussian_filter1d(self.velocity_list, sigma=self.sigma)[-1]
        self.velocity = raw_velocity
        self.last_position = self.position
        return self.velocity

    # Called back for the reference position
    def command_callback(self, msg):
        avg_seconds = 0.2
        # self.setpoint += msg.data * avg_seconds
        self.setpoint = msg.data
        self.get_logger().info('Received: "%s"' % self.setpoint)

    def timer_callback(self):
        ref_pos, ref_vel = self.update_state(self.setpoint)
        ref_pos = round(ref_pos, 4)
        ref_vel = round(ref_vel, 4)
        self.position = round(self.candle.md80s[0].getPosition(), 4)
        raw_velocity = round(self.candle.md80s[0].getVelocity(), 4)
        # self.velocity = self.one_euro_filter(time.time(), raw_velocity)
        self.velocity = raw_velocity

        # Calculate errors with deadband
        pos_error = ref_pos - self.position
        vel_error = ref_vel - self.velocity

        position_error = pos_error * (abs(pos_error) > self.position_deadband)
        velocity_error = vel_error * (abs(vel_error) > self.velocity_deadband)

        # Update state vectors
        self.error_matrix = np.array([[position_error], [velocity_error]])
        self.x = np.array([[self.position], [self.velocity]])

        # Update laws
        Kx, Kr, T_static, W1, W2 = self.update_laws(self.error_matrix, self.x, self.setpoint)

        # Calculate input torque
        input_torque = self.input_torque(Kx, Kr, T_static, W1, W2)
        self.get_logger().info('Torque: "%s"' % input_torque)
        self.get_logger().info('Kr: "%s"' % Kr)
        self.get_logger().info('T_static: "%s"' % T_static)
        self.get_logger().info('W1: "%s"' % W1)
        self.get_logger().info('W2: "%s"' % W2)
        self.candle.md80s[0].setTargetTorque(input_torque)

        print(Kx)
        # Publish velocity
        vel_msg = Float32MultiArray()
        vel_msg.data = [float(ref_pos), float(ref_vel),
                        float(self.position), float(self.velocity), 
                        float(W1*self.radial_basis_function_weight1()), float(Kr*self.setpoint), float(Kx@self.x),
                        float(np.abs(W1)), float(Kx[0][0]), float(Kx[0][1]), float(Kr), float(self.Lyapunov_dot_function())]
        
        self.publisher_velocity.publish(vel_msg)

        # Publish reference velocity
        ref_vel_msg = Float32()
        ref_vel_msg.data = float(ref_vel)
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