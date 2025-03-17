#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Float32

import sys
import time
import pyCandle
import numpy as np
from scipy import linalg
from scipy.integrate import odeint

class AdaptiveController(Node):

    def __init__(self, initial_position1=0.0, initial_velocity1=0.0, initial_position2=0.0, initial_velocity2=0.0, initial_position=0.0, initial_velocity=0.0):
        super().__init__('adaptive_controller')
        
        # Subscriber to the reference position
        self.command_subscriber = self.create_subscription(Float32, 'raw_force_sensor', self.command_callback, 10)
        self.reference_position = 0.0

        # Publisher
        self.publisher_velocity = self.create_publisher(Float32, 'velocity_output', 10)
        self.publisher_reference_velocity = self.create_publisher(Float32, 'reference_velocity', 10)

        # Timer
        timer_period = 0.01  # seconds
        self.dt = timer_period
        self.timer = self.create_timer(timer_period, self.timer_callback)


        # Outer parameter used
        
        # setpoint
        self.setpoint1 = 0.5
        self.setpoint2 = 0.5
        self.setpoint = np.array([self.setpoint1, self.setpoint2])

        # second-order system properties
        self.natural_frequency = 4.0
        self.damping = 1.0

        # self.omega = np.array([[self.natural_frequency**2, 0]
        #                       ,[0, self.natural_frequency**2]])
        # self.zeta = np.array([[self.damping, 0],
        #                       [0, self.damping]])

        self.Am_matrix = np.array([[0,0,1,0],
                                   [0,0,0,1],
                                   [-self.natural_frequency**2,0,-2*self.damping*self.natural_frequency,0],
                                   [0,-self.natural_frequency**2,0,-2*self.damping*self.natural_frequency]])
        
        self.Bm_matrix = np.array([[0,0],
                                   [0,0],
                                   [self.natural_frequency**2,0],
                                   [0,self.natural_frequency**2]])
        
        self.Cm_matrix = np.array([[1, 0, 0, 0],  
                                   [0, 1, 0, 0]])
        
        self.Dm_matrix = np.array([[0, 0],        
                                   [0, 0]])
        self.sim = np.zeros(4)
        self.reference_matrix = np.zeros(4)

        # mechanical properties
        self.gravity = 9.81
        self.L1 = 0.235 # 23.5 cm
        self.L2 = 0.420 # 42.0 cm

        # basic parameter properties
        self.x = np.zeros(4)
        self.error_matrix = np.zeros(4)

        self.motor_state1 = np.array([initial_position1, initial_velocity1])
        self.motor_state2 = np.array([initial_position2, initial_velocity2])

        self.past_motor_state1 = np.array([initial_position1, initial_velocity1])
        self.past_motor_state2 = np.array([initial_position2, initial_velocity2])
        
        self.velocity_list = []
    
        # Adaptation gains
        self.gain_kx = 0.75      
        self.gain_kr = 2.0       
        self.gain_coriolis = 1.0
        self.gain_gravitation = 1.0       
        self.gain_weight = 1.0 

        # Sigma parameters
        self.sigma_x = 2.0      
        self.sigma_r = 1.0      
        self.sigma_coriolis = 0.2 
        self.sigma_gravitation = 0.5     
        self.sigma_weight = 0.5

        # For storing adaptive parameters
        self.Kx = np.zeros((2, 4))
        self.Kr = np.zeros((2, 2))
        self.coriolis = np.zeros((2, 2))           
        self.gravitation = np.zeros((2, 2))              
        self.weight = np.zeros((2, 2))

        # Deadbands
        self.position_deadband = 0.01   
        self.velocity_deadband = 0.05

        # initialize motor
        self.candle = self.initialize_motor()



    # Initialize cubemars motor
    def initialize_motor(self):
            candle = pyCandle.Candle(pyCandle.CAN_BAUD_1M, True)
            ids = candle.ping()
            if len(ids) == 0:  # If no drives found -> quit
                sys.exit("EXIT FAILURE: No drives found")

            for id in ids:
                candle.addMd80(id)

            # Reset encoder at current position with timeout
            timeout = 5.0  # 5 seconds timeout

            # List of motor IDs
            motor_ids = [ids[0], ids[1]]

            # Zeroing encoder for both motors
            for motor_id in range(len(motor_ids)):
                start_time = time.time()  # Reset start time for each motor
                while abs(candle.md80s[motor_id].getPosition()) > 0.05:
                    print(candle.md80s[motor_id].getPosition())
                    candle.controlMd80SetEncoderZero(motor_ids[motor_id])
                    if time.time() - start_time > timeout:
                        sys.exit(f"EXIT FAILURE: Timeout while zeroing encoder for motor {motor_id}")
            print(...)
            # Set mode and enable motor
            for motor_id in range(len(motor_ids)):
                candle.controlMd80Mode(motor_ids[motor_id], pyCandle.IMPEDANCE)
                candle.controlMd80Enable(motor_ids[motor_id], True)
                candle.md80s[motor_id].setImpedanceControllerParams(0, 0)

            # Begin control
            candle.begin()

            return candle




    # State derivative
    def state_derivative(self, sim, t, u):
        # Ensure u is treated as a column vector
        u_col = np.array(u).reshape(-1, 1)
        # Matrix multiplication with properly shaped matrices
        return (self.Am_matrix @ sim.reshape(-1, 1) + self.Bm_matrix @ u_col).flatten()

    # Update the state of the system
    def update_state(self, setpoint):
        # setpoint should be a 2-element array [setpoint_motor1, setpoint_motor2]
        t_span = [0, self.dt]
        sol = odeint(self.state_derivative, self.sim, t_span, args=(setpoint,))
        self.sim = sol[-1]  # Update state with final values
        
        # Return both motor positions and velocities
        ang_pos1 = round(self.sim[0], 4)
        ang_pos2 = round(self.sim[1], 4)
        ang_vel1 = round(self.sim[2], 4)
        ang_vel2 = round(self.sim[3], 4)

        reference_matrix = np.array([ang_pos1, ang_pos2, ang_vel1, ang_vel2])
        
        return reference_matrix


    # Adaptive radial function
    def radial_basis_coriolis(self):
        return np.array([self.motor_state1[1], self.motor_state2[1]])

    def radial_basis_Gravitation(self):
        return np.array([-self.gravity, -self.gravity])
    
    def radial_basis_mass_weight(self):
        return np.array([self.gravity*self.L2, self.gravity*self.L2])




    # Lyapunov function
    def finding_lyapunov_equation(self):
        """Solve the Lyapunov equation AT*P + PA = -Q"""
        Q = np.array([[1.0, 0.0, 0.0, 0.0],   # Weight for motor 1 position
                      [0.0, 1.0, 0.0, 0.0],   # Weight for motor 1 velocity
                      [0.0, 0.0, 1.0, 0.0],   # Weight for motor 2 position
                      [0.0, 0.0, 0.0, 1.0]])  # Weight for motor 2 velocity
        P = linalg.solve_continuous_lyapunov(self.Am_matrix.T, -Q)
        return P

    # Update law
    def update_laws(self, error, X, r):
        """Update adaptive parameters"""
        # Reshape vectors for consistent matrix operations
        error = error.reshape(4, 1)
        X = X.reshape(4, 1)
        
        # Get Lyapunov matrix
        P = self.finding_lyapunov_equation()

        # Calculate RBF
        radial_coriolis = self.radial_basis_coriolis()
        radial_Gravitation = self.radial_basis_Gravitation()
        radial_weight = self.radial_basis_mass_weight()
        
        
        # Compute adaptive laws with proper matrix operations
        delta_Kx = -self.gain_kx * (self.Bm_matrix.T @ P @ error @ np.sign(X.T)) + self.gain_kx * self.sigma_x * np.linalg.norm(error) * self.Kx
        delta_Kr = -self.gain_kr * (self.Bm_matrix.T @ P @ error) * np.sign(r) + self.gain_kr * self.sigma_r * np.linalg.norm(error) * self.Kr
        delta_coriolis = -self.gain_coriolis * (self.Bm_matrix.T @ P @ error) * radial_coriolis + self.gain_coriolis * self.sigma_coriolis * np.linalg.norm(error) * self.coriolis
        delta_gravitation = -self.gain_gravitation * (self.Bm_matrix.T @ P @ error) * radial_Gravitation + self.gain_gravitation * self.sigma_gravitation * np.linalg.norm(error) * self.gravitation
        delta_weight = -self.gain_weight * (self.Bm_matrix.T @ P @ error) * radial_weight + self.gain_weight * self.sigma_weight * np.linalg.norm(error) * self.weight

        # print(delta_Kx)
        # print(delta_Kr)
        # print(delta_coriolis)
        # print(delta_gravitation)
        # print(delta_weight)

        # print(self.Kx)

        # Update parameters with integration
        self.Kx -= delta_Kx * self.dt
        self.Kr -= delta_Kr * self.dt
        self.coriolis -= delta_coriolis * self.dt
        self.gravitation -= delta_gravitation * self.dt
        self.weight -= delta_weight * self.dt
        
        return self.Kx, self.Kr, self.coriolis, self.gravitation, self.weight
    

    # torque calculation
    def input_torque(self, Kx, Kr, Coriolis, Gravitation, weight):
        """Calculate control input with saturation"""
        radial_coriolis = self.radial_basis_coriolis()
        radial_gravitation = self.radial_basis_Gravitation()
        radial_weight = self.radial_basis_mass_weight()
        x = self.x

        # Calculate torque with proper matrix operations
        torque = ((Kx @ x) + (Kr @ self.setpoint.T) + (Coriolis @ radial_coriolis.T) + (Gravitation @ radial_gravitation.T) + (weight @ radial_weight.T))
        
        print((Kx @ x))
        print((Kr @ self.setpoint.T))
        print((Coriolis @ radial_coriolis.T))
        print((Gravitation @ radial_gravitation.T))
        print((weight @ radial_weight.T))

        # Apply saturation to protect the motor
        max_torque_1 = 15.0
        max_torque_2 = 6.0
        np.clip(torque[0], -max_torque_1, max_torque_1)
        np.clip(torque[1], -max_torque_2, max_torque_2)
        return torque

    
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
        # bounded = 0.002
        # avg_seconds = 0.2
        # if abs(msg.data) > bounded:
        #     self.setpoint += msg.data * avg_seconds
        # # self.setpoint = msg.data
        # self.get_logger().info('Received: "%s"' % self.setpoint)
        self.setpoint = msg.data


    def timer_callback(self):
        # Get the second order reference and be a ruler for our system
        self.reference_matrix = self.update_state(self.setpoint)

        # Get the reference position and velocity for both motors
        self.motor_state1 = np.array([round(self.candle.md80s[0].getPosition(), 4), round(self.candle.md80s[0].getVelocity(), 4)])
        self.motor_state2 = np.array([round(self.candle.md80s[1].getVelocity(), 4), round(self.candle.md80s[1].getVelocity(), 4)])
        self.x = np.hstack([self.motor_state1, self.motor_state2])

        # Calculate errors for position and velocity
        self.error_matrix = self.reference_matrix - self.x
        # print(self.error_matrix)

        # floor with deadband

        # Apply deadband for position errors (elements 0 and 2)
        self.error_matrix[0] = self.error_matrix[0] * (np.abs(self.error_matrix[0]) > self.position_deadband)
        self.error_matrix[2] = self.error_matrix[2] * (np.abs(self.error_matrix[2]) > self.position_deadband)

        # Apply deadband for velocity errors (elements 1 and 3)
        self.error_matrix[1] = self.error_matrix[1] * (np.abs(self.error_matrix[1]) > self.velocity_deadband)
        self.error_matrix[3] = self.error_matrix[3] * (np.abs(self.error_matrix[3]) > self.velocity_deadband)

        # Update laws
        Kx, Kr, Coriolis, Gravitation, weight = self.update_laws(self.error_matrix, self.x, self.setpoint)

        # Calculate input torque
        input_torque = self.input_torque(Kx, Kr, Coriolis, Gravitation, weight)
        
        print()
        print()
        print(input_torque[0])
        self.get_logger().info('Torque: "%s"' % input_torque)
        # self.get_logger().info('Kr: "%s"' % Kr)
        # self.get_logger().info('T_static: "%s"' % T_static)
        # self.get_logger().info('W1: "%s"' % W1)
        # self.get_logger().info('W2: "%s"' % W2)
        # self.get_logger().info('ref_pos: "%s"' % ref_pos)
        # self.get_logger().info('ref_vel: "%s"' % ref_vel)
        # self.get_logger().info('position: "%s"' % self.position)
        # self.get_logger().info('velocity: "%s"' % self.velocity)
        # self.get_logger().info('position_error: "%s"' % position_error)
        # self.get_logger().info('velocity_error: "%s"' % velocity_error)
        self.candle.md80s[0].setTargetTorque(input_torque[0])
        self.candle.md80s[1].setTargetTorque(input_torque[1])

        # # Publish velocity
        # vel_msg = Float32()
        # vel_msg.data = float(self.velocity)
        # self.publisher_velocity.publish(vel_msg)

        # # Publish reference velocity
        # ref_vel_msg = Float32()
        # ref_vel_msg.data = float(ref_vel)
        # self.publisher_reference_velocity.publish(ref_vel_msg)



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
