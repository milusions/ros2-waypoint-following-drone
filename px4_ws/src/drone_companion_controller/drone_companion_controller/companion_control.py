import rclpy
from rclpy.node import Node
import numpy as np

# Import QoS definitions necessary for communicating with PX4 over DDS
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy

# Import PX4 message types
from px4_msgs.msg import VehicleStatus, VehicleCommand, OffboardControlMode, TrajectorySetpoint, VehicleLocalPosition


class CompanionControl(Node):
    def __init__(self, node_name):
        super().__init__(node_name)
        
        # Offboard mode requires > 2Hz continuous streaming. 20Hz is the standard safe rate.
        self.update_cycle_frequency = 20.0 
        
        # --- Waypoint Definitions ---
        # Format: [X (North), Y (East), Z (Down)]
        # Note: Z is negative for altitude UP.
        self.way_points = [
            np.array([ 0.0,  0.0, -3.0]),
            np.array([20.0,  0.0, -3.0]),
            np.array([20.0, 10.0, -3.0]),
            np.array([ 0.0, 10.0, -3.0]),
            np.array([ 0.0, 20.0, -3.0]),
            np.array([20.0, 20.0, -3.0])
        ]
        
        # Configure the QoS profile to match PX4's internal DDS settings
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, 
            history=HistoryPolicy.KEEP_LAST, 
            depth=1
        )
        
        # --- Publishers ---
        self.vehicle_command_pub = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", qos_profile)
        self.offboard_control_mode_pub = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", qos_profile)
        self.target_setpoint_pub = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", qos_profile)
        
        # --- Subscribers ---
        self.status_sub = self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v4", self.vehicle_status_callback, qos_profile)
        self.vehicle_location_sub = self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", self.vehicle_location_callback, qos_profile)
        
        # --- State Variables ---
        self.vehicle_status = VehicleStatus()
        self.ned_location = np.array([0.0, 0.0, 0.0]) # Default start position
        self.waypoint_index = 0                       # Start cleanly at the 0th index
        self.mission_finished = False
        
        # Main execution loop timer
        self.update_cycle_timer = self.create_timer(1.0 / self.update_cycle_frequency, self.update_cycle_timer_callback)
        self.get_logger().info("Companion Control Node Initialized. Starting mission loop...")

    # --- Callbacks ---
    def vehicle_status_callback(self, msg):
        """Updates internal state with the latest vehicle mode and arming status."""
        self.vehicle_status = msg
         
    def vehicle_location_callback(self, msg):
        """Dynamically tracks the drone's actual coordinates in real-time."""
        self.ned_location = np.array([msg.x, msg.y, msg.z])
     
    def update_cycle_timer_callback(self):
        """Core operational loop running at 20Hz."""
        # 1. Continually broadcast offboard control mode heartbeats (must never stop)
        self.send_offboard_mode_heartbeat()
         
        # 2. Check if we have completed all waypoints
        if self.waypoint_index >= len(self.way_points):
            if not self.mission_finished:
                # We reached the end of the array, trigger RTL exactly once
                if self.vehicle_status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_RTL: 
                    self.send_command(VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH)
                    self.get_logger().info("Mission Complete. Enabling Return To Launch (RTL) Mode.")
                    self.mission_finished = True
            return # Exit loop early since mission is done
             
        # 3. Mission Navigation Logic
        reference_waypoint = self.way_points[self.waypoint_index]
        
        # Calculate positional error vector and total distance using numpy
        pos_err = reference_waypoint - self.ned_location
        distance = np.linalg.norm(pos_err)
        
        # Check if drone has arrived at its current destination threshold (0.3m)
        if distance < 0.3:
            self.get_logger().info(f"Waypoint {self.waypoint_index} reached!")
            self.waypoint_index += 1
            return # Skip the rest of this loop iteration to set up the next WP
            

        # 4. Handle Arming and Offboard Transitions
        # Ensure we are in Offboard mode
        if self.vehicle_status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0) # Mode 6 = Offboard
            self.get_logger().info("Enabling OFFBOARD Mode", throttle_duration_sec=2.0)
             
        # Ensure vehicle is armed
        elif self.vehicle_status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            self.get_logger().info("Arming the vehicle", throttle_duration_sec=2.0)
             
        # 5. Publish continuous trajectory and velocity setpoints
        self.set_target_position(reference_waypoint)
         
    # --- Helper Functions ---
    def set_target_position(self, pos):
        """Publishes target NED position and constrained velocity vectors."""
        msg = TrajectorySetpoint()
        
        # Target location coordinates
        msg.position = [float(pos[0]), float(pos[1]), float(pos[2])]

        msg.yaw = 0.0 # Point North
        msg.timestamp = self.get_timestamp()
        self.target_setpoint_pub.publish(msg)
         
    def send_offboard_mode_heartbeat(self):
        """Continuous heartbeat signal declaring valid offboard categories."""
        msg = OffboardControlMode()
        msg.position = True
        
        msg.velocity = False 
        
        msg.acceleration = False

        msg.timestamp = self.get_timestamp()
        self.offboard_control_mode_pub.publish(msg)
         
    def send_command(self, command, param1=0.0, param2=0.0):
        """Generic template function handling outbound vehicle commands."""
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        
        msg.timestamp = self.get_timestamp()
        self.vehicle_command_pub.publish(msg)
         
    def get_timestamp(self):
        """Returns the current ROS time in microseconds (standard for PX4)."""
        return int(self.get_clock().now().nanoseconds / 1000)


def main(args=None):
    rclpy.init(args=args)
    node = CompanionControl("companion_control")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Graceful shutdown behavior
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()