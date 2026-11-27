import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import Float64
import datetime
import os

class AUVManager(Node):
    def __init__(self):
        super().__init__('main_auv_process')
        
        self.setup_logging()
        self.setup_clients()
        self.setup_state_machine()
        
    def setup_logging(self):
        """Initializes the mission log file."""
        log_dir = os.path.expanduser('~/.ros/log/auv_manager')
        os.makedirs(log_dir, exist_ok=True)
        filename = f"mission_log_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.txt"
        self.log_filepath = os.path.join(log_dir, filename)
        
        self.get_logger().info(f"Starting AUV Manager. Mission log: {self.log_filepath}")
        self.log_to_file("=== AUV Mission Started ===")
        
    def setup_clients(self):
        """Initializes ROS 2 Service clients."""
        self.main_gate_client = self.create_client(Trigger, 'main_gate_task')
        self.drum_client = self.create_client(Trigger, 'drum_task')
        self.flare_client = self.create_client(Trigger, 'flare_task')
        
        self.depth_cmd_pub = self.create_publisher(Float64, 'cmd_depth', 10)
        self.depth_sub = self.create_subscription(Float64, '/depth_sensor', self.depth_callback, 10)

    def setup_state_machine(self):
        """Initializes state variables and the control loop timer."""
        self.state = 'INIT'
        self.state_start_time = None
        self.current_future = None
        self.current_depth = 0.8
        self.target_depth = 0.8
        self.current_cmd_depth = 0.8
        
        # Simulated durations for internal tasks (seconds)
        self.LOWER_DEPTH_DURATION = 2.0
        self.COMMUNICATION_DURATION = 2.0
        self.RESURFACE_DURATION = 2.0

        # Run state machine loop completely non-blocking at 10Hz
        self.timer = self.create_timer(0.05, self.tick)

    def depth_callback(self, msg):
        """Updates the internal depth state from the sensor."""
        self.current_depth = msg.data

    def log_to_file(self, message):
        """Helper to print and save messages with timestamps."""
        timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        log_msg = f"[{timestamp}] {message}"
        self.get_logger().info(log_msg)
        with open(self.log_filepath, 'a') as f:
            f.write(log_msg + '\n')
            
    def transition_to(self, new_state):
        """Handles state transitions safely."""
        self.state = new_state
        self.state_start_time = self.get_clock().now()
        self.current_future = None
        
        if new_state not in ('FINISHED', 'IDLE'):
            self.log_to_file(f"Transitioning to STATE: {new_state}")

    def handle_service_task(self, client, task_name, next_state):
        """
        Generic helper to manage a non-blocking service call task.
        Checks if the service is available, sends the request, 
        and waits asynchronously for the result.
        """
        if self.current_future is None:
            # Check availability
            if not client.wait_for_service(timeout_sec=0.0):
                current_time = self.get_clock().now().nanoseconds
                if current_time - getattr(self, f'_last_log_{client.srv_name}', 0) > 5000000000:
                    self.get_logger().info(f'Waiting for {client.srv_name} service...')
                    setattr(self, f'_last_log_{client.srv_name}', current_time)
                return
            
            # Send Request
            if task_name == "Flare Task":
                self.log_to_file("Starting Flare Task (Targeting flares: Yellow -> Red -> Blue in sequence)...")
            else:
                self.log_to_file(f'Starting {task_name}...')
            self.current_future = client.call_async(Trigger.Request())
            
        elif self.current_future.done():
            # Process Result
            response = self.current_future.result()
            
            if response and response.success:
                self.log_to_file(f"{task_name} COMPLETED: {response.message}")
                self.transition_to(next_state)
            else:
                err_msg = response.message if response else 'No response'
                self.log_to_file(f"{task_name} FAILED: {err_msg}. Attempting to resurface and aborting mission.")
                self.transition_to('RESURFACE')

    def handle_internal_task(self, task_name, duration, next_state):
        """
        Generic helper to handle an internal elapsed time simulated task.
        """
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        task_completed = False

        if task_name == "Lowering into set depth":
            self.target_depth = 0.8  # Initial mission depth
            
            # Check if we reached depth (with 0.1m tolerance)
            if abs(self.current_depth - self.target_depth) < 0.1:
                task_completed = True

        elif task_name == "Adjusting depth for Drum":
            self.target_depth = 0.5  # Go to 0.5 meters before drum task
            
            # Check if we reached depth (with 0.1m tolerance)
            if abs(self.current_depth - self.target_depth) < 0.1:
                task_completed = True

        elif task_name == "Adjusting depth for Drum Reacquisition":
            self.target_depth = 0.5  # Same depth as initial drum approach
            
            # Check if we reached depth (with 0.1m tolerance)
            if abs(self.current_depth - self.target_depth) < 0.1:
                task_completed = True

        elif task_name == "Adjusting depth for Flare":
            self.target_depth = 0.5  # Go to 0.5 meters before flare task
            
            # Check if we reached depth (with 0.1m tolerance)
            if abs(self.current_depth - self.target_depth) < 0.1:
                task_completed = True

        elif task_name == "Resurfacing":
            self.target_depth = 0.0
            
            # Check if we are near surface
            if self.current_depth < 0.1:
                task_completed = True
        else:
            if elapsed >= duration:
                task_completed = True

        if task_completed:
            self.log_to_file(f"{task_name} Completed.")
            self.transition_to(next_state)

    def tick(self):
        """Non-blocking core state machine router."""
        # Rate-limit depth commands to make transitions slower and smoother
        max_depth_rate = 0.05  # m/s (very gradual to avoid hitting gate maximum height)
        dt = 0.05
        
        if self.target_depth > self.current_cmd_depth:
            self.current_cmd_depth = min(self.target_depth, self.current_cmd_depth + max_depth_rate * dt)
        elif self.target_depth < self.current_cmd_depth:
            self.current_cmd_depth = max(self.target_depth, self.current_cmd_depth - max_depth_rate * dt)
            
        # Stop publishing depth when in MAIN_GATE_TASK, GATE_REPASS_1, GATE_REPASS_2, DRUM_TASK, DRUM_REACQUIRE, or FLARE_TASK so they can control it exclusively
        if self.state not in ('MAIN_GATE_TASK', 'GATE_REPASS_1', 'GATE_REPASS_2', 'DRUM_TASK', 'DRUM_REACQUIRE', 'FLARE_TASK'):
            msg = Float64()
            msg.data = self.current_cmd_depth
            self.depth_cmd_pub.publish(msg)

        if self.state == 'INIT':
            self.transition_to('LOWER_INTO_DEPTH')
            
        elif self.state == 'LOWER_INTO_DEPTH':
            self.handle_internal_task("Lowering into set depth", self.LOWER_DEPTH_DURATION, 'MAIN_GATE_TASK')
            
        elif self.state == 'MAIN_GATE_TASK':
            self.handle_service_task(self.main_gate_client, "Main Gate Task", 'ADJUST_DEPTH_DRUM')

        elif self.state == 'ADJUST_DEPTH_DRUM':
            self.handle_internal_task("Adjusting depth for Drum", 5.0, 'DRUM_TASK')
            
        elif self.state == 'DRUM_TASK':
            self.handle_service_task(self.drum_client, "Drum Task (Place Ball)", 'GATE_REPASS_1')

        elif self.state == 'GATE_REPASS_1':
            self.handle_service_task(self.main_gate_client, "Gate Repass 1 (Return)", 'GATE_REPASS_2')

        elif self.state == 'GATE_REPASS_2':
            self.handle_service_task(self.main_gate_client, "Gate Repass 2 (Spin and Target Reacquisition)", 'ADJUST_DEPTH_DRUM_2')

        elif self.state == 'ADJUST_DEPTH_DRUM_2':
            self.handle_internal_task("Adjusting depth for Drum Reacquisition", 5.0, 'DRUM_REACQUIRE')

        elif self.state == 'DRUM_REACQUIRE':
            self.handle_service_task(self.drum_client, "Drum Task (Retrieve Ball)", 'ADJUST_DEPTH_FLARE')

        elif self.state == 'ADJUST_DEPTH_FLARE':
            self.handle_internal_task("Adjusting depth for Flare", 5.0, 'FLARE_TASK')

        elif self.state == 'FLARE_TASK':
            self.handle_service_task(self.flare_client, "Flare Task", 'RESURFACE')

        elif self.state == 'RESURFACE':
            self.handle_internal_task("Resurfacing", self.RESURFACE_DURATION, 'FINISHED')

        elif self.state == 'FINISHED':
            self.log_to_file("=== AUV Mission Terminated ===")
            self.transition_to('IDLE')
            
        elif self.state == 'IDLE':
            pass

def main(args=None):
    rclpy.init(args=args)
    node = AUVManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
