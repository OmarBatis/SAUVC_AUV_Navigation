import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
import time

class MainGateNode(Node):
    def __init__(self):
        super().__init__('main_gate_node')
        
        self.service_cb_group = ReentrantCallbackGroup()
        
        self.srv = self.create_service(
            Trigger, 
            'main_gate_task', 
            self.task_callback,
            callback_group=self.service_cb_group
        )
        
        # Example:
        # self.camera_sub = self.create_subscription(Image, '/camera/image', self.camera_callback, 10)
        
        self.get_logger().info('Main Gate Node ready to receive tasks.')

    def task_callback(self, request, response):
        self.get_logger().info('Received Main Gate task. Commencing complex processing...')
        
        for i in range(5):
            self.get_logger().info('Processing task actively...')
            time.sleep(1.0) 
            
        self.get_logger().info('Main Gate task completed.')
        response.success = True
        response.message = "Main Gate sequence successful"
        return response

def main(args=None):
    rclpy.init(args=args)
    node = MainGateNode()

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    
    executor.spin()
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
