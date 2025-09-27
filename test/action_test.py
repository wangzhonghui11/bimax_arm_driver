import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from bimax_msgs.action import Bimaxmop

class Bimaxmop(Node):

    def __init__(self):
        super().__init__('Bimaxmop_action_server')
        self._action_server = ActionServer(
            self,
            Bimaxmop,
            'bimaxmop',
            self.execute_callback)

    def execute_callback(self, goal_handle):
        self.get_logger().info('Executing goal...')
        result = Bimaxmop.Result()
        return result


def main(args=None):
    rclpy.init(args=args)

    Bimaxmop1 = Bimaxmop()

    rclpy.spin(Bimaxmop1)


if __name__ == '__main__':
    main()