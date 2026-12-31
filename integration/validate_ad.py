"""Isolated Gazebo validation of the revised A-exit to D-entry polyline."""
import json
import os
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from joint import Runner, Audit, packet
from cycle_model import experiment, connector, wp


class LinkTrial(Node):
    def __init__(self, folder):
        super().__init__('connector_trial')
        m = experiment('plant')
        m.ga.pos = 'A'
        self.route = [wp(point) for point in connector(m,'D')[1:]]
        self.tasks = self.create_publisher(String,'/mission/task',10)
        self.create_subscription(String,'/mission/result',self.finish,10)
        self.create_timer(.1,self.tick)
        self.folder = folder
        self.sent = None
        self.result = None

    def tick(self):
        if self.sent is None and self.tasks.get_subscription_count():
            self.sent = self.get_clock().now().nanoseconds/1e9
            self.tasks.publish(packet(dict(seq=1,area='D-entry',path=self.route)))

    def finish(self,msg):
        self.result = json.loads(msg.data)
        self.result.update(start=self.sent,seconds=self.result['t']-self.sent)
        (self.folder/'link.json').write_text(json.dumps(self.result,indent=2)+'\n',encoding='utf8')


if __name__ == '__main__':
    rclpy.init()
    robot = Runner()
    if not robot.get_parameter('use_sim_time').value or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Local simulation required')
    trial = LinkTrial(robot.archive.path)
    audit = Audit(robot.archive.path)
    ex = SingleThreadedExecutor()
    for node in (robot,trial,audit):
        ex.add_node(node)
    try:
        while rclpy.ok() and not trial.result:
            ex.spin_once(timeout_sec=.5)
        if not trial.result or not trial.result['success']:
            raise RuntimeError('A-D route did not finish')
    finally:
        if rclpy.ok():
            robot.cmd.publish(Twist())
        for node in (robot,trial,audit):
            node.destroy_node()
        ex.shutdown()
        rclpy.try_shutdown()
