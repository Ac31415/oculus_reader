from reader import OculusReader
from tf_transformations import quaternion_from_matrix
import rclpy
from rclpy.node import Node
import tf2_ros
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Joy
import numpy as np


class OculusReaderNode(Node):
    def __init__(self):
        super().__init__('oculus_reader')
        self.oculus_reader = OculusReader()
        self.br = tf2_ros.TransformBroadcaster(self)

        # Publish raw controller inputs on Joy topics
        self.right_joy_pub = self.create_publisher(Joy, '/oculus/right/joy', 10)
        self.left_joy_pub = self.create_publisher(Joy, '/oculus/left/joy', 10)

        # Optional combined/debug topic
        self.combined_joy_pub = self.create_publisher(Joy, '/oculus/combined_joy', 10)

        self.timer = self.create_timer(0.05, self.timer_callback) # 20 Hz update rate

    def timer_callback(self):
        transformations, buttons = self.oculus_reader.get_transformations_and_buttons()

        if not transformations:
            return

        if 'r' in transformations:
            self.publish_transform(transformations['r'], 'oculus_r')
        if 'l' in transformations:
            self.publish_transform(transformations['l'], 'oculus_l')

        if buttons:
            right_msg = self.build_right_joy_msg(buttons)
            left_msg = self.build_left_joy_msg(buttons)
            combined_msg = self.build_combined_joy_msg(buttons)

            self.right_joy_pub.publish(right_msg)
            self.left_joy_pub.publish(left_msg)
            self.combined_joy_pub.publish(combined_msg)

        right_present = 'r' in transformations
        left_present = 'l' in transformations

        self.get_logger().info(
            f'controllers: right={right_present}, left={left_present}, '
            f'A={buttons.get("A", False)}, B={buttons.get("B", False)}, '
            f'RTr={buttons.get("RTr", False)}, LTr={buttons.get("LTr", False)}, '
            f'rightTrig={buttons.get("rightTrig", (0.0,))[0]:.2f}, '
            f'rightGrip={buttons.get("rightGrip", (0.0,))[0]:.2f}',
            throttle_duration_sec=1.0
        )

        # Keep these if you still want console visibility
        self.get_logger().info(f'transformations: {transformations}')
        self.get_logger().info(f'buttons: {buttons}')

    def publish_transform(self, transform, name):
        translation = transform[:3, 3]
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'world'
        t.child_frame_id = name

        t.transform.translation.x = float(translation[0])
        t.transform.translation.y = float(translation[1])
        t.transform.translation.z = float(translation[2])

        quat = quaternion_from_matrix(transform)
        t.transform.rotation.x = float(quat[0])
        t.transform.rotation.y = float(quat[1])
        t.transform.rotation.z = float(quat[2])
        t.transform.rotation.w = float(quat[3])

        self.br.sendTransform(t)

    def build_right_joy_msg(self, buttons):
        """
        Right controller mapping

        axes:
          0: rightJS x
          1: rightJS y
          2: rightTrig
          3: rightGrip

        buttons:
          0: A
          1: B
          2: RJ
          3: RG
          4: RTr
          5: RThU
        """
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'oculus_r'

        right_js = buttons.get('rightJS', (0.0, 0.0))
        right_trig = buttons.get('rightTrig', (0.0,))
        right_grip = buttons.get('rightGrip', (0.0,))

        msg.axes = [
            float(right_js[0]) if len(right_js) > 0 else 0.0,
            float(right_js[1]) if len(right_js) > 1 else 0.0,
            float(right_trig[0]) if len(right_trig) > 0 else 0.0,
            float(right_grip[0]) if len(right_grip) > 0 else 0.0,
        ]

        msg.buttons = [
            int(bool(buttons.get('A', False))),
            int(bool(buttons.get('B', False))),
            int(bool(buttons.get('RJ', False))),
            int(bool(buttons.get('RG', False))),
            int(bool(buttons.get('RTr', False))),
            int(bool(buttons.get('RThU', False))),
        ]
        return msg

    def build_left_joy_msg(self, buttons):
        """
        Left controller mapping

        axes:
          0: leftJS x
          1: leftJS y
          2: leftTrig
          3: leftGrip

        buttons:
          0: X
          1: Y
          2: LJ
          3: LG
          4: LTr
          5: LThU
        """
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'oculus_l'

        left_js = buttons.get('leftJS', (0.0, 0.0))
        left_trig = buttons.get('leftTrig', (0.0,))
        left_grip = buttons.get('leftGrip', (0.0,))

        msg.axes = [
            float(left_js[0]) if len(left_js) > 0 else 0.0,
            float(left_js[1]) if len(left_js) > 1 else 0.0,
            float(left_trig[0]) if len(left_trig) > 0 else 0.0,
            float(left_grip[0]) if len(left_grip) > 0 else 0.0,
        ]

        msg.buttons = [
            int(bool(buttons.get('X', False))),
            int(bool(buttons.get('Y', False))),
            int(bool(buttons.get('LJ', False))),
            int(bool(buttons.get('LG', False))),
            int(bool(buttons.get('LTr', False))),
            int(bool(buttons.get('LThU', False))),
        ]
        return msg

    def build_combined_joy_msg(self, buttons):
        """
        Combined/debug topic with both controllers.

        axes:
          0: rightJS x
          1: rightJS y
          2: rightTrig
          3: rightGrip
          4: leftJS x
          5: leftJS y
          6: leftTrig
          7: leftGrip

        buttons:
          0: A
          1: B
          2: X
          3: Y
          4: RJ
          5: LJ
          6: RG
          7: LG
          8: RTr
          9: LTr
          10: RThU
          11: LThU
        """
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'

        right_js = buttons.get('rightJS', (0.0, 0.0))
        left_js = buttons.get('leftJS', (0.0, 0.0))
        right_trig = buttons.get('rightTrig', (0.0,))
        left_trig = buttons.get('leftTrig', (0.0,))
        right_grip = buttons.get('rightGrip', (0.0,))
        left_grip = buttons.get('leftGrip', (0.0,))

        msg.axes = [
            float(right_js[0]) if len(right_js) > 0 else 0.0,
            float(right_js[1]) if len(right_js) > 1 else 0.0,
            float(right_trig[0]) if len(right_trig) > 0 else 0.0,
            float(right_grip[0]) if len(right_grip) > 0 else 0.0,
            float(left_js[0]) if len(left_js) > 0 else 0.0,
            float(left_js[1]) if len(left_js) > 1 else 0.0,
            float(left_trig[0]) if len(left_trig) > 0 else 0.0,
            float(left_grip[0]) if len(left_grip) > 0 else 0.0,
        ]

        msg.buttons = [
            int(bool(buttons.get('A', False))),
            int(bool(buttons.get('B', False))),
            int(bool(buttons.get('X', False))),
            int(bool(buttons.get('Y', False))),
            int(bool(buttons.get('RJ', False))),
            int(bool(buttons.get('LJ', False))),
            int(bool(buttons.get('RG', False))),
            int(bool(buttons.get('LG', False))),
            int(bool(buttons.get('RTr', False))),
            int(bool(buttons.get('LTr', False))),
            int(bool(buttons.get('RThU', False))),
            int(bool(buttons.get('LThU', False))),
        ]
        return msg


def main():
    rclpy.init()
    node = OculusReaderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()