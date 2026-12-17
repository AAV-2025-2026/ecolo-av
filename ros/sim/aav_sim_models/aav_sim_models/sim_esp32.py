"""
sim_esp32: today's ESP32 (the 2025-26 C++ firmware) as a stand-in, in Ravensim.

Only with sim.launch.py esp32:=true. legacy_uart_bridge, the car's own, connects with
port socket://127.0.0.1:<port> instead of the ESP32's serial line; this node takes its
frames through the firmware's logic (esp32_firmware: the ramp, the brake, no timeout) and
hands the outputs to sim_adapter's actuator model (esp32:=true), as the wires do:

  legacy_uart_bridge ──TCP, 13-byte frames──> sim_esp32 ──> sim_adapter ──> Ravensim

Listens     TCP 127.0.0.1:port, one connection at a time, the newest winning
                              (esp32_link): the bridge's bytes
Publishes   vehicle/sim/esp32_outputs  aav_interfaces/SpineOutputs, 50 Hz: the
                              throttle (DAC / 700), brake (the Jrk's travel), direction
                              and steering target the firmware drives now

Serves      http://127.0.0.1:<status_port>/ (8766; 0: off): the board's `wifi-status` page,
            /status.json, /health, /config, /scan and the /ws WebSocket of status lines
            (aav_sim_models.esp32_page), from what this firmware drives now: the same links
            as the real board's, read only, this computer only.

Parameters  port (47000), max_steering_angle (rad), steering_sign: the bridge's, to read
            back the angle it meant; status_port (8766).
"""

import signal

from aav_interfaces.msg import SpineOutputs
from aav_sim_models import esp32_page
from aav_sim_models.esp32_firmware import Esp32Firmware
from aav_sim_models.esp32_link import BridgeLink
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class SimEsp32(Node):

    def __init__(self):
        super().__init__('sim_esp32')
        port = self.declare_parameter('port', 47000).value
        self.firmware = Esp32Firmware(
            self.declare_parameter('max_steering_angle', 0.5).value,
            self.declare_parameter('steering_sign', -1.0).value)
        log = self.get_logger()
        self.link = BridgeLink(port, say=log.info, warn=log.warning)
        self.pub = self.create_publisher(SpineOutputs, 'vehicle/sim/esp32_outputs', 10)
        self.create_timer(0.01, self.read)
        self.create_timer(0.02, self.publish)
        self.get_logger().info(f'the C++ ESP32 firmware, standing in: listening on '
                               f'127.0.0.1:{port} for legacy_uart_bridge')
        status_port = int(self.declare_parameter('status_port', 8766).value)
        if status_port:
            board = esp32_page.Board(live=self.now)
            esp32_page.serve_in_thread(status_port, board)
            self.get_logger().info(f"the board's status page: http://127.0.0.1:{status_port}/ "
                                   '(read only)')

    def now(self) -> dict:
        """Return what the firmware drives now, for the status page (read from its thread)."""
        f = self.firmware
        return {'steering': f.steering, 'dac': f.dac, 'brake': f.brake, 'frames': f.frames,
                'rx': f.last_rx}

    def read(self):
        # The bridge gone: like the C++, the last outputs stay (no timeout).
        data = self.link.poll()
        if data:
            self.firmware.feed(data)

    def publish(self):
        out = self.firmware.outputs()
        msg = SpineOutputs(throttle=float(out.throttle), brake=float(out.brake),
                           reverse=out.reverse, steering=float(out.steering))
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        self.pub.publish(msg)

    def destroy_node(self):
        self.link.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SimEsp32()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # Ctrl-C reaches a launched node twice: only a live context means a real error.
        if rclpy.ok():
            raise
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
