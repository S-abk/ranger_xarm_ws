#!/usr/bin/env python3
"""Publish Isaac's collision ground truth on ROS: /ground_truth/contacts.

isaac_contacts.py, inside Isaac, sends one JSON datagram per physics step
while the robot touches anything that is not the ground (see its
docstring for the format, and for why it cannot publish itself). This
republishes each datagram unchanged as std_msgs/String, so a consumer
json.loads() msg.data; an empty contact list marks the end of a contact.
Each new contact is also logged here, so a collision shows up in the
launch output without anything subscribed.
"""
import json
import os
import sys

import rclpy
from rclpy.logging import get_logger
from rclpy.node import Node
from std_msgs.msg import String

from isaac_settings import CONTACTS_DEFAULT, contacts_address, contacts_socket, contacts_text


class PortBusy(Exception):
    pass


class ContactRelay(Node):
    def __init__(self):
        super().__init__('isaac_contact_relay')
        # control.launch.py contacts_port:=, which must match the bring-up's
        # --contacts-port.
        address = contacts_address(
            self.declare_parameter('contacts_port', CONTACTS_DEFAULT).value, os.environ)
        self.pub = self.create_publisher(String, 'ground_truth/contacts', 50)
        self.sock = contacts_socket(address)
        try:
            self.sock.bind(address)
        except OSError as exc:
            self.sock.close()
            raise PortBusy(
                f'{contacts_text(address)} cannot be used ({exc.strerror}). If another '
                'relay holds it, use a ROS_DOMAIN_ID of your own, or the same '
                'contacts_port:=<port> here and --contacts-port for isaac_bringup.py.')
        self.touching = set()
        self.create_timer(0.005, self._poll)
        self.get_logger().info(f'{contacts_text(address)} -> ground_truth/contacts')

    def _poll(self):
        while True:
            try:
                data = self.sock.recv(65536)
            except BlockingIOError:
                return
            self.pub.publish(String(data=data.decode()))
            try:
                msg = json.loads(data)
            except ValueError:
                continue
            now = set()
            for c in msg.get('contacts', []):
                key = (c.get('link'), c.get('other'))
                now.add(key)
                if key not in self.touching:
                    self.get_logger().warn(
                        f"t={msg.get('t', 0):.2f}: {key[0]} touches {key[1]} at "
                        f"{c.get('p')} ({c.get('force', 0):.0f} N)")
            self.touching = now


def main():
    rclpy.init()
    try:
        node = ContactRelay()
    except PortBusy as exc:
        get_logger('isaac_contact_relay').error(str(exc))
        rclpy.try_shutdown()
        sys.exit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
