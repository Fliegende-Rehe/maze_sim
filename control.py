import socket
import struct


class Controller:
    def __init__(self, cmd_host: str, cmd_port: int):
        self.cmd_host = cmd_host
        self.cmd_port = cmd_port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, linear_x: float, angular_z: float):
        packet = struct.pack("<2f", float(linear_x), float(angular_z))
        self.sock.sendto(packet, (self.cmd_host, self.cmd_port))

    def stop(self):
        self.send(0.0, 0.0)

    def is_connected(self) -> bool:
        try:
            self.sock.sendto(b"", (self.cmd_host, self.cmd_port))
            return True
        except (socket.timeout, OSError):
            return False
