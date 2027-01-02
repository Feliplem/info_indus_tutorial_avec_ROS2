"""Enregistre un dessin dans un fichier CSV : points demandés et positions du stylo.

    ros2 run five_bars_trace record [--ros-args -p output:=fichier.csv]

À lancer AVANT le dessin. L'enregistrement commence au premier point demandé et se termine
tout seul, end_delay secondes après le dernier (ou avec Ctrl+C).
"""
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from five_bars_trace.trace import ESTIMATED, REQUESTED, SIMULATED, write_trace

TOPICS = {
    REQUESTED: "/five_bars/pen_target",
    ESTIMATED: "/five_bars/pen_position",      # calculé avec les angles des moteurs
    SIMULATED: "/five_bars/sim/pen_position",  # absent avec le robot réel
}


class RecordNode(Node):
    def __init__(self):
        super().__init__("five_bars_record")
        self.declare_parameter("output", "")
        self.declare_parameter("end_delay", 5.0)  # s, doit dépasser l'intervalle d'envoi
        self.end_delay = self.get_parameter("end_delay").value
        name = time.strftime("trace_%Y-%m-%d_%Hh%Mm%S.csv")
        self.output = Path(self.get_parameter("output").value
                           or Path("src/five_bars_trace/traces") / name)

        self.trace = {kind: [] for kind in TOPICS}
        self.last_target = None  # heure de réception du dernier point demandé
        self.subscribers = [
            self.create_subscription(
                PointStamped, topic, lambda msg, kind=kind: self.on_position(kind, msg), 1000)
            for kind, topic in TOPICS.items()]
        self.get_logger().info("En attente du dessin...")

    def on_position(self, kind, msg):
        if kind == REQUESTED:
            if self.last_target is None:
                self.get_logger().info("Enregistrement commencé")
            self.last_target = time.monotonic()
        if self.last_target is not None:
            t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            self.trace[kind].append((t, msg.point.x, msg.point.y))

    def finished(self):
        return (self.last_target is not None
                and time.monotonic() - self.last_target > self.end_delay)

    def save(self):
        if not self.trace[REQUESTED]:
            self.get_logger().warn("Aucun point demandé : rien n'est enregistré")
            return
        # Temps compté à partir du premier point demandé
        start = self.trace[REQUESTED][0][0]
        trace = {kind: [(t - start, x, y) for t, x, y in positions]
                 for kind, positions in self.trace.items()}
        self.output.parent.mkdir(parents=True, exist_ok=True)
        write_trace(self.output, trace)
        counts = ", ".join(f"{kind} : {len(positions)}" for kind, positions in trace.items())
        self.get_logger().info(f"Tracé enregistré dans {self.output.resolve()} ({counts})")


def main(args=None):
    rclpy.init(args=args)
    node = RecordNode()
    try:
        while rclpy.ok() and not node.finished():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
