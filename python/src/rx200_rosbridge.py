"""RX200 rosbridge connection for live joint feedback and explicit arm commands."""

import json
import math
import socket
import threading
import time

from mbot_bridge import CONNECT_TIMEOUT, BridgeError, MbotBridge, validate_endpoint


JOINTS = ("waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate")
JOINT_LIMITS = {
    "waist": (-math.pi, math.pi),
    "shoulder": (math.radians(-108), math.radians(113)),
    "elbow": (math.radians(-108), math.radians(93)),
    "wrist_angle": (math.radians(-100), math.radians(123)),
    "wrist_rotate": (-math.pi, math.pi),
}
JOINT_STATES_TOPIC = "/rx200/joint_states"
JOINT_GROUP_TOPIC = "/rx200/commands/joint_group"
JOINT_STATES_TYPE = "sensor_msgs/msg/JointState"
JOINT_GROUP_TYPE = "interbotix_xs_msgs/msg/JointGroupCommand"
MAX_FEEDBACK_AGE = 3.0


class RX200Rosbridge:
    def __init__(self, host, port, on_joint_state):
        self.host, self.port = validate_endpoint(host, port)
        self.on_joint_state = on_joint_state
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.ready_event = threading.Event()
        self.socket = None
        self.stream = None
        self.thread = None
        self.feedback_monotonic = None
        self.state = {
            "connected": False, "error": "", "positions": {},
            "updated": None,
        }

    def start(self):
        self.thread = threading.Thread(target=self._receive, daemon=True)
        self.thread.start()
        self.ready_event.wait(CONNECT_TIMEOUT + 1)
        with self.lock:
            connected = self.state["connected"]
            error = self.state["error"] or "timed out connecting to rosbridge"
        if not connected:
            self.disconnect()
            raise BridgeError(error)
        return self.snapshot()

    def _receive(self):
        sock = stream = None
        try:
            bridge = MbotBridge(self.host, self.port)
            sock, stream = bridge._connect()
            with self.lock:
                self.socket, self.stream = sock, stream
            MbotBridge._send_frame(sock, 0x1, json.dumps({
                "op": "subscribe",
                "topic": JOINT_STATES_TOPIC,
                "type": JOINT_STATES_TYPE,
                "throttle_rate": 100,
                "queue_length": 1,
            }, separators=(",", ":")).encode("utf-8"))
            with self.lock:
                self.state.update(connected=True, error="")
            self.ready_event.set()
            while not self.stop_event.is_set():
                message = json.loads(bridge._receive_text(sock, stream))
                if not isinstance(message, dict):
                    raise BridgeError("rosbridge returned a non-object JSON message")
                if message.get("op") == "publish" and message.get("topic") == JOINT_STATES_TOPIC:
                    self._update_joint_state(message.get("msg"))
                elif message.get("op") == "status" and message.get("level") == "error":
                    with self.lock:
                        self.state.update(
                            connected=False,
                            error=str(message.get("msg", "rosbridge subscription error")),
                        )
                    break
        except (BridgeError, OSError, ValueError, UnicodeError, TypeError, OverflowError) as error:
            if not self.stop_event.is_set():
                with self.lock:
                    self.state.update(connected=False, error=str(error))
        finally:
            self.ready_event.set()
            with self.lock:
                self.socket = self.stream = None
                self.state["connected"] = False
            if stream is not None:
                stream.close()
            if sock is not None:
                try:
                    sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                sock.close()

    def _update_joint_state(self, message):
        if not isinstance(message, dict):
            self._feedback_error("joint-state message is not an object")
            return
        names, positions = message.get("name"), message.get("position")
        if (not isinstance(names, list) or not isinstance(positions, list)
                or len(names) != len(positions) or any(not isinstance(name, str) for name in names)
                or len(set(names)) != len(names)):
            self._feedback_error("joint-state names and positions must be matching, unique lists")
            return
        values = {}
        for name, position in zip(names, positions):
            if (isinstance(position, bool) or not isinstance(position, (int, float))
                    or not math.isfinite(position)):
                self._feedback_error("joint-state positions must be finite numbers")
                return
            values[name] = float(position)
        if not set(JOINTS).issubset(values):
            self._feedback_error("joint-state feedback is missing one or more RX200 arm joints")
            return
        with self.lock:
            self.state.update(
                positions={name: values[name] for name in JOINTS},
                updated=time.time(),
                error="",
            )
            self.feedback_monotonic = time.monotonic()
        self.on_joint_state(message)

    def _feedback_error(self, message):
        with self.lock:
            self.state["error"] = message

    def snapshot(self):
        with self.lock:
            return dict(self.state, positions=dict(self.state["positions"]))

    def publish_group(self, positions):
        if not isinstance(positions, dict) or set(positions) != set(JOINTS):
            raise ValueError("provide target positions for all five RX200 arm joints")
        command = []
        for name in JOINTS:
            value = positions[name]
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value)):
                raise ValueError("%s target must be a finite number" % name)
            lower, upper = JOINT_LIMITS[name]
            if not lower <= value <= upper:
                raise ValueError("%s target is outside the RX200 joint limits" % name)
            command.append(float(value))

        with self.lock:
            if not self.state["connected"]:
                raise BridgeError("RX200 rosbridge connection is not active")
            if self.state["error"]:
                raise BridgeError("RX200 joint feedback is invalid: %s; no command sent"
                                  % self.state["error"])
            if (self.feedback_monotonic is None
                    or time.monotonic() - self.feedback_monotonic > MAX_FEEDBACK_AGE):
                raise BridgeError("waiting for fresh /rx200/joint_states feedback; no command sent")

        bridge = MbotBridge(self.host, self.port)
        sock, stream = bridge._connect()
        try:
            MbotBridge._send_frame(sock, 0x1, json.dumps({
                "op": "advertise", "topic": JOINT_GROUP_TOPIC,
                "type": JOINT_GROUP_TYPE,
            }, separators=(",", ":")).encode("utf-8"))
            MbotBridge._send_frame(sock, 0x1, json.dumps({
                "op": "publish",
                "topic": JOINT_GROUP_TOPIC,
                "msg": {"name": "arm", "cmd": command},
            }, separators=(",", ":"), allow_nan=False).encode("utf-8"))
        except (OSError, socket.timeout) as error:
            raise BridgeError("RX200 rosbridge command failed: %s" % error) from error
        finally:
            stream.close()
            sock.close()

    def disconnect(self):
        self.stop_event.set()
        with self.lock:
            sock, stream = self.socket, self.stream
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()
        if stream is not None:
            stream.close()
        if self.thread is not None and self.thread is not threading.current_thread():
            self.thread.join(timeout=1)
