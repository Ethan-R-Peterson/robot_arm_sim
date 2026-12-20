"""Synchronous MBot Bridge WebSocket client for map, pose, and path messages."""

import base64
import heapq
import hashlib
import json
import math
import os
import socket
import struct


CONNECT_TIMEOUT = 5.0
MAX_FRAME_SIZE = 16 * 1024 * 1024
MAP_CHANNEL = "SLAM_MAP"
POSE_CHANNEL = "SLAM_POSE"
PATH_CHANNEL = "CONTROLLER_PATH"


class BridgeError(RuntimeError):
    """An MBot Bridge request or response failed."""


def validate_endpoint(host, port):
    if not isinstance(host, str) or not host.strip():
        raise ValueError("enter a hostname or IP address")
    host = host.strip()
    if any(char in host for char in "/?#@") or "://" in host:
        raise ValueError("enter a hostname or IP address, not a URL")
    if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
        raise ValueError("port must be an integer from 1 to 65535")
    return host, port


class MbotBridge:
    def __init__(self, host, port, timeout=CONNECT_TIMEOUT):
        self.host, self.port = validate_endpoint(host, port)
        self.timeout = timeout

    def _connect(self):
        sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        try:
            sock.settimeout(self.timeout)
            host_header = "[%s]" % self.host if ":" in self.host else self.host
            key = base64.b64encode(os.urandom(16)).decode("ascii")
            request = (
                "GET / HTTP/1.1\r\n"
                "Host: %s:%d\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                "Sec-WebSocket-Key: %s\r\n"
                "Sec-WebSocket-Version: 13\r\n\r\n"
            ) % (host_header, self.port, key)
            sock.sendall(request.encode("ascii"))
            stream = sock.makefile("rb")
            status = stream.readline(4096).decode("ascii", "replace").strip()
            if " 101 " not in status:
                raise BridgeError("MBot Bridge rejected the WebSocket handshake: " + status)
            headers = {}
            while True:
                line = stream.readline(4096)
                if not line:
                    raise BridgeError("MBot Bridge closed during the WebSocket handshake")
                if line in (b"\r\n", b"\n"):
                    break
                name, separator, value = line.decode("ascii", "replace").partition(":")
                if separator:
                    headers[name.strip().lower()] = value.strip()
            expected = base64.b64encode(
                hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode("ascii")).digest()
            ).decode("ascii")
            if headers.get("sec-websocket-accept") != expected:
                raise BridgeError("MBot Bridge returned an invalid WebSocket handshake")
            return sock, stream
        except Exception:
            sock.close()
            raise

    @staticmethod
    def _send_frame(sock, opcode, payload):
        payload = bytes(payload)
        first = 0x80 | opcode
        length = len(payload)
        mask = os.urandom(4)
        if length < 126:
            header = bytes((first, 0x80 | length))
        elif length < 65536:
            header = bytes((first, 0x80 | 126)) + struct.pack("!H", length)
        else:
            header = bytes((first, 0x80 | 127)) + struct.pack("!Q", length)
        masked = bytes(value ^ mask[index % 4] for index, value in enumerate(payload))
        sock.sendall(header + mask + masked)

    @staticmethod
    def _read_exact(stream, length):
        data = stream.read(length)
        if len(data) != length:
            raise BridgeError("MBot Bridge closed before replying")
        return data

    def _receive_text(self, sock, stream):
        fragments = []
        expected_opcode = None
        while True:
            first, second = self._read_exact(stream, 2)
            fin = bool(first & 0x80)
            opcode = first & 0x0F
            masked = bool(second & 0x80)
            length = second & 0x7F
            if length == 126:
                length = struct.unpack("!H", self._read_exact(stream, 2))[0]
            elif length == 127:
                length = struct.unpack("!Q", self._read_exact(stream, 8))[0]
            if length > MAX_FRAME_SIZE:
                raise BridgeError("MBot Bridge response exceeds the frame size limit")
            mask = self._read_exact(stream, 4) if masked else b""
            payload = self._read_exact(stream, length)
            if masked:
                payload = bytes(value ^ mask[index % 4] for index, value in enumerate(payload))

            if opcode == 0x8:
                raise BridgeError("MBot Bridge closed the WebSocket connection")
            if opcode == 0x9:
                self._send_frame(sock, 0xA, payload)
                continue
            if opcode == 0xA:
                continue
            if opcode in (0x1, 0x2):
                if expected_opcode is not None:
                    raise BridgeError("MBot Bridge sent an unexpected data frame")
                expected_opcode = opcode
                fragments = [payload]
            elif opcode == 0x0 and expected_opcode is not None:
                fragments.append(payload)
            else:
                raise BridgeError("MBot Bridge sent an invalid WebSocket frame")

            if sum(map(len, fragments)) > MAX_FRAME_SIZE:
                raise BridgeError("MBot Bridge response exceeds the frame size limit")
            if fin:
                if expected_opcode != 0x1:
                    raise BridgeError("MBot Bridge response was not a JSON text frame")
                return b"".join(fragments).decode("utf-8")

    def _exchange(self, message):
        sock, stream = self._connect()
        try:
            self._send_frame(sock, 0x1, json.dumps(message, separators=(",", ":"), allow_nan=False).encode("utf-8"))
            try:
                reply = json.loads(self._receive_text(sock, stream))
            except (UnicodeError, json.JSONDecodeError) as error:
                raise BridgeError("MBot Bridge returned invalid JSON") from error
            if not isinstance(reply, dict):
                raise BridgeError("MBot Bridge returned a non-object response")
            if reply.get("type") == "error":
                raise BridgeError(str(reply.get("data", "MBot Bridge request failed")))
            if reply.get("type") != "response" or not isinstance(reply.get("data"), dict):
                raise BridgeError("MBot Bridge returned an unexpected response")
            if reply.get("channel") != message["channel"] or reply.get("dtype") != message["dtype"]:
                raise BridgeError("MBot Bridge response channel or type did not match the request")
            return reply["data"]
        except (OSError, socket.timeout) as error:
            raise BridgeError("MBot Bridge connection failed: %s" % error) from error
        finally:
            stream.close()
            sock.close()

    def get_pose(self):
        data = self._exchange({
            "type": "request", "channel": POSE_CHANNEL,
            "dtype": "pose2D_t", "as_bytes": False,
        })
        try:
            pose = {name: float(data[name]) for name in ("x", "y", "theta")}
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            raise BridgeError("SLAM_POSE response is missing numeric x, y, or theta") from error
        if not all(math.isfinite(value) for value in pose.values()):
            raise BridgeError("SLAM_POSE contains a non-finite value")
        return pose

    def get_map(self):
        data = self._exchange({
            "type": "request", "channel": MAP_CHANNEL,
            "dtype": "occupancy_grid_t", "as_bytes": False,
        })
        try:
            width, height = data["width"], data["height"]
            resolution = float(data["meters_per_cell"])
            origin_x, origin_y = float(data["origin_x"]), float(data["origin_y"])
            encoded_cells = data["cells"]
            if (isinstance(width, bool) or not isinstance(width, int)
                    or isinstance(height, bool) or not isinstance(height, int)
                    or width <= 0 or height <= 0 or not math.isfinite(resolution) or resolution <= 0):
                raise ValueError("invalid map dimensions or resolution")
            if not math.isfinite(origin_x) or not math.isfinite(origin_y):
                raise ValueError("invalid map origin")
            if not isinstance(encoded_cells, str):
                raise ValueError("map cells must be a base64 string")
            raw = base64.b64decode(encoded_cells, validate=True)
            if len(raw) != width * height:
                raise ValueError("map cell count does not match width * height")
            if "num_cells" in data and data["num_cells"] != width * height:
                raise ValueError("map num_cells does not match width * height")
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            raise BridgeError("SLAM_MAP response is invalid: %s" % error) from error

        occupancy = [-1 if value == 0 else (0 if value >= 128 else 100) for value in raw]
        return {
            "header": {"frame_id": "map"},
            "info": {
                "resolution": resolution, "width": width, "height": height,
                "origin": {
                    "position": {"x": origin_x, "y": origin_y, "z": 0.0},
                    "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                },
            },
            "data": occupancy,
        }

    def publish_path(self, path):
        if not isinstance(path, list) or not path:
            raise ValueError("path must contain at least one waypoint")
        waypoints = []
        for item in path:
            try:
                waypoint = {key: float(item[key]) for key in ("x", "y", "theta")}
            except (KeyError, TypeError, ValueError, OverflowError) as error:
                raise ValueError("each waypoint needs numeric x, y, and theta") from error
            if not all(math.isfinite(value) for value in waypoint.values()):
                raise ValueError("waypoint values must be finite")
            waypoints.append(waypoint)
        self._publish({
            "type": "publish", "channel": PATH_CHANNEL, "dtype": "path2D_t",
            "data": {"path_length": len(waypoints), "path": waypoints},
        })

    def stop(self):
        self._publish({
            "type": "publish", "channel": "MBOT_VEL_CMD", "dtype": "twist2D_t",
            "data": {"vx": 0, "vy": 0, "wz": 0},
        })

    def _publish(self, message):
        sock, stream = self._connect()
        try:
            self._send_frame(sock, 0x1, json.dumps(message, separators=(",", ":"), allow_nan=False).encode("utf-8"))
        except (OSError, socket.timeout) as error:
            raise BridgeError("MBot Bridge publish failed: %s" % error) from error
        finally:
            stream.close()
            sock.close()


def plan_map_path(map_payload, pose, goal_x, goal_y):
    """Plan a 4-connected shortest path in a validated MBot occupancy map."""
    if not math.isfinite(goal_x) or not math.isfinite(goal_y):
        raise ValueError("goal coordinates must be finite")
    info = map_payload["info"]
    width, height = info["width"], info["height"]
    resolution = info["resolution"]
    origin = info["origin"]["position"]
    data = map_payload["data"]

    def cell(x, y):
        return (
            math.floor((x - origin["x"]) / resolution),
            math.floor((y - origin["y"]) / resolution),
        )

    def free(point):
        x, y = point
        return 0 <= x < width and 0 <= y < height and 0 <= data[y * width + x] < 50

    start, goal = cell(pose["x"], pose["y"]), cell(goal_x, goal_y)
    if not free(start) or not free(goal):
        raise ValueError("robot pose or goal is outside the free map area")

    def heuristic(point):
        return abs(point[0] - goal[0]) + abs(point[1] - goal[1])

    queue = [(heuristic(start), 0, start)]
    costs, previous = {start: 0}, {start: None}
    while queue:
        _, cost, current = heapq.heappop(queue)
        if cost != costs[current]:
            continue
        if current == goal:
            break
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            neighbor = current[0] + dx, current[1] + dy
            new_cost = cost + 1
            if free(neighbor) and new_cost < costs.get(neighbor, float("inf")):
                costs[neighbor] = new_cost
                previous[neighbor] = current
                heapq.heappush(queue, (new_cost + heuristic(neighbor), new_cost, neighbor))
    if goal not in previous:
        raise ValueError("goal is unreachable")

    cells = []
    cursor = goal
    while cursor is not None:
        cells.append(cursor)
        cursor = previous[cursor]
    cells.reverse()
    coordinates = [
        (origin["x"] + (x + .5) * resolution, origin["y"] + (y + .5) * resolution)
        for x, y in cells
    ]
    path = []
    for index, (x, y) in enumerate(coordinates):
        if index + 1 < len(coordinates):
            next_x, next_y = coordinates[index + 1]
            theta = math.atan2(next_y - y, next_x - x)
        elif index:
            previous_x, previous_y = coordinates[index - 1]
            theta = math.atan2(y - previous_y, x - previous_x)
        else:
            theta = pose["theta"]
        path.append({"x": x, "y": y, "theta": theta})
    return path
