"""Project 1 rosbridge-style gateway with builtin services and A* planning."""

from __future__ import annotations

import json
import math
import socket
import threading
import uuid
from collections import defaultdict
from typing import Any, DefaultDict, Dict, List, Optional, Set, Tuple

HOST = "127.0.0.1"
PORT = 9095


def send_line(conn: socket.socket, message: Dict[str, Any]) -> None:
    try:
        conn.sendall((json.dumps(message, separators=(",", ":")) + "\n").encode("utf-8"))
    except OSError:
        pass


class MinHeap:
    """A hand-rolled array-backed binary min-heap. No `heapq`, no other
    library heap/priority-queue utility of any kind: every operation below
    (sift-up, sift-down, bottom-up heapify) is implemented from scratch, as
    required by the heap portion of Project 1."""

    def __init__(self, initial: Optional[List[float]] = None) -> None:
        self._data: List[float] = [float(v) for v in initial] if initial else []
        # Bottom-up heapify: sift down every non-leaf node, starting from
        # the last one, in O(n) total.
        for i in range(len(self._data) // 2 - 1, -1, -1):
            self._sift_down(i)

    def __len__(self) -> int:
        return len(self._data)

    def to_list(self) -> List[float]:
        return list(self._data)

    def _sift_up(self, i: int) -> None:
        while i > 0:
            parent = (i - 1) // 2
            if self._data[i] < self._data[parent]:
                self._data[i], self._data[parent] = self._data[parent], self._data[i]
                i = parent
            else:
                break

    def _sift_down(self, i: int) -> None:
        n = len(self._data)
        while True:
            left = 2 * i + 1
            right = 2 * i + 2
            smallest = i
            if left < n and self._data[left] < self._data[smallest]:
                smallest = left
            if right < n and self._data[right] < self._data[smallest]:
                smallest = right
            if smallest == i:
                break
            self._data[i], self._data[smallest] = self._data[smallest], self._data[i]
            i = smallest

    def push(self, value: float) -> None:
        self._data.append(float(value))
        self._sift_up(len(self._data) - 1)

    def pop_min(self) -> float:
        if not self._data:
            raise IndexError("pop_min from an empty heap")
        top = self._data[0]
        last = self._data.pop()
        if self._data:
            self._data[0] = last
            self._sift_down(0)
        return top


def heap_sort_values(numbers: List[Any]) -> List[float]:
    """Return `numbers` in ascending order via heap-sort on a hand-rolled
    MinHeap (no heapq). Backs the public /heap_sort service AND is the
    routine the A* planner calls each iteration to order frontier priorities
    (see PROJECT1_ASTAR.md, "/heap_sort" section)."""
    heap = MinHeap([float(v) for v in numbers])
    ordered: List[float] = []
    while len(heap) > 0:
        ordered.append(heap.pop_min())
    return ordered


class OccupancyGrid:
    def __init__(self, resolution: float, width: int, height: int, origin_x: float, origin_y: float, data: List[int]) -> None:
        self.resolution = resolution
        self.width = width
        self.height = height
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.data = data

    def in_bounds(self, cx: int, cy: int) -> bool:
        return 0 <= cx < self.width and 0 <= cy < self.height

    def index(self, cx: int, cy: int) -> int:
        return cy * self.width + cx

    def is_free(self, cx: int, cy: int) -> bool:
        if not self.in_bounds(cx, cy):
            return False
        value = self.data[self.index(cx, cy)]
        return 0 <= value < 50

    def world_to_cell(self, wx: float, wy: float) -> Tuple[int, int]:
        cx = math.floor((wx - self.origin_x) / self.resolution)
        cy = math.floor((wy - self.origin_y) / self.resolution)
        return cx, cy

    def cell_to_world(self, cx: int, cy: int) -> Tuple[float, float]:
        wx = self.origin_x + (cx + 0.5) * self.resolution
        wy = self.origin_y + (cy + 0.5) * self.resolution
        return wx, wy


class Gateway:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.subscribers: DefaultDict[str, Set[socket.socket]] = defaultdict(set)
        self.publishers: DefaultDict[str, Set[socket.socket]] = defaultdict(set)
        self.services: Dict[str, socket.socket] = {}
        self.pending_service_calls: DefaultDict[socket.socket, Dict[str, Tuple[socket.socket, Any, str]]] = defaultdict(dict)
        self.map: Optional[OccupancyGrid] = None

    def advertise(self, topic: str, conn: socket.socket) -> None:
        with self.lock:
            self.publishers[topic].add(conn)

    def unadvertise(self, topic: str, conn: socket.socket) -> None:
        with self.lock:
            self.publishers.get(topic, set()).discard(conn)

    def subscribe(self, topic: str, conn: socket.socket) -> None:
        with self.lock:
            self.subscribers[topic].add(conn)

    def unsubscribe(self, topic: str, conn: socket.socket) -> None:
        with self.lock:
            self.subscribers.get(topic, set()).discard(conn)

    def publish(self, topic: str, msg: Any) -> None:
        with self.lock:
            targets = list(self.subscribers.get(topic, set()))
        for conn in targets:
            send_line(conn, {"op": "publish", "topic": topic, "msg": msg})

    def advertise_service(self, service: str, conn: socket.socket) -> None:
        with self.lock:
            self.services[service] = conn

    def unadvertise_service(self, service: str, conn: socket.socket) -> None:
        with self.lock:
            if self.services.get(service) is conn:
                del self.services[service]

    def get_service_provider(self, service: str) -> Optional[socket.socket]:
        with self.lock:
            return self.services.get(service)

    def register_pending_service_call(self, caller_conn: socket.socket, provider_conn: socket.socket, service: str, caller_id: Any) -> str:
        provider_id = f"provider-{uuid.uuid4().hex}"
        with self.lock:
            self.pending_service_calls[provider_conn][provider_id] = (caller_conn, caller_id, service)
        return provider_id

    def complete_service_call(self, provider_conn: socket.socket, provider_id: Any, values: Any, result: bool, status: str) -> bool:
        with self.lock:
            pending = self.pending_service_calls.get(provider_conn, {}).pop(str(provider_id), None)
        if pending is None:
            return False
        caller_conn, caller_id, service = pending
        send_line(caller_conn, {"op": "service_response", "service": service, "id": caller_id, "values": values, "result": result, "status": status})
        return True

    def set_map(self, payload: Dict[str, Any]) -> None:
        try:
            info = payload["info"]
            resolution = float(info["resolution"])
            width = int(info["width"])
            height = int(info["height"])
            origin = info["origin"]
            position = origin["position"]
            data = payload["data"]
            if resolution <= 0 or width <= 0 or height <= 0:
                return
            if not isinstance(data, list) or len(data) != width * height:
                return
            for index, value in enumerate(data):
                if not isinstance(value, int):
                    return
            with self.lock:
                self.map = OccupancyGrid(
                    resolution=resolution,
                    width=width,
                    height=height,
                    origin_x=float(position["x"]),
                    origin_y=float(position["y"]),
                    data=[int(v) for v in data],
                )
        except Exception:
            pass

    def response(self, conn: socket.socket, service: str, request_id: Any, result: bool, values: Dict[str, Any], status: str = "") -> None:
        send_line(conn, {"op": "service_response", "service": service, "id": request_id, "values": values, "result": result, "status": status})

    def handle_service(self, conn: socket.socket, service: str, request_id: Any, args: Any) -> None:
        if service == "/heapify":
            values = args.get("values", []) if isinstance(args, dict) else []
            heap = MinHeap([float(v) for v in values])
            self.response(conn, service, request_id, True, {"heap": heap.to_list()})
            return

        if service == "/heap_sort":
            numbers = args.get("numbers", []) if isinstance(args, dict) else []
            self.response(conn, service, request_id, True, {"sorted": heap_sort_values(numbers)})
            return

        if service == "/plan_path":
            with self.lock:
                grid = self.map
            if grid is None:
                self.response(conn, service, request_id, False, {}, "no map")
                return
            if not isinstance(args, dict):
                self.response(conn, service, request_id, False, {}, "bad args")
                return

            start_obj = args.get("start")
            goal_obj = args.get("goal")
            if not isinstance(start_obj, dict) or not isinstance(goal_obj, dict):
                self.response(conn, service, request_id, False, {}, "bad args")
                return

            try:
                start_x = float(start_obj["pose"]["position"]["x"])
                start_y = float(start_obj["pose"]["position"]["y"])
                goal_x = float(goal_obj["pose"]["position"]["x"])
                goal_y = float(goal_obj["pose"]["position"]["y"])
            except Exception:
                self.response(conn, service, request_id, False, {}, "bad args")
                return

            start_cell = grid.world_to_cell(start_x, start_y)
            goal_cell = grid.world_to_cell(goal_x, goal_y)
            path = self.astar(start_cell, goal_cell, grid)
            if path is None:
                self.response(conn, service, request_id, False, {}, "unreachable")
                return

            poses: List[Dict[str, Any]] = []
            for cx, cy in path:
                wx, wy = grid.cell_to_world(cx, cy)
                poses.append({
                    "header": {"frame_id": "map"},
                    "pose": {
                        "position": {"x": wx, "y": wy, "z": 0.0},
                        "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                    },
                })
            plan = {"header": {"frame_id": "map"}, "poses": poses}
            self.publish("/path", plan)
            self.response(conn, service, request_id, True, {"plan": plan})
            return

        self.response(conn, service, request_id, False, {}, "unknown service")

    def astar(self, start: Tuple[int, int], goal: Tuple[int, int], grid: OccupancyGrid) -> Optional[List[Tuple[int, int]]]:
        """A* over a 4-connected grid.

        Per PROJECT1_ASTAR.md, /heap_sort is a required A* dependency: each
        iteration we ask heap_sort_values (the same routine backing the
        public /heap_sort service) to order the current frontier's
        f = g + h priorities, take its minimum, then apply a deterministic
        tie-break (insertion order, then cell coordinates) among any
        frontier cells sharing that minimum before expanding.
        """
        if not grid.is_free(start[0], start[1]) or not grid.is_free(goal[0], goal[1]):
            return None

        def heuristic(cell: Tuple[int, int]) -> int:
            return abs(cell[0] - goal[0]) + abs(cell[1] - goal[1])

        g_cost: Dict[Tuple[int, int], int] = {start: 0}
        came_from: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {start: None}
        open_set: Set[Tuple[int, int]] = {start}
        closed: Set[Tuple[int, int]] = set()
        insertion_order: Dict[Tuple[int, int], int] = {start: 0}
        order_counter = 0

        while open_set:
            open_list = list(open_set)
            priorities = [g_cost[cell] + heuristic(cell) for cell in open_list]
            sorted_priorities = heap_sort_values(priorities)
            min_priority = sorted_priorities[0]

            candidates = [cell for cell in open_list if g_cost[cell] + heuristic(cell) == min_priority]
            candidates.sort(key=lambda cell: (insertion_order[cell], cell[1], cell[0]))
            current = candidates[0]

            open_set.discard(current)
            closed.add(current)

            if current == goal:
                path: List[Tuple[int, int]] = []
                cursor: Optional[Tuple[int, int]] = current
                while cursor is not None:
                    path.append(cursor)
                    cursor = came_from[cursor]
                path.reverse()
                return path

            cx, cy = current
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, ny = cx + dx, cy + dy
                if not grid.in_bounds(nx, ny) or not grid.is_free(nx, ny):
                    continue
                neighbor = (nx, ny)
                if neighbor in closed:
                    continue
                new_cost = g_cost[current] + 1
                if neighbor not in g_cost or new_cost < g_cost[neighbor]:
                    g_cost[neighbor] = new_cost
                    came_from[neighbor] = current
                    if neighbor not in open_set:
                        order_counter += 1
                        insertion_order[neighbor] = order_counter
                        open_set.add(neighbor)

        return None


gateway = Gateway()


def cleanup_connection(conn: socket.socket) -> None:
    with gateway.lock:
        for topic in list(gateway.subscribers.keys()):
            gateway.subscribers[topic].discard(conn)
        for topic in list(gateway.publishers.keys()):
            gateway.publishers[topic].discard(conn)
        for service, provider in list(gateway.services.items()):
            if provider is conn:
                del gateway.services[service]
        gateway.pending_service_calls.pop(conn, None)


def handle_client(conn: socket.socket) -> None:
    try:
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError:
        pass
    stream = conn.makefile("r", encoding="utf-8")
    try:
        while True:
            try:
                line = stream.readline()
            except OSError:
                # Abrupt disconnect (e.g. connection reset by peer). Treat
                # exactly like a clean close: stop serving this connection
                # without raising into the thread's uncaught-exception path.
                break
            if not line:
                break
            try:
                request = json.loads(line)
            except json.JSONDecodeError:
                send_line(conn, {"op": "status", "level": "error", "msg": "malformed json"})
                continue

            op = request.get("op")
            if op == "advertise":
                topic = request.get("topic")
                if isinstance(topic, str):
                    gateway.advertise(topic, conn)
            elif op == "unadvertise":
                topic = request.get("topic")
                if isinstance(topic, str):
                    gateway.unadvertise(topic, conn)
            elif op == "subscribe":
                topic = request.get("topic")
                if isinstance(topic, str):
                    gateway.subscribe(topic, conn)
                    send_line(conn, {"op": "status", "level": "info", "msg": f"subscribed to {topic}", "id": request.get("id")})
            elif op == "unsubscribe":
                topic = request.get("topic")
                if isinstance(topic, str):
                    gateway.unsubscribe(topic, conn)
            elif op == "publish":
                topic = request.get("topic")
                if isinstance(topic, str):
                    msg = request.get("msg")
                    if topic == "/map" and isinstance(msg, dict):
                        gateway.set_map(msg)
                    gateway.publish(topic, msg)
            elif op == "advertise_service":
                service = request.get("service")
                if isinstance(service, str):
                    gateway.advertise_service(service, conn)
                    send_line(conn, {"op": "status", "level": "info", "msg": f"advertised service {service}", "id": request.get("id")})
            elif op == "unadvertise_service":
                service = request.get("service")
                if isinstance(service, str):
                    gateway.unadvertise_service(service, conn)
            elif op == "call_service":
                service = request.get("service")
                request_id = request.get("id")
                args = request.get("args")
                if service in ("/heapify", "/heap_sort", "/plan_path"):
                    gateway.handle_service(conn, service, request_id, args if isinstance(args, dict) else {})
                else:
                    provider = gateway.get_service_provider(service)
                    if provider is None:
                        gateway.response(conn, service, request_id, False, {}, "missing provider")
                    else:
                        provider_id = gateway.register_pending_service_call(conn, provider, service, request_id)
                        send_line(provider, {"op": "call_service", "service": service, "id": provider_id, "args": args})
            elif op == "service_response":
                service = request.get("service")
                provider_id = request.get("id")
                values = request.get("values", {})
                result = bool(request.get("result", False))
                status = request.get("status", "")
                if isinstance(service, str) and provider_id is not None:
                    gateway.complete_service_call(conn, provider_id, values, result, status)
            else:
                send_line(conn, {"op": "status", "level": "error", "msg": "unknown op", "id": request.get("id")})
    finally:
        cleanup_connection(conn)
        try:
            conn.close()
        except OSError:
            pass


def serve_forever() -> None:
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((HOST, PORT))
    server.listen()
    print(f"listening on {HOST}:{PORT}", flush=True)
    try:
        while True:
            conn, _ = server.accept()
            threading.Thread(target=handle_client, args=(conn,), daemon=True).start()
    finally:
        server.close()


if __name__ == "__main__":
    serve_forever()
