"""Foreground Project 3 runtime. No robot or motion producers start here."""
import argparse
import errno
from pathlib import Path
import threading
import time

from gateway import Gateway
from nodes import ParameterServer, RobotStatePublisher, RobotWorldStatePublisher
from choreography import JointStatePublisher, FiniteStateMachine
from mbot_bridge import BridgeError, MbotBridge, plan_map_path, validate_endpoint
from rx200_rosbridge import RX200Rosbridge


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=9095, help="TCP port (default: 9095)")
    runtime_mode = parser.add_mutually_exclusive_group()
    runtime_mode.add_argument("--demo", action="store_true", help="start the simulated joint servo and FSM")
    runtime_mode.add_argument("--arm", action="store_true",
                              help="start the FSM without a simulated joint servo for hardware feedback")
    parser.add_argument("--fsm-dir", type=Path, default=Path(__file__).resolve().parents[1]/"fsm", help="saved choreography directory")
    args = parser.parse_args()
    bus = Gateway()
    ParameterServer(bus)
    state = RobotStatePublisher(bus)
    world = RobotWorldStatePublisher(bus, state)
    servo = JointStatePublisher(bus) if args.demo else None
    fsm = FiniteStateMachine(bus, args.fsm_dir) if args.demo or args.arm else None
    driver_last_seen = None
    driver_last_status = None

    def driver_status(message):
        nonlocal driver_last_seen, driver_last_status
        if isinstance(message, dict) and message.get("source") == "trajectory" and message.get("torque_enabled") is True:
            driver_last_seen = time.monotonic()
            driver_last_status = message

    bus.subscribe_local("/rx200_driver/status", driver_status)

    def driver_ready():
        return driver_last_seen is not None and time.monotonic() - driver_last_seen < 2.0

    def runtime_status(arguments):
        return {"mode": "arm" if args.arm else "demo" if args.demo else "run",
                "driver_ready": driver_ready() if args.arm else False,
                "driver": driver_last_status if args.arm and driver_ready() else None}, True, ""

    bus.register_local_service("/runtime/status", runtime_status)
    if args.arm:
        def require_driver(handler, starts_motion):
            def guarded(arguments):
                if starts_motion(arguments) and not driver_ready():
                    return {}, False, ("RX200 hardware driver is not ready. Start `make arm` in "
                                       "rx200_driver and wait for its connection before Run editor.")
                return handler(arguments)
            return guarded

        for service, starts_motion in (
            ("update_logic", lambda arguments: True),
            ("set_running", lambda arguments: isinstance(arguments, dict) and arguments.get("data") is True),
            ("fire_transition", lambda arguments: True),
        ):
            name = "/fsm/" + service
            bus.local_services[name] = require_driver(bus.local_services[name], starts_motion)

    def mbot_call(service):
        def call(arguments):
            try:
                if not isinstance(arguments, dict):
                    raise ValueError("expected an object containing host and port")
                bridge = MbotBridge(arguments.get("host"), arguments.get("port"))
                if service == "/mbot/get_map":
                    map_payload = bridge.get_map()
                    bus.publish("/map", map_payload)
                    return {"map": map_payload}, True, ""
                if service == "/mbot/get_pose":
                    return {"pose": bridge.get_pose()}, True, ""
                if service == "/mbot/plan":
                    map_payload = bridge.get_map()
                    pose = bridge.get_pose()
                    bus.publish("/map", map_payload)
                    path = plan_map_path(
                        map_payload, pose, float(arguments["x"]), float(arguments["y"])
                    )
                    return {"path": path}, True, ""
                if service == "/mbot/send_path":
                    bridge.publish_path(arguments.get("path"))
                    return {"published": True}, True, ""
                bridge.stop()
                return {"published": True}, True, ""
            except (BridgeError, OSError, ValueError, TypeError, KeyError, OverflowError) as error:
                return {}, False, str(error)
        return call

    for service in ("/mbot/get_map", "/mbot/get_pose", "/mbot/plan",
                    "/mbot/send_path", "/mbot/stop"):
        bus.register_local_service(service, mbot_call(service), lock_held=False)

    rx200_lock = threading.RLock()
    rx200_client = None

    def rx200_connect(arguments):
        nonlocal rx200_client
        try:
            if not isinstance(arguments, dict):
                raise ValueError("expected an object containing host and port")
            host, port = validate_endpoint(arguments.get("host"), arguments.get("port"))
            with rx200_lock:
                if (rx200_client and rx200_client.host == host and rx200_client.port == port
                        and rx200_client.snapshot()["connected"]):
                    return rx200_client.snapshot(), True, ""
                if rx200_client:
                    rx200_client.disconnect()
                    rx200_client = None
                client = RX200Rosbridge(
                    host, port, lambda message: bus.publish("/joint_states", message)
                )
                try:
                    state = client.start()
                except (BridgeError, OSError, ValueError, TypeError, OverflowError):
                    client.disconnect()
                    raise
                rx200_client = client
                return state, True, ""
        except (BridgeError, OSError, ValueError, TypeError, OverflowError) as error:
            return {}, False, str(error)

    def rx200_disconnect(arguments):
        nonlocal rx200_client
        with rx200_lock:
            client = rx200_client
            rx200_client = None
        if client:
            client.disconnect()
        return {"connected": False}, True, ""

    def rx200_state(arguments):
        with rx200_lock:
            if not rx200_client:
                return {"connected": False, "error": "", "positions": {}, "updated": None}, True, ""
            return rx200_client.snapshot(), True, ""

    def rx200_send_target(arguments):
        if not isinstance(arguments, dict):
            return {}, False, "expected target positions for the RX200 arm"
        with rx200_lock:
            client = rx200_client
            if not client:
                return {}, False, "RX200 rosbridge is not connected"
            try:
                client.publish_group(arguments.get("positions"))
                return {"published": True}, True, ""
            except (BridgeError, OSError, ValueError, TypeError, OverflowError) as error:
                return {}, False, str(error)

    for service, handler in (
        ("/rx200/connect", rx200_connect),
        ("/rx200/disconnect", rx200_disconnect),
        ("/rx200/state", rx200_state),
        ("/rx200/send_target", rx200_send_target),
    ):
        bus.register_local_service(service, handler, lock_held=False)

    def viewer_model(args):
        robot = state.robot
        if robot is None:
            return {}, False, "no robot loaded"
        return {"version": state.loaded_version, "root": robot.root, "links": robot.links,
                "visuals": robot.visuals, "joints": [{"name": j.name, "kind": j.kind,
                "parent": j.parent, "child": j.child,
                "lower": None if j.kind in ("continuous", "fixed") else j.lower,
                "upper": None if j.kind in ("continuous", "fixed") else j.upper}
                for j in robot.joints]}, True, ""
    bus.local_services["/viewer/model"] = viewer_model
    stop = threading.Event()

    # Update loop for the joint servo, FSM, and state publishers. 
    # Runs in a separate thread and ticks the servo and FSM if demo mode is enabled, as well as ticking the state and world publishers. 
    def update():
        previous = time.monotonic()
        while not stop.is_set():
            start = time.monotonic()
            # Model replacement, status publication, and both transform
            # publications are atomic with respect to external service calls.
            with bus.lock:
                with rx200_lock:
                    live_arm = bool(rx200_client and rx200_client.snapshot()["connected"])
                if servo and not live_arm:
                    servo.tick(min(start-previous, .25))
                if fsm:
                    fsm.tick()
                state.tick()
                world.tick()
                bus.expire_calls()
            previous = start
            stop.wait(max(0.0, 0.1 - (time.monotonic() - start)))

    # Start the update loop in a separate thread.
    worker = threading.Thread(target=update, daemon=True)
    worker.start()
    try:
        # Start the TCP server to listen for incoming connections on the specified port.
        bus.serve(port=args.port)

        
    except KeyboardInterrupt:
        pass
    except OSError as error:
        if error.errno == errno.EADDRINUSE:
            parser.exit(1, "Port %d is already in use. Stop the existing runtime with Ctrl+C "
                        "in its terminal, then try again.\n"
                        "To identify it: lsof -nP -iTCP:%d -sTCP:LISTEN\n"
                        "Or use another port: python3 src/main.py --demo --port 9195\n"
                        % (args.port, args.port))
        raise
    finally:
        stop.set()
        with rx200_lock:
            client = rx200_client
            rx200_client = None
        if client:
            client.disconnect()
        worker.join(timeout=2)


if __name__ == "__main__":
    main()
