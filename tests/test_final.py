"""Final-project motion, demo, persistence, and HTTP viewer integration tests."""
import copy
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
from urllib.request import Request, urlopen

from test_checkpoint import PROJECT, WireClient, reference_origin
import test_checkpoint
from choreography import JointStatePublisher, FiniteStateMachine, validate_logic
from gateway import Gateway
from mbot_bridge import BridgeError
from nodes import ParameterServer
from robot import parse_description
from rx200_rosbridge import JOINTS as RX200_JOINTS, RX200Rosbridge


def available_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


class ChoreographyTests(unittest.TestCase):
    def setUp(self):
        self.bus = Gateway()
        ParameterServer(self.bus)
        self.servo = JointStatePublisher(self.bus)
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.fsm = FiniteStateMachine(self.bus, self.directory.name)
        self.robot = (PROJECT/"examples/demo_arm.urdf").read_text()
        self.logic = json.loads((PROJECT/"tests/fixtures/choreography.json").read_text())

    def call(self, name, args):
        return self.bus.call_local("/fsm/"+name, args)

    def test_servo_pending_targets_reload_limits_reset(self):
        self.servo.trajectory({"joint_names": ["shoulder", "future"], "points": [{"positions": [999, .5]}]})
        self.bus.call_local("/param_server/set_param", {"name": "robot_description", "value": self.robot})
        for _ in range(100):
            self.servo.tick(.1)
        self.assertAlmostEqual(self.servo.positions["shoulder"], 1.6, places=6)
        self.assertEqual(self.servo.setpoints["future"], .5)
        changed = self.robot.replace('upper="1.6"', 'upper="0.8"')
        self.bus.call_local("/param_server/set_param", {"name": "robot_description", "value": changed})
        self.servo.update_description()
        self.assertEqual(self.servo.positions["shoulder"], .8)
        self.bus.call_local("/param_server/set_param", {"name": "robot_description", "value": "bad xml"})
        self.servo.tick(.1)
        self.assertEqual(self.servo.positions["shoulder"], .8)
        values, ok, _ = self.servo.reset({})
        self.assertTrue(ok)
        self.assertAlmostEqual(values["positions"]["shoulder"], .2)
        self.assertEqual(values["positions"]["base_yaw"], 0)
        self.assertNotIn("future", self.servo.positions)

    def test_validation_atomic_replace(self):
        self.assertTrue(self.call("update_logic", self.logic)[1])
        invalid = []
        for modify in [lambda d: d.update(initial_state="missing"),
                       lambda d: d["states"].append(copy.deepcopy(d["states"][0])),
                       lambda d: d["states"][0].update(epsilon=-1),
                       lambda d: d["states"][0].update(hold_seconds=-1),
                       lambda d: d["states"][0].update(on_arrival="missing"),
                       lambda d: d["states"][0]["transitions"][0].update(next_state="missing"),
                       lambda d: d["states"][0]["target"].update(positions=[]),
                       lambda d: d["states"][0]["transitions"].append(copy.deepcopy(d["states"][0]["transitions"][0]))]:
            doc = copy.deepcopy(self.logic)
            modify(doc)
            invalid.append(doc)
        for doc in invalid:
            with self.subTest(doc=doc):
                response = self.call("update_logic", doc)
                self.assertFalse(response[1])
                self.assertTrue(response[2])
                self.assertEqual(self.call("get_logic", {})[0], self.logic)

    def test_feedback_hold_pause_transitions_and_saved_drafts(self):
        statuses = []
        trajectories = []
        self.bus.subscribe_local("/fsm/status", statuses.append)
        self.bus.subscribe_local("/joint_trajectory", trajectories.append)
        self.call("update_logic", self.logic)
        self.assertEqual(trajectories[-1]["points"][-1]["positions"],
                         self.logic["states"][0]["target"]["positions"])
        target = self.logic["states"][0]["target"]
        self.fsm.feedback({"name": target["joint_names"], "position": target["positions"]})
        self.fsm.tick()
        self.assertEqual(self.fsm.current, "home")
        self.assertEqual(statuses[-1]["max_joint_error"], 0.0)
        self.assertTrue(statuses[-1]["within_epsilon"])
        self.fsm.arrived = time.monotonic()-1
        self.fsm.tick()
        self.assertEqual(self.fsm.current, "raised")
        self.assertEqual(trajectories[-1]["points"][-1]["positions"],
                         self.logic["states"][1]["target"]["positions"])
        self.call("set_running", {"data": False})
        self.assertFalse(self.call("fire_transition", {"transition": "wave_left"})[1])
        self.assertFalse(self.call("set_running", {"data": 1})[1])
        self.call("set_running", {"data": True})
        self.assertTrue(self.call("fire_transition", {"transition": "wave_left"})[1])
        self.assertEqual(self.fsm.current, "left")
        # A saved draft is intentionally unvalidated and never auto-deployed.
        draft = {"identifier": "draft", "initial_state": "unfinished", "states": []}
        self.assertTrue(self.call("save_to_file", draft)[1])
        self.assertEqual(self.call("list_saved", {})[0], {"identifiers": ["draft"]})
        self.assertEqual(self.call("load_from_file", {"identifier": "draft"})[0]["states"], [])
        self.assertEqual(self.fsm.current, "left")
        for identifier in ("../escape", "/tmp/x", "has space", "", "x"*65):
            self.assertFalse(self.call("save_to_file", {"identifier": identifier})[1])

    def test_bundled_examples_and_ignored_extensions(self):
        robot = parse_description(self.robot)
        self.assertEqual(robot.visuals["upper_arm"]["kind"], "box")
        self.assertEqual(robot.visuals["upper_arm"]["color"], [.25, .65, .9, 1])
        extended = self.robot.replace('<link name="base_link">', '<link name="base_link"><collision><nonsense/></collision><inertial><mass value="bad"/></inertial>')
        data = parse_description(extended).extensions["base_link"]
        self.assertEqual(data["inertial"][0]["children"][0]["attributes"]["value"], "bad")
        validate_logic(self.logic)


class RX200Tests(unittest.TestCase):
    def test_bundled_description_has_rx200_arm_joints_and_limits(self):
        robot = parse_description((PROJECT/"examples/rx200.urdf").read_text())
        self.assertEqual(robot.root, "rx200/base_link")
        moving = {joint.name: joint for joint in robot.joints if joint.kind != "fixed"}
        self.assertTrue(set(RX200_JOINTS).issubset(moving))
        self.assertEqual(moving["waist"].axis, (0, 0, 1))
        self.assertAlmostEqual(moving["shoulder"].lower, -1.8849555921538759)
        self.assertAlmostEqual(moving["wrist_angle"].upper, 2.1467549799530254)
        self.assertEqual(robot.visuals["rx200/upper_arm_link"]["kind"], "mesh")

    def test_feedback_validation_and_bounded_explicit_command(self):
        published = []
        client = RX200Rosbridge("localhost", 9090, published.append)
        message = {
            "header": {"stamp": {"sec": 1, "nanosec": 2}},
            "name": list(RX200_JOINTS) + ["left_finger", "right_finger"],
            "position": [0.1, 0.2, -0.3, 0.4, -0.5, 0.02, -0.02],
        }
        client._update_joint_state({"name": ["waist"], "position": [0.0]})
        self.assertEqual(published, [])
        self.assertIn("missing", client.snapshot()["error"])
        client._update_joint_state(message)
        self.assertEqual(published, [message])
        self.assertEqual(client.snapshot()["error"], "")
        self.assertEqual(client.snapshot()["positions"]["wrist_rotate"], -0.5)

        with self.assertRaises(BridgeError):
            client.publish_group(dict.fromkeys(RX200_JOINTS, 0.0))
        client.state["connected"] = True
        client.feedback_monotonic = None
        with self.assertRaises(BridgeError):
            client.publish_group(dict.fromkeys(RX200_JOINTS, 0.0))
        with self.assertRaises(ValueError):
            client.publish_group(dict.fromkeys(RX200_JOINTS, 4.0))

        class FakeSocket:
            def close(self):
                pass

            def shutdown(self, _):
                pass

        class FakeStream:
            def close(self):
                pass

        sock, stream = FakeSocket(), FakeStream()
        client.feedback_monotonic = time.monotonic()
        with patch("rx200_rosbridge.MbotBridge._connect", return_value=(sock, stream)), \
                patch("rx200_rosbridge.MbotBridge._send_frame") as send:
            client.publish_group(dict.fromkeys(RX200_JOINTS, 0.0))
        messages = [json.loads(call.args[2].decode()) for call in send.call_args_list]
        self.assertEqual(messages[0]["op"], "advertise")
        self.assertEqual(messages[1]["topic"], "/rx200/commands/joint_group")
        self.assertEqual(messages[1]["msg"], {"name": "arm", "cmd": [0.0]*5})


class FinalWireTests(unittest.TestCase):
    setUpClass = classmethod(test_checkpoint.RuntimeTests.setUpClass.__func__)
    tearDownClass = classmethod(test_checkpoint.RuntimeTests.tearDownClass.__func__)

    def setUp(self):
        self.client = WireClient()
        self.addCleanup(self.client.close)

    def test_general_axis_motion_branch_and_negative_continuous(self):
        text = '''<robot><link name="root"/><link name="a"/><link name="b"/><link name="fixed"/>
        <joint name="rotate" type="continuous"><parent link="root"/><child link="a"/>
          <origin xyz=".2 -.3 .4" rpy=".7 -.8 .9"/><axis xyz="1 2 3"/></joint>
        <joint name="slide" type="prismatic"><parent link="a"/><child link="b"/>
          <origin xyz=".3 .4 -.2" rpy="-.2 .6 .1"/><axis xyz="2 -1 .5"/><limit lower="-2" upper="2"/></joint>
        <joint name="fixed" type="fixed"><parent link="root"/><child link="fixed"/><origin xyz="1 0 0"/></joint></robot>'''
        c = self.client
        c.load(text)
        c.subscribe("/xform_world")
        c.subscribe("/tf")
        stamp = {"sec": 888, "nanosec": 777}
        angle, distance = -4.7, .6
        c.send({"op": "publish", "topic": "/joint_states", "msg": {"header": {"stamp": stamp},
                "name": ["rotate", "slide", "fixed", "unknown"], "position": [angle, distance, 1.2, 42]}})
        entries = c.topic("/tf", lambda m: m["transforms"][0]["header"]["stamp"] == stamp)["transforms"]
        self.assertTrue(all(e["header"]["stamp"] == stamp for e in entries))
        # Independent Rodrigues rotation matrix for normalized general axis.
        axis = [v/math.sqrt(14) for v in [1,2,3]]
        x,y,z=axis
        skew=[[0,-z,y],[z,0,-x],[-y,x,0]]
        R=[[math.cos(angle)*(r==col)+(1-math.cos(angle))*axis[r]*axis[col]+math.sin(angle)*skew[r][col]
            for col in range(3)] for r in range(3)]
        A=reference_origin((.2,-.3,.4),(.7,-.8,.9))
        M=[[R[r][col] if r<3 and col<3 else float(r==col) for col in range(4)] for r in range(4)]
        def product(a,b):
            return [[sum(a[r][k]*b[k][col] for k in range(4)) for col in range(4)] for r in range(4)]
        B=reference_origin((.3,.4,-.2),(-.2,.6,.1))
        P=reference_origin((1.2,-.6,.3),(0,0,0))
        expected=product(product(product(A,M),B),P)
        world=c.topic("/xform_world", lambda m: m["transforms"][0]["header"]["stamp"]==stamp)
        tip=next(e for e in world["transforms"] if e["child_frame_id"]=="b")
        self.assertEqual({e["child_frame_id"] for e in world["transforms"]}, {"root","a","b","fixed"})
        for col in range(4):
            for r in range(4):
                self.assertAlmostEqual(tip["matrix"][4*col+r], expected[r][col], places=10)

    def test_idle_rate_late_subscribers_and_no_demo_services(self):
        c = self.client
        c.load((PROJECT/"examples/demo_arm.urdf").read_text())
        c.subscribe("/tf")
        c.subscribe("/xform_world")
        counts = {"/tf": 0, "/xform_world": 0}
        start=time.monotonic()
        while time.monotonic()-start < 1.1:
            message=c.until(lambda m: m.get("op")=="publish")
            counts[message["topic"]]+=1
            self.assertEqual(len(message["msg"]["transforms"]), 6 if message["topic"]=="/tf" else 7)
        self.assertTrue(all(n>=5 for n in counts.values()), counts)
        self.assertFalse(c.call("/fsm/get_logic", {})["result"])
        with WireClientContext() as late:
            start=time.monotonic()
            late.subscribe("/xform_world")
            self.assertEqual(len(late.topic("/xform_world")["transforms"]), 7)
            self.assertLess(time.monotonic()-start,.3)


class WireClientContext(WireClient):
    def __enter__(self):
        return self
    def __exit__(self,*args):
        self.close()


class DemoViewerTests(unittest.TestCase):
    def test_arm_runtime_starts_fsm_without_simulated_joint_publisher(self):
        with tempfile.TemporaryDirectory() as directory:
            runtime_port = available_port()
            previous = test_checkpoint.TEST_PORT
            test_checkpoint.TEST_PORT = runtime_port
            runtime = subprocess.Popen(
                [sys.executable, "src/main.py", "--arm", "--port", str(runtime_port),
                 "--fsm-dir", directory],
                cwd=PROJECT, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            )
            try:
                for _ in range(100):
                    try:
                        client = WireClient()
                        break
                    except OSError:
                        if runtime.poll() is not None:
                            raise RuntimeError(runtime.communicate())
                        time.sleep(.03)
                else:
                    self.fail("arm runtime did not start")
                try:
                    fsm = client.call("/fsm/list_saved", {})
                    self.assertTrue(fsm["result"], fsm)
                    simulated_servo = client.call("/joint_state_publisher/reset", {})
                    self.assertFalse(simulated_servo["result"], simulated_servo)
                    status = client.call("/runtime/status", {})
                    self.assertEqual(status["values"], {"mode": "arm", "driver_ready": False,
                                                        "driver": None})
                    logic = json.loads((PROJECT/"tests/fixtures/choreography.json").read_text())
                    refused = client.call("/fsm/update_logic", logic)
                    self.assertFalse(refused["result"])
                    self.assertIn("rx200_driver", refused["status"])
                    client.send({"op": "publish", "topic": "/rx200_driver/status",
                                 "msg": {"source": "trajectory", "torque_enabled": False}})
                    self.assertFalse(client.call("/runtime/status", {})["values"]["driver_ready"])
                    client.send({"op": "publish", "topic": "/rx200_driver/status",
                                 "msg": {"source": "trajectory", "torque_enabled": True}})
                    self.assertTrue(client.call("/runtime/status", {})["values"]["driver_ready"])
                    self.assertTrue(client.call("/fsm/update_logic", logic)["result"])
                    self.assertTrue(client.call("/fsm/set_running", {"data": False})["result"])
                finally:
                    client.close()
            finally:
                runtime.terminate()
                _, stderr = runtime.communicate(timeout=5)
                self.assertFalse(stderr, stderr.decode())
                test_checkpoint.TEST_PORT = previous

    def test_demo_and_external_viewer_end_to_end(self):
        with tempfile.TemporaryDirectory() as directory:
            runtime_port,http_port=available_port(),available_port()
            previous=test_checkpoint.TEST_PORT
            test_checkpoint.TEST_PORT=runtime_port
            runtime=subprocess.Popen([sys.executable,"src/main.py","--demo","--port",str(runtime_port),"--fsm-dir",directory],cwd=PROJECT,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
            viewer=subprocess.Popen([sys.executable,"src/viewer.py","--runtime-port",str(runtime_port),"--port",str(http_port)],cwd=PROJECT,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
            try:
                base="http://127.0.0.1:"+str(http_port)
                for _ in range(100):
                    try:
                        with urlopen(base, timeout=1) as response:
                            page = response.read()
                            self.assertIn(b"Robot choreography studio", page)
                            self.assertIn(b"RX200 rosbridge", page)
                        break
                    except OSError:
                        time.sleep(.03)
                else:
                    self.fail("viewer didn't start")
                def post(path,data):
                    request=Request(base+path,data=json.dumps(data).encode(),headers={"Content-Type":"application/json"})
                    with urlopen(request,timeout=5) as response:
                        return json.load(response)
                arm_state=post("/api/service",{"service":"/rx200/state","args":{}})
                self.assertFalse(arm_state["values"]["connected"])
                arm_command=post("/api/service",{"service":"/rx200/send_target",
                    "args":{"positions":dict.fromkeys(RX200_JOINTS,0.0)}})
                self.assertFalse(arm_command["result"])
                post("/api/robot",{"text":(PROJECT/"examples/demo_arm.urdf").read_text()})
                logic=json.loads((PROJECT/"tests/fixtures/choreography.json").read_text())
                logic["states"][0]["hold_seconds"]=0
                post("/api/service",{"service":"/fsm/update_logic","args":logic})
                deadline=time.monotonic()+8
                while time.monotonic()<deadline:
                    with urlopen(base+"/api/state",timeout=2) as response:
                        state=json.load(response)
                    if state.get("fsm",{}).get("current_state") == "raised" and state.get("model") and state.get("world"):
                        break
                    time.sleep(.1)
                else:
                    self.fail("demo didn't advance: "+str(state))
                self.assertEqual(len(state["world"]["transforms"]),7)
                self.assertEqual(state["model"]["visuals"]["base_link"]["kind"],"cylinder")
                post("/api/service",{"service":"/fsm/set_running","args":{"data":False}})
                post("/api/service",{"service":"/fsm/save_to_file","args":dict(logic,identifier="dance")})
                result=post("/api/service",{"service":"/fsm/list_saved","args":{}})
                self.assertEqual(result["values"]["identifiers"],["dance"])
                post("/api/publish",{"topic":"/joint_trajectory","msg":{"joint_names":["shoulder"],"points":[{"positions":[.5]}]}})
            finally:
                for process in (viewer,runtime):
                    process.terminate()
                    _,stderr=process.communicate(timeout=5)
                    self.assertFalse(stderr,stderr.decode())
                test_checkpoint.TEST_PORT=previous


if __name__ == "__main__":
    unittest.main()
