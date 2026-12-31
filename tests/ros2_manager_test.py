#!/usr/bin/env python3
#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#

import array
import asyncio
import contextlib
import importlib
import sys
import types
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import pytest
from example_interfaces import action as fib_action
from example_interfaces.action import Fibonacci
from example_interfaces.action._fibonacci import Fibonacci_GetResult
from example_interfaces.srv import AddTwoInts
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSPresetProfiles, QoSProfile, QoSReliabilityPolicy
from ros_helpers import wait_for
from std_msgs.msg import String

import server.ros2_manager as _rm
from server.ros2_manager import ROS2Manager

# Use patch.object, not dotted patch(): Python 3.12 resolves dotted targets via importlib.import_module.

_rm._load_type_support(Fibonacci)  # loads its C module before tests below mock import_module

ACTION_TYPE = "example_interfaces/action/Fibonacci"
ACTION_NAME = "/fibonacci"


@pytest.fixture
def mock_manager(monkeypatch):
    node = MagicMock()
    node.resolve_service_name = node.resolve_topic_name = lambda name: name
    monkeypatch.setattr(_rm, "ServiceNode", lambda: node)
    return ROS2Manager(), node


@contextlib.contextmanager
def _own_node(node):
    executor = MagicMock()
    node.resolve_service_name = lambda name: name
    with patch.object(_rm, "Node", return_value=node), patch.object(
        _rm, "SingleThreadedExecutor", return_value=executor
    ):
        yield executor


def _sub_node_and_clock(deliver):
    node = MagicMock()
    now = SimpleNamespace(
        nanoseconds=0,
        to_msg=lambda: SimpleNamespace(sec=now.nanoseconds // 1_000_000_000, nanosec=now.nanoseconds % 1_000_000_000),
    )
    node.get_clock.return_value = SimpleNamespace(now=lambda: now)
    callbacks = []
    node.create_subscription.side_effect = lambda _t, _topic, cb, _qos: callbacks.append(cb) or MagicMock()

    def spin_once(timeout_sec=0.1):
        if callbacks:
            callbacks.pop()(deliver())
        now.nanoseconds += 10_000_000_000

    return node, spin_once


@pytest.mark.parametrize(
    "raw, expected",
    [
        (
            [("/chatter", ["std_msgs/msg/String"]), ("/sensor", ["std_msgs/msg/Float32"])],
            [
                {"topic_name": "/chatter", "topic_type": "std_msgs/msg/String", "request_fields": {"data": "string"}},
                {"topic_name": "/sensor", "topic_type": "std_msgs/msg/Float32", "request_fields": {"data": "float"}},
            ],
        ),
        ([], []),
    ],
)
def test_list_topics(mock_manager, raw, expected):
    manager, node = mock_manager
    node.get_topic_names_and_types.return_value = raw
    assert manager.list_topics() == expected


@pytest.mark.parametrize(
    "raw, fields, expected",
    [
        (
            [("/add_two_ints", ["example_interfaces/srv/AddTwoInts"]), ("/reset_robot", ["my_msgs/srv/Reset"])],
            [{"a": "int64", "b": "int64"}, {"confirm": "bool"}],
            [
                {
                    "service_name": "/add_two_ints",
                    "service_type": "example_interfaces/srv/AddTwoInts",
                    "request_fields": {"a": "int64", "b": "int64"},
                },
                {
                    "service_name": "/reset_robot",
                    "service_type": "my_msgs/srv/Reset",
                    "request_fields": {"confirm": "bool"},
                },
            ],
        ),
        ([], [], []),
    ],
)
def test_list_services(mock_manager, raw, fields, expected):
    manager, node = mock_manager
    node.get_service_names_and_types.return_value = raw
    with patch.object(ROS2Manager, "get_request_fields", side_effect=fields):
        assert manager.list_services() == expected


def test_call_service_success_real_type(mock_manager):
    manager, node = mock_manager
    client = MagicMock()
    client.wait_for_service.return_value = True
    resp = AddTwoInts.Response(sum=8)
    client.call_async.return_value = MagicMock(result=MagicMock(return_value=resp))
    node.create_client.return_value = client

    with _own_node(node):
        result = manager.call_service("/add_two_ints", "example_interfaces/srv/AddTwoInts", {"a": 5, "b": 3})

    assert "result" in result
    client.wait_for_service.assert_called_once()
    client.call_async.assert_called_once()


class _SlotMsg:
    __slots__ = ["x", "y"]

    def __init__(self):
        self.x, self.y = 10, 20


class _WeirdMsg:
    def __str__(self):
        return "<weird>"


@pytest.mark.parametrize(
    "value, expected",
    [
        (_SlotMsg(), {"x": 10, "y": 20}),
        (SimpleNamespace(data=42), 42),
        (_WeirdMsg(), "<weird>"),
        (memoryview(array.array("d", [1.0, 2.0, 3.0])), [1.0, 2.0, 3.0]),
        (b"hello", [104, 101, 108, 108, 111]),
        (bytearray(b"test"), [116, 101, 115, 116]),
        (42, 42),
        (3.14, 3.14),
        ("hello", "hello"),
        (True, True),
        (None, None),
        ([1, 2, 3], [1, 2, 3]),
        ({"a": 1, "b": 2}, {"a": 1, "b": 2}),
    ],
)
def test_serialize_msg(mock_manager, value, expected):
    manager, _ = mock_manager
    assert manager.serialize_msg(value) == expected


@pytest.mark.parametrize(
    "topics, name, msg_type, fragment",
    [
        ([("/chatter", ["std_msgs/msg/String"])], "/not_here", "std_msgs/msg/String", "not found"),
        ([("/sensor", [])], "/sensor", None, "no associated message types"),
        ([("/sensor", ["invalid"])], "/sensor", None, "Invalid message type format"),
    ],
)
def test_subscribe_topic_errors(mock_manager, topics, name, msg_type, fragment):
    manager, node = mock_manager
    node.get_topic_names_and_types.return_value = topics
    assert fragment in manager.subscribe_topic(name, msg_type)["error"]


def test_subscribe_topic_import_fail(mock_manager):
    manager, node = mock_manager
    node.get_topic_names_and_types.return_value = [("/chatter", ["std_msgs/msg/String"])]
    with patch.object(_rm.importlib, "import_module", side_effect=ImportError("Boom")):
        assert "Failed to import" in manager.subscribe_topic("/chatter")["error"]


@patch.object(_rm, "get_service")
@patch.object(_rm, "get_message")
@patch.object(_rm, "deserialize_message")
def test_call_get_messages_service_any_success(mock_deserialize, mock_get_msg, mock_get_srv, mock_manager):
    manager, _ = mock_manager
    mock_service = MagicMock()
    mock_service.Request.return_value = MagicMock()
    mock_get_srv.return_value = mock_service
    mock_get_msg.side_effect = [MagicMock(), MagicMock()]
    mock_deserialize.return_value = SimpleNamespace(get_fields_and_field_types=lambda: {"temp": "float"}, temp=22.5)

    payload = b"\x01"
    fake_ts = SimpleNamespace(get_fields_and_field_types=lambda: {"sec": "int32"}, sec=12345)
    fake_response = SimpleNamespace(data=len(payload).to_bytes(4, "big") + payload, timestamps=[fake_ts])

    client = MagicMock()
    client.wait_for_service.return_value = True
    client.call_async.return_value = MagicMock(result=MagicMock(return_value=fake_response))
    call_node = MagicMock()
    call_node.create_client.return_value = client

    with _own_node(call_node):
        result = manager.call_get_messages_service_any(
            {"topic_name": "sensor_data", "message_type": "my_msgs/msg/SensorData", "number_of_msgs": 1}
        )

    assert result["messages"] == [{"temp": 22.5}]
    assert result["timestamps"][0]["sec"] == 12345


@pytest.mark.parametrize("msg_type", ["std_msgs/msg/String", "std_msgs/String"])
def test_publish_to_topic_string_no_type_mocks(mock_manager, msg_type):
    manager, node = mock_manager
    publisher = MagicMock()
    node.create_publisher.return_value = publisher

    result = asyncio.run(manager.publish_to_topic("/chatter", msg_type, {"data": "Hello"}))

    assert result["status"] == "published"
    node.create_publisher.assert_called_once()
    publisher.publish.assert_called_once()
    published_msg = publisher.publish.call_args[0][0]
    assert isinstance(published_msg, String) and published_msg.data == "Hello"


@pytest.mark.parametrize(
    "topic, msg_type, data, fragment",
    [
        ("", "std_msgs/msg/String", {"data": "Hello"}, "Invalid topic name. It must be a non-empty string."),
        ("/chatter", "invalidtype", {"data": "Hello"}, "Invalid message type. It must be a valid ROS2 message type string."),
        ("/chatter", "std_msgs/msg/String", "invalid_data", "Invalid data. It must be a dictionary."),
        ("/test", "fake_pkg/msg/FakeMsg", {"data": "test"}, "Failed to load"),
    ],
)
def test_publish_to_topic_validation_errors(mock_manager, topic, msg_type, data, fragment):
    manager, _ = mock_manager
    assert fragment in asyncio.run(manager.publish_to_topic(topic, msg_type, data))["error"]


def test_mavros_waypoint_push_int_to_float_no_type_mocks(mock_manager):
    from mavros_msgs.msg import Waypoint
    from mavros_msgs.srv import WaypointPush

    manager, node = mock_manager
    client = MagicMock()
    client.wait_for_service.return_value = True
    resp = WaypointPush.Response(success=True, wp_transfered=3)
    client.call_async.return_value = MagicMock(result=MagicMock(return_value=resp))
    node.create_client.return_value = client

    base = {"frame": 3, "autocontinue": True, "param1": 0, "param2": 0, "param3": 0, "param4": 0}
    fields = {
        "start_index": 0,
        "waypoints": [
            {**base, "command": 22, "is_current": True, "x_lat": 0, "y_long": 0, "z_alt": 7},
            {**base, "command": 16, "is_current": False, "x_lat": 52.43304071995481, "y_long": 20.72276917967427, "z_alt": 7},
            {**base, "command": 20, "is_current": False, "x_lat": 0, "y_long": 0, "z_alt": 0},
        ],
    }

    with _own_node(node):
        result = manager.call_service("/mavros/mission/push", "mavros_msgs/srv/WaypointPush", fields)

    assert "result" in result
    sent_req = client.call_async.call_args[0][0]
    assert isinstance(sent_req, WaypointPush.Request)
    assert isinstance(sent_req.start_index, int) and sent_req.start_index == 0
    assert len(sent_req.waypoints) == 3 and all(isinstance(w, Waypoint) for w in sent_req.waypoints)
    wp0, wp1 = sent_req.waypoints[0], sent_req.waypoints[1]
    assert all(isinstance(v, float) for v in (wp0.x_lat, wp0.y_long, wp0.z_alt, wp0.param1, wp1.z_alt))
    assert (wp0.x_lat, wp0.y_long, wp0.z_alt, wp0.param1, wp1.z_alt) == (0.0, 0.0, 7.0, 0.0, 7.0)


@pytest.mark.parametrize("accepted, status", [(False, "NOT_ACCEPTED"), (True, "ACCEPTED")])
@patch.object(_rm, "ActionClient")
@patch.object(_rm.importlib, "import_module", return_value=SimpleNamespace(Fibonacci=Fibonacci))
def test_send_action_goal_no_wait(mock_import, mock_action_client, mock_manager, accepted, status):
    manager, node = mock_manager
    client = MagicMock()
    client.wait_for_server.return_value = True
    mock_action_client.return_value = client

    goal_handle = SimpleNamespace(accepted=accepted, goal_id=SimpleNamespace(uuid=b"\x01" * 16))
    client.send_goal_async.return_value = MagicMock(result=MagicMock(return_value=goal_handle))

    with _own_node(node):
        resp = manager.send_action_goal(ACTION_NAME, ACTION_TYPE, {"order": 5}, wait_for_result=False)

    assert (resp["accepted"], resp["status"], resp["result"]) == (accepted, status, None)


@patch.object(_rm, "ActionClient")
@patch.object(_rm.importlib, "import_module", return_value=fib_action)
def test_send_action_goal_wait_for_result_succeeded(mock_import, mock_action_client, mock_manager):
    manager, node = mock_manager
    client = MagicMock()
    client.wait_for_server.return_value = True
    mock_action_client.return_value = client

    resp_msg = Fibonacci_GetResult.Response(status=4, result=Fibonacci.Result(sequence=[0, 1, 1, 2, 3, 5]))
    result_future = MagicMock(done=MagicMock(return_value=True), result=MagicMock(return_value=resp_msg))
    goal_handle = SimpleNamespace(
        accepted=True, goal_id=SimpleNamespace(uuid=b"\x03" * 16), get_result_async=lambda: result_future
    )
    client.send_goal_async.return_value = MagicMock(result=MagicMock(return_value=goal_handle))

    with _own_node(node):
        resp = manager.send_action_goal(ACTION_NAME, ACTION_TYPE, {"order": 5}, wait_for_result=True, timeout_sec=5.0)

    assert resp["accepted"] is True and resp["status"] == "SUCCEEDED"
    assert resp["result"]["sequence"][-1] == 5


@patch.object(_rm, "get_action_names_and_types")
@patch.object(ROS2Manager, "get_request_fields")
def test_list_actions_returns_actions_with_request_fields(mock_get_fields, mock_get_names, mock_manager):
    manager, _ = mock_manager
    mock_get_names.return_value = [
        ("/fibonacci", [ACTION_TYPE]),
        ("/navigate_to_pose", ["nav2_msgs/action/NavigateToPose"]),
    ]
    fields = {ACTION_TYPE: {"order": "int32"}, "nav2_msgs/action/NavigateToPose": {"pose": "geometry_msgs/PoseStamped"}}
    mock_get_fields.side_effect = lambda ros_type: fields.get(ros_type, {"error": "unknown type"})

    actions = manager.list_actions()["actions"]
    assert any(a["name"] == "/fibonacci" and a["request_fields"]["order"] == "int32" for a in actions)
    assert any(a["name"] == "/navigate_to_pose" and "pose" in a["request_fields"] for a in actions)


@patch.object(_rm, "message_to_ordereddict")
@patch.object(importlib, "import_module")
@patch.object(_rm, "GOAL_CANCEL_RET", new={0: "OK"})
def test_cancel_action_goal_cancel_all_success(mock_import_module, mock_msg_to_dict, mock_manager):
    manager, node = mock_manager
    sent_req = SimpleNamespace(
        goal_info=SimpleNamespace(goal_id=SimpleNamespace(uuid=b""), stamp=SimpleNamespace(sec=0, nanosec=0))
    )
    mock_import_module.return_value = SimpleNamespace(CancelGoal=SimpleNamespace(Request=MagicMock(return_value=sent_req)))
    mock_msg_to_dict.return_value = {
        "goals_canceling": [
            {"goal_id": {"uuid": [0x12, 0x34, 0x56, 0x78] + [0] * 12}, "stamp": {"sec": 111, "nanosec": 222}}
        ]
    }

    client = MagicMock()
    client.wait_for_service.return_value = True
    client.call_async.return_value = MagicMock(result=MagicMock(return_value=SimpleNamespace(return_code=0)))
    node.create_client.return_value = client

    with _own_node(node) as executor:
        result = manager.cancel_action_goal(
            node=node, action_name="/my_action", cancel_all=True, stamp_sec=111, stamp_nanosec=222, wait_timeout_sec=1.5
        )

    assert "error" not in result
    assert result["service"] == "/my_action/_action/cancel_goal"
    assert (result["return_code"], result["return_code_text"]) == (0, "OK")
    assert len(result["goals_canceling"]) == 1
    assert result["goals_canceling"][0]["goal_id"].startswith("12345678")
    assert result["goals_canceling"][0]["stamp"] == {"sec": 111, "nanosec": 222}
    assert list(sent_req.goal_info.goal_id.uuid) == [0] * 16
    client.wait_for_service.assert_called_once()
    client.call_async.assert_called_once()
    executor.spin_until_future_complete.assert_called_once()


@pytest.mark.parametrize("done, timeout", [(True, 2.5), (False, 0.1)], ids=["success", "timeout"])
@patch.object(_rm, "message_to_ordereddict", return_value={"sequence": [1, 1, 2, 3, 5]})
@patch.object(importlib, "import_module")
def test_action_request_result(mock_import_module, _mock_msg_to_dict, mock_manager, done, timeout):
    manager, call_node = mock_manager
    sent_req = SimpleNamespace(goal_id=SimpleNamespace(uuid=None))
    action_cls = SimpleNamespace(Impl=SimpleNamespace(GetResultService=SimpleNamespace(Request=lambda: sent_req)))
    mock_import_module.return_value = SimpleNamespace(Fibonacci=action_cls)

    client = MagicMock()
    client.wait_for_service.return_value = True
    fake_future = MagicMock(
        done=MagicMock(return_value=done),
        result=MagicMock(return_value=SimpleNamespace(status=4, result=MagicMock())),
    )
    client.call_async.return_value = fake_future
    call_node.create_client.return_value = client
    manager._hex_to_uuid_bytes = bytes.fromhex
    goal_id_hex = "0123456789abcdef0123456789abcdef"

    with _own_node(call_node) as executor:
        out = manager.action_request_result(ACTION_NAME, ACTION_TYPE, goal_id_hex, timeout_sec=timeout)

    assert "error" not in out and out["result_timeout_sec"] == timeout
    if done:
        assert out["service"] == "/fibonacci/_action/get_result"
        assert out["goal_id"] == goal_id_hex and out["waited"] is True
        assert isinstance(out["status_code"], int) and out["status"] is not None
        assert out["result"] == {"sequence": [1, 1, 2, 3, 5]}
        assert isinstance(sent_req.goal_id.uuid, (bytes, bytearray)) and len(sent_req.goal_id.uuid) == 16
    else:
        assert (out["status"], out["status_code"], out["result"]) == ("TIMEOUT", 0, None)
    client.wait_for_service.assert_called_once()
    client.call_async.assert_called_once()
    executor.spin_until_future_complete.assert_called_once()


@patch.object(_rm, "message_to_ordereddict", return_value={"partial_sequence": [1, 1, 2, 3]})
@patch.object(importlib, "import_module")
def test_action_subscribe_feedback_filters_and_collects(mock_import_module, _mock_msg_to_dict, mock_manager):
    manager, _ = mock_manager
    goal_id_hex = "00112233445566778899aabbccddeeff"
    mock_import_module.return_value = SimpleNamespace(
        Fibonacci=SimpleNamespace(Impl=SimpleNamespace(FeedbackMessage=object))
    )
    node, spin_once = _sub_node_and_clock(
        lambda: SimpleNamespace(goal_id=SimpleNamespace(uuid=list(bytes.fromhex(goal_id_hex))), feedback=MagicMock())
    )

    with _own_node(node) as executor:
        executor.spin_once.side_effect = spin_once
        out = manager.action_subscribe_feedback(
            ACTION_NAME, ACTION_TYPE, goal_id_hex=goal_id_hex, duration_sec=0.01, max_messages=10
        )

    assert "error" not in out
    assert out["topic"] == "/fibonacci/_action/feedback" and out["goal_id_filter"] == goal_id_hex
    assert len(out["messages"]) == 1
    item = out["messages"][0]
    assert item["goal_id"] == goal_id_hex and item["feedback"] == {"partial_sequence": [1, 1, 2, 3]}
    assert "sec" in item["recv_stamp"]
    node.create_subscription.assert_called_once()


def test_action_subscribe_status_collects_frames(mock_manager, monkeypatch):
    manager, _ = mock_manager
    uuid_hex = "deadbeefcafebabe0011223344556677"
    fake_msg_mod = types.ModuleType("action_msgs.msg")
    fake_msg_mod.GoalStatusArray = object
    monkeypatch.setitem(sys.modules, "action_msgs", types.ModuleType("action_msgs"))
    monkeypatch.setitem(sys.modules, "action_msgs.msg", fake_msg_mod)

    status = SimpleNamespace(
        goal_info=SimpleNamespace(
            goal_id=SimpleNamespace(uuid=list(bytes.fromhex(uuid_hex))), stamp=SimpleNamespace(sec=5, nanosec=6)
        ),
        status=2,
    )
    node, spin_once = _sub_node_and_clock(lambda: SimpleNamespace(status_list=[status]))

    with _own_node(node) as executor:
        executor.spin_once.side_effect = spin_once
        out = manager.action_subscribe_status(ACTION_NAME, duration_sec=0.01, max_messages=10)

    assert "error" not in out
    assert out["topic"] == "/fibonacci/_action/status"
    assert len(out["frames"]) == 1 and len(out["frames"][0]["statuses"]) == 1
    st = out["frames"][0]["statuses"][0]
    assert st["goal_id"] == uuid_hex and st["accept_stamp"] == {"sec": 5, "nanosec": 6}
    assert isinstance(st["status_code"], int) and st["status"] is not None
    node.create_subscription.assert_called_once()


def test_get_qos_for_publisher_topic_superset_real_subs(manager, peer):
    topic = "/qos_integration_test"
    for qos in (
        QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        ),
        QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=3,
        ),
    ):
        peer.node.create_subscription(String, topic, lambda _m: None, qos)
    wait_for(lambda: len(manager.node.get_subscriptions_info_by_topic(topic)) == 2, "both subs discovered")

    qos = manager.get_qos_for_publisher_topic(manager.node, topic)
    assert qos.reliability == QoSReliabilityPolicy.RELIABLE
    assert qos.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
    assert qos.history == QoSHistoryPolicy.KEEP_LAST
    if qos.depth != 0:
        assert qos.depth >= 10


def test_publish_to_topic_uses_selected_qos(mock_manager):
    manager, node = mock_manager
    chosen_qos = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=5,
    )
    node.create_publisher.return_value = MagicMock()
    manager.get_qos_for_publisher_topic = MagicMock(return_value=chosen_qos)

    result = asyncio.run(manager.publish_to_topic("/chatter", "std_msgs/msg/String", {"data": "hello"}))

    assert result["status"] == "published"
    msg_cls, topic, passed_qos = node.create_publisher.call_args.args
    assert msg_cls is String and topic == "/chatter"
    assert (passed_qos.reliability, passed_qos.durability, passed_qos.history, passed_qos.depth) == (
        QoSReliabilityPolicy.RELIABLE,
        QoSDurabilityPolicy.TRANSIENT_LOCAL,
        QoSHistoryPolicy.KEEP_LAST,
        5,
    )


@pytest.mark.parametrize(
    "raw, expected",
    [
        (
            {"std_msgs": ["msg/String", "msg/Int32"], "example_interfaces": ["srv/AddTwoInts"]},
            {"std_msgs/msg/String", "std_msgs/msg/Int32", "example_interfaces/srv/AddTwoInts"},
        ),
        ({}, set()),
    ],
)
def test_list_interfaces(mock_manager, raw, expected):
    manager, _ = mock_manager
    with patch.object(_rm, "get_interfaces", return_value=raw):
        result = manager.list_interfaces()
    assert set(result) == expected and len(result) == len(expected)


@pytest.mark.parametrize(
    "ros_type, expected_key, expected_val",
    [
        ("std_msgs/String", "data", "string"),
        ("std_msgs/msg/String", "data", "string"),
        ("example_interfaces/srv/AddTwoInts", "a", "int64"),
        ("invalid", "error", "Invalid type format"),
        ("fake_pkg/msg/FakeMsg", "error", "Failed to load"),
    ],
)
def test_get_request_fields(mock_manager, ros_type, expected_key, expected_val):
    manager, _ = mock_manager
    assert expected_val in manager.get_request_fields(ros_type)[expected_key]


def test_call_service_invalid_format(mock_manager):
    manager, _ = mock_manager
    assert "Invalid service type format" in manager.call_service("/test", "invalid_format", {})["error"]


@pytest.mark.parametrize(
    "available, fragment",
    [(False, "not available"), (True, "Service call failed")],
    ids=["timeout", "failed_result"],
)
def test_call_service_errors(mock_manager, available, fragment):
    manager, node = mock_manager
    client = MagicMock()
    client.wait_for_service.return_value = available
    client.call_async.return_value = MagicMock(result=MagicMock(return_value=None))
    node.create_client.return_value = client

    with _own_node(node):
        result = manager.call_service("/test_service", "example_interfaces/srv/AddTwoInts", {"a": 1, "b": 2})

    assert fragment in result["error"]


def test_publish_to_topic_publish_exception(mock_manager):
    manager, node = mock_manager
    publisher = MagicMock()
    publisher.publish.side_effect = Exception("Publish failed")
    node.create_publisher.return_value = publisher

    with patch.object(_rm.importlib, "import_module", return_value=SimpleNamespace(String=String)):
        result = asyncio.run(manager.publish_to_topic("/test", "std_msgs/msg/String", {"data": "test"}))

    assert "Failed to publish" in result["error"]


def test_get_qos_profile_for_topic(mock_manager):
    manager, node = mock_manager
    node.get_publishers_info_by_topic.return_value = []
    assert manager.get_qos_profile_for_topic(manager.node, "/test_topic") == QoSPresetProfiles.SYSTEM_DEFAULT.value

    pub_info = SimpleNamespace(qos_profile=SimpleNamespace(reliability=QoSReliabilityPolicy.RELIABLE, durability=MagicMock()))
    node.get_publishers_info_by_topic.return_value = [pub_info, pub_info]
    assert manager.get_qos_profile_for_topic(manager.node, "/test_topic").reliability == QoSReliabilityPolicy.RELIABLE


@pytest.mark.parametrize(
    "ok, side_effect, called",
    [(True, None, True), (False, None, False), (True, Exception("Shutdown error"), True)],
    ids=["success", "not_initialized", "exception"],
)
def test_shutdown(mock_manager, ok, side_effect, called):
    manager, _ = mock_manager
    with patch.object(_rm.rclpy, "ok", return_value=ok), patch.object(
        _rm.rclpy, "shutdown", side_effect=side_effect
    ) as mock_shutdown:
        manager.shutdown()
    assert mock_shutdown.called is called
