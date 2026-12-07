import importlib
from pathlib import Path
import sys
from unittest.mock import Mock, call

import pytest
from pymavlink import mavutil


sys.path.insert(0, str(Path(__file__).parents[1] / "scripts" / "experimentMissions"))


def heartbeat(armed=False, system=1, component=1):
    msg = Mock()
    msg.base_mode = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
    msg.custom_mode = 19
    msg.get_srcSystem.return_value = system
    msg.get_srcComponent.return_value = component
    return msg


def setup_mission(monkeypatch, name):
    mission = importlib.import_module(name)
    connection = Mock(target_system=1, target_component=0)
    connection.wait_heartbeat.return_value = heartbeat()
    connection.mode_mapping.return_value = {"MANUAL": 19}
    connection.recv_match.side_effect = [heartbeat(), heartbeat(armed=True)]
    monkeypatch.setattr(mission.mavutil, "mavlink_connection", lambda _: connection)
    monkeypatch.setattr(mission.time, "sleep", lambda _: None)
    monkeypatch.setattr(sys, "argv", [name])
    return mission, connection


@pytest.mark.parametrize(
    ("name", "expected_phases"),
    [
        ("straightLine", [
            call("Forward segment 1", 5.0, x=600), call("Pause", 3.0),
            call("Forward segment 2", 5.0, x=600), call("Pause", 3.0),
            call("Forward segment 3", 5.0, x=600), call("Pause", 3.0),
        ]),
        ("lateralSideToSide", [
            call(f"Forward and {direction} {i}", 5.0, x=600, y=value)
            if direction in ("right", "left") else call("Forward only", 3.0, x=600)
            for i in range(1, 4)
            for direction, value in (("right", 400), ("forward", 0), ("left", -400), ("forward", 0))
        ]),
        ("verticalUpDown", [
            phase
            for i in range(1, 4)
            for phase in (
                call(f"Up {i}", 2.0, z=600), call("Pause", 3.0),
                call(f"Down {i}", 2.0, z=400), call("Pause", 3.0),
            )
        ]),
    ],
)
def test_mission_sequence_and_cleanup(monkeypatch, name, expected_phases):
    mission, connection = setup_mission(monkeypatch, name)
    phases = Mock()
    monkeypatch.setattr(mission, "run_phase", phases)

    mission.main()

    expected = [call("Initial neutral", 3.0), *expected_phases, call("Final neutral", 2.0)]
    assert [call(*args[1:], **kwargs) for args, kwargs in phases.call_args_list] == expected
    connection.arducopter_arm.assert_called_once()
    connection.arducopter_disarm.assert_called_once()
    connection.close.assert_called_once()


@pytest.mark.parametrize("name", ["straightLine", "lateralSideToSide", "verticalUpDown"])
def test_arming_failure_never_runs_mission(monkeypatch, name):
    mission, connection = setup_mission(monkeypatch, name)
    monkeypatch.setattr(mission, "wait_for_state", Mock(side_effect=[True, False]))
    phases = Mock()
    monkeypatch.setattr(mission, "run_phase", phases)

    with pytest.raises(RuntimeError, match="Arming was not confirmed"):
        mission.main()

    phases.assert_not_called()
    connection.mav.manual_control_send.assert_called_with(1, 0, 0, 500, 0, 0)
    connection.arducopter_disarm.assert_called_once()


@pytest.mark.parametrize("name", ["straightLine", "lateralSideToSide", "verticalUpDown"])
def test_interrupt_requests_neutral_and_disarm(monkeypatch, name):
    mission, connection = setup_mission(monkeypatch, name)
    monkeypatch.setattr(mission, "run_phase", Mock(side_effect=KeyboardInterrupt))

    with pytest.raises(KeyboardInterrupt):
        mission.main()

    connection.mav.manual_control_send.assert_called_with(1, 0, 0, 500, 0, 0)
    connection.arducopter_disarm.assert_called_once()


@pytest.mark.parametrize("name", ["straightLine", "lateralSideToSide", "verticalUpDown"])
def test_heartbeat_state_ignores_other_sources(name):
    mission = importlib.import_module(name)
    connection = Mock(target_system=1, target_component=0)
    connection.recv_match.side_effect = [
        heartbeat(armed=True, system=2),
        heartbeat(armed=True, component=42),
        heartbeat(armed=True),
    ]

    assert mission.wait_for_state(
        connection, 1, lambda msg: bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED), 5
    )
    assert connection.recv_match.call_count == 3
