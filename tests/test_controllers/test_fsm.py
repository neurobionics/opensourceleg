from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from opensourceleg.control import fsm
from opensourceleg.control.fsm import Event, State, StateMachine


def test_registration_and_initial_state():
    stance, swing = State("stance"), State("swing")
    machine = StateMachine([stance, swing], "stance")
    machine.add_states([State("stance")])
    assert machine.states == ["stance", "swing"]
    assert list(machine) == [stance, swing]
    assert machine.get_state_by_name("stance") is stance
    assert machine.get_state_by_name("missing") is None
    assert machine.initial_state is stance
    assert machine.current_state is None
    assert machine.add_transition(stance, State("unknown"), "invalid") is None


def test_initial_state_can_be_selected_later():
    machine = StateMachine()
    stance = machine.create_state("stance")
    with pytest.raises(ValueError, match="No initial state"):
        machine.start()
    machine.add_states([], initial_state_name="stance")
    with machine:
        assert machine.current_state is stance


def test_unknown_initial_state_preserves_previous_selection():
    stance = State("stance", stiffness=15)
    machine = StateMachine([stance], "stance")
    machine.add_states([], initial_state_name="unknown")
    assert machine.initial_state is stance
    swing = machine.create_state("swing", stiffness=4)
    machine.add_states([], initial_state_name="swing")
    with machine:
        assert machine.current_state is swing
        assert swing.stiffness < stance.stiffness


def test_empty_machine_has_no_next_state():
    with pytest.raises(StopIteration, match="No states"):
        next(StateMachine())


def test_minimum_dwell_time_and_reentry(monkeypatch):
    now = 10.0
    monkeypatch.setattr(fsm, "time", SimpleNamespace(monotonic=lambda: now))
    stance, swing = State("stance"), State("swing")
    stance.set_minimum_time_spent_in_state(0.5)
    machine = StateMachine([stance, swing], "stance")
    checks = []

    def unloaded(load):
        checks.append(load)
        return load == 0

    machine.add_transition(stance, swing, "toe_off", criteria=unloaded)
    machine.add_transition(swing, stance, "heel_strike")
    with machine:
        now = 10.25
        machine.update(load=0)
        assert not checks
        assert stance.current_time_in_state == 0.25
        now = 10.5
        machine.update(load=0)
        assert checks == [0]
        assert machine.current_state is swing
        assert stance.time_spent_in_state == 0.5
        now = 11.0
        machine.update()
        assert machine.current_state is stance
        assert stance.current_time_in_state == 0
        machine.update(load=0)
        assert checks == [0]


def test_action_receives_only_requested_inputs_before_callbacks():
    trace = Mock()
    stance, swing = State("stance"), State("swing")
    stance.add_exit_callback(trace.exit)
    swing.add_entry_callback(trace.enter)
    machine = StateMachine([stance, swing], "stance")
    transition = machine.add_transition(stance, swing, "toe_off")
    assert transition is not None
    assert transition.event == Event("toe_off")
    assert transition.source_state is stance
    assert transition.destination_state is swing
    transition.add_criteria(lambda load: load < 5)
    transition.add_action(lambda angle: trace.action(angle))
    with machine:
        machine.update(load=6, angle=3)
        assert machine.current_state is stance
        assert not trace.mock_calls
        machine.update(load=2, angle=7)
        assert trace.mock_calls == [call.action(7), call.exit(load=2, angle=7), call.enter(load=2, angle=7)]
        assert machine.current_state is swing
        machine.update()
        assert machine.current_state is swing


@pytest.mark.parametrize("first_matches", [True, False])
def test_first_matching_transition_wins(first_matches):
    stance, swing, idle = State("stance"), State("swing"), State("idle")
    machine = StateMachine([stance, swing, idle], "stance")
    machine.add_transition(stance, swing, "toe_off", criteria=lambda: first_matches)
    machine.add_transition(stance, idle, "rest")
    with machine:
        machine.update()
        assert machine.current_state is (swing if first_matches else idle)


def test_criteria_error_leaves_source_active(monkeypatch):
    warning = Mock()
    monkeypatch.setattr(fsm, "LOGGER", SimpleNamespace(warning=warning, debug=Mock()))
    stance, swing = State("stance"), State("swing")
    machine = StateMachine([stance, swing], "stance")
    machine.add_transition(stance, swing, "toe_off", criteria=lambda load: load < 5)
    with machine:
        machine.update()
        assert machine.current_state is stance
        warning.assert_called_once()
        assert "load" in warning.call_args.args[0]


def test_stop_disables_updates_and_restart_uses_initial_state():
    idle, active = State("idle"), State("active")
    on_exit = Mock()
    active.add_exit_callback(on_exit)
    machine = StateMachine([idle, active], "idle")
    machine.add_transition(idle, active, "enable")
    machine.start()
    machine.update()
    machine.stop(reason="done")
    assert machine.current_state is None
    for operation in (machine.update, machine.stop):
        with pytest.raises(ValueError, match="isn't active"):
            operation()
    with machine:
        assert machine.current_state is idle
    on_exit.assert_called_once_with(reason="done")


def test_action_failure_warns_and_still_enters_destination(monkeypatch):
    warning = Mock()
    monkeypatch.setattr(fsm, "LOGGER", SimpleNamespace(warning=warning))
    stance, swing = State("stance"), State("swing")
    machine = StateMachine([stance, swing], "stance")

    def record_event():
        raise RuntimeError("log unavailable")

    machine.add_transition(stance, swing, "toe_off", action=record_event)
    with machine:
        machine.update()
        assert machine.current_state is swing
        warning.assert_called_once()
        assert "log unavailable" in warning.call_args.args[0]


def test_context_cleanup_on_exception():
    on_exit = Mock()
    machine = StateMachine([State("idle", exit_callbacks=[on_exit])], "idle")
    with pytest.raises(RuntimeError, match="interrupted"), machine as running:
        assert running is machine
        raise RuntimeError("interrupted")
    assert machine.current_state is None
    del machine, running
    on_exit.assert_called_once_with()


def test_explicit_stop_inside_context_exits_once():
    on_exit = Mock()
    with StateMachine([State("idle", exit_callbacks=[on_exit])], "idle") as machine:
        machine.stop()
    del machine
    on_exit.assert_called_once_with()


def test_failed_exit_is_not_retried():
    on_exit = Mock(side_effect=RuntimeError("cleanup failed"))
    machine = StateMachine([State("idle", exit_callbacks=[on_exit])], "idle")
    machine.start()
    with pytest.raises(RuntimeError, match="cleanup failed"):
        machine.stop()
    assert machine.current_state is None
    on_exit.assert_called_once_with()
