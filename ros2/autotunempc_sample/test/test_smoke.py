"""Offline checks. This file does not start a ROS graph."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from autotunempc_sample.mpc_node import (  # noqa: E402
    ACTUATOR_DELAY_STEPS,
    HEADING_INDEX,
    ND,
    NX,
    NU,
    FieldController,
    HOVER_COMMAND,
    HOVER_SAFE,
    MAX_FALLBACK_STEPS,
    PLANT_ID,
    u_max,
    u_min,
    _advance_delay,
    _push_delay,
    build_f_disc,
    command_after_watchdog,
    filter_twist,
    fallback_command,
    finite_command,
    recovery_command,
    safe_command,
    unwrap_reference,
    u_prev,
    x0,
    x_ref,
)


def test_heading_unwrap_takes_the_short_way():
    if HEADING_INDEX < 0:
        if NX < 3:
            return
        state = np.zeros(NX)
        reference = np.ones(NX)
        reference[2] = 4.0
        unwrapped = unwrap_reference(state, reference)
        assert abs(float(unwrapped[2]) - 4.0) < 1e-9
        return
    state = np.zeros(NX)
    reference = np.zeros(NX)
    state[HEADING_INDEX] = 3.0
    reference[HEADING_INDEX] = -3.0
    unwrapped = unwrap_reference(state, reference)
    expected = 3.0 + ((-3.0 - 3.0 + np.pi) % (2.0 * np.pi) - np.pi)
    assert abs(float(unwrapped[HEADING_INDEX]) - expected) < 1e-9


def test_watchdog_publishes_zero_when_odom_is_stale():
    live = np.ones(NU)
    idle = np.array(HOVER_COMMAND, dtype=float).reshape(NU) if HOVER_SAFE else np.zeros(NU)
    assert np.allclose(command_after_watchdog(1.0, None, 0.5, live), idle)
    assert np.allclose(command_after_watchdog(2.0, 1.0, 0.5, live), idle)
    fresh = command_after_watchdog(1.2, 1.0, 0.5, live)
    assert np.allclose(fresh, live)


def test_hover_safe_fallback_holds_thrust():
    if not HOVER_SAFE:
        return
    command = np.array(HOVER_COMMAND, dtype=float).reshape(NU)
    count = 0
    limit = max(0, int(MAX_FALLBACK_STEPS))
    stopped = False
    for _step in range(limit + 1):
        command, count, stopped = fallback_command(command, True, count, limit)
    assert stopped is True
    held = recovery_command(command, stopped)
    assert abs(float(held[0])) < 1e-9
    assert abs(float(held[1])) < 1e-9
    assert abs(float(held[2]) - float(HOVER_COMMAND[2])) < 1e-6
    assert float(held[2]) > 1.0


def test_infeasible_fallback_never_returns_nan():
    class _Infeasible:
        def step(self, state, reference, previous):
            return np.full(NU, np.nan), {"success": False, "status": "Infeasible_Problem_Detected"}

    class _Boom:
        def step(self, state, reference, previous):
            raise RuntimeError("ipopt")

    previous = np.full(NU, 0.2)
    held, info = safe_command(_Infeasible(), x0, x_ref, previous)
    assert info["fallback"] == "infeasible"
    assert np.allclose(held, previous)
    assert np.all(np.isfinite(held))
    held, info = safe_command(_Boom(), x0, x_ref, previous)
    assert info["fallback"] == "exception"
    assert np.all(np.isfinite(held))
    assert np.all(np.isfinite(finite_command([np.nan], previous)))


def test_consecutive_infeasible_steps_go_to_zero():
    class _Infeasible:
        def step(self, state, reference, previous):
            return np.full(NU, np.nan), {"success": False, "status": "Infeasible_Problem_Detected"}

    class _Recovered:
        def step(self, state, reference, previous):
            return np.full(NU, 0.1), {"success": True, "status": "Solve_Succeeded"}

    previous = np.full(NU, 0.25)
    count = 0
    limit = 2
    commands = []
    for _step in range(4):
        command, info = safe_command(_Infeasible(), x0, x_ref, previous)
        command, count, stopped = fallback_command(command, not info.get("success"), count, limit)
        commands.append(command.copy())
        previous = command
        if _step < limit:
            assert stopped is False
        else:
            assert stopped is True
    assert np.allclose(commands[0], 0.25)
    assert np.allclose(commands[1], 0.25)
    assert np.allclose(commands[2], 0.0)
    assert np.allclose(commands[3], 0.0)
    command, info = safe_command(_Recovered(), x0, x_ref, previous)
    command, count, stopped = fallback_command(command, not info.get("success"), count, limit)
    assert info.get("success") is True
    assert count == 0
    assert stopped is False
    assert np.allclose(command, 0.1)


def test_delay_buffer_rolls_nominal_commands_and_resets():
    controller = FieldController()
    assert len(controller._delay) == int(ACTUATOR_DELAY_STEPS)
    assert all(np.allclose(item, 0.0) for item in controller._delay)
    flow = build_f_disc()
    state = np.array(x0, dtype=float).reshape(NX)
    disturbance = np.zeros(ND)
    queue = [np.zeros(NU), np.array(u_prev, dtype=float).reshape(NU)]
    rolled, previous = _advance_delay(flow, state, disturbance, queue)
    assert rolled.shape == (NX,)
    assert np.allclose(previous, queue[-1])
    manual = np.array(state, copy=True)
    for command in list(queue):
        manual = np.asarray(flow(manual, command, disturbance), dtype=float).reshape(NX)
        if int(HEADING_INDEX) >= 0:
            manual[int(HEADING_INDEX)] = (float(manual[int(HEADING_INDEX)]) + np.pi) % (2.0 * np.pi) - np.pi
    assert np.allclose(rolled, manual)
    issued = np.ones(NU)
    _push_delay(queue, issued)
    assert len(queue) == 2
    assert np.allclose(queue[0], u_prev)
    assert np.allclose(queue[1], issued)
    controller._delay = [np.ones(NU), np.full(NU, 0.4)]
    controller.reset_delay()
    assert len(controller._delay) == 2
    assert all(np.allclose(item, 0.0) for item in controller._delay)


_SPATIAL = {"icr_skid_steer", "ackermann", "unicycle_kinematics", "marine_usv", "quadrotor_3d"}


def test_goal_pose_with_an_obstacle_plans_a_corridor():
    if PLANT_ID not in _SPATIAL:
        return
    from autotunempc_sample.planner_runtime import plan_between

    command, circles, corridors = plan_between()
    assert circles
    if PLANT_ID in {"icr_skid_steer", "ackermann", "marine_usv"}:
        assert len(circles) >= 2
    assert corridors
    assert command.shape == (NU,)
    assert np.all(np.isfinite(command))
    low = np.asarray(u_min, dtype=float).reshape(NU)
    high = np.asarray(u_max, dtype=float).reshape(NU)
    assert np.all(command >= low - 1.0e-6)
    assert np.all(command <= high + 1.0e-6)


def test_blocked_goal_uses_the_safe_stop():
    if PLANT_ID not in _SPATIAL:
        return
    from autotunempc_sample.planner_runtime import blocked_plan_stop

    stop = blocked_plan_stop()
    idle = np.array(HOVER_COMMAND, dtype=float).reshape(NU) if HOVER_SAFE else np.zeros(NU)
    assert np.allclose(stop, idle)
    assert np.all(np.isfinite(stop))


def test_sensor_fault_injection_holds_the_safe_stop_and_recovers():
    previous = None
    quiet = filter_twist(previous, [0.2, 0.0, 0.0])
    spiked = filter_twist(quiet, [40.0, 0.0, 0.0])
    assert np.allclose(spiked, quiet)
    smoothed = filter_twist(quiet, [0.4, 0.0, 0.0])
    assert float(smoothed[0]) > float(quiet[0])
    assert float(smoothed[0]) < 0.4
    live = np.array(u_prev, dtype=float).reshape(NU)
    idle = np.array(HOVER_COMMAND, dtype=float).reshape(NU) if HOVER_SAFE else np.zeros(NU)
    assert np.allclose(command_after_watchdog(1.0, 0.9, 0.15, live), live)
    assert np.allclose(command_after_watchdog(1.10, 1.0, 0.15, live), live)
    assert np.allclose(command_after_watchdog(1.30, 1.0, 0.15, live), idle)
    if PLANT_ID not in _SPATIAL:
        return
    from autotunempc_sample.exported_plant import PLANT
    from autotunempc_sample.planner.collision import Scene, footprint_for

    controller = FieldController()
    plant = PLANT(build_f_disc())
    state = np.array(x0, dtype=float).reshape(NX)
    command = np.array(u_prev, dtype=float).reshape(NU)
    trace = [state.copy()]
    rng = np.random.default_rng(11)
    seen = 0.0
    for step in range(12):
        noisy = state.copy()
        noisy[0] += float(rng.normal(0.0, 0.01))
        if NX > 1:
            noisy[1] += float(rng.normal(0.0, 0.01))
        now = step * float(plant.dt)
        if 5 <= step <= 8:
            command = command_after_watchdog(now, seen, 0.15, command)
        else:
            seen = now
            solved, info = safe_command(controller, noisy, x_ref, command)
            command = command if not info.get("success") else solved
        state = np.asarray(plant.step(state, command, np.zeros(ND)), dtype=float).reshape(NX)
        trace.append(state.copy())
    body = footprint_for(plant)
    obstacle = [{"x": 8.0, "y": 8.0, "radius": 0.2}]
    scene = Scene(obstacle, body.inflation_m, offsets_m=body.offsets_m)
    yaw = np.array([float(row[2]) if NX > 2 else 0.0 for row in trace])
    assert scene.min_clearance(np.vstack(trace)[:, :2], yaw) >= 0.0
    assert np.all(np.isfinite(np.vstack(trace)))


def test_offset_free_predictor_rolls_a_delay():
    from autotunempc_sample.exported_plant import PLANT
    from autotunempc_sample.mpc_node import build_f_disc
    from autotunempc_sample.offset_free import OffsetFreePredictor

    plant = PLANT(build_f_disc())
    tool = OffsetFreePredictor(plant, delay_steps=2, observe=True)
    state = np.zeros(NX)
    predicted, previous, bias = tool.correct(state)
    assert predicted.shape == (NX,)
    assert previous.shape == (NU,)
    assert bias.shape == (NX,)
    assert np.all(np.isfinite(predicted))
    assert np.all(np.isfinite(bias))


def test_costmap_keeps_only_lethal_cells():
    from autotunempc_sample.planner_runtime import disks_from_costmap

    data = [0, 50, 99, 100]
    disks = disks_from_costmap(data, 4, 1, 0.1, 0.0, 0.0, stride=1, limit=8)
    assert len(disks) == 1
    assert abs(disks[0]["x"] - 0.35) < 1e-9


def test_hooks_can_stop_the_command():
    from autotunempc_sample import hooks
    from autotunempc_sample.mpc_node import apply_safety_hook

    original = hooks.pre_command_safety_check

    def hold(command, state):
        return np.zeros_like(command)

    hooks.pre_command_safety_check = hold
    try:
        stopped = apply_safety_hook(np.ones(NU), np.zeros(NX))
    finally:
        hooks.pre_command_safety_check = original
    assert np.allclose(stopped, 0.0)


def test_stamped_velocity_fields_name_the_message():
    from autotunempc_sample.mpc_node import velocity_message_fields

    plain = velocity_message_fields(np.array([0.4, 0.1]), False, "base_link")
    stamped = velocity_message_fields(np.array([0.4, 0.1]), True, "base_link")
    assert plain["type"] == "Twist"
    assert stamped["type"] == "TwistStamped"
    assert stamped["frame_id"] == "base_link"
    assert abs(stamped["linear_x"] - 0.4) < 1e-9


def test_yaml_lists_nav2_frames_and_weights():
    text = (ROOT / "config" / "mpc_params.yaml").read_text(encoding="utf-8")
    for key in (
        "enable_stamped_cmd_vel:",
        "global_frame:",
        "odom_frame:",
        "base_frame:",
        "transform_tolerance:",
        "cmd_vel_topic:",
        "odom_timeout_s:",
        "replan_period_s:",
        "solver_backend:",
        "codegen:",
        "use_sim_time:",
        "Q:",
        "R:",
        "R_du:",
    ):
        assert key in text, key


def test_one_solve_step_is_finite():
    controller = FieldController()
    command, info = safe_command(controller, x0, x_ref, u_prev)
    assert command.shape == (NU,)
    assert np.all(np.isfinite(command))
    assert "fallback" not in info or info.get("success") is True
    again, _info = safe_command(controller, x0, x_ref, command)
    assert np.all(np.isfinite(again))


if __name__ == "__main__":
    test_heading_unwrap_takes_the_short_way()
    test_watchdog_publishes_zero_when_odom_is_stale()
    test_infeasible_fallback_never_returns_nan()
    test_consecutive_infeasible_steps_go_to_zero()
    test_delay_buffer_rolls_nominal_commands_and_resets()
    test_one_solve_step_is_finite()
    test_goal_pose_with_an_obstacle_plans_a_corridor()
    test_blocked_goal_uses_the_safe_stop()
    test_offset_free_predictor_rolls_a_delay()
    test_sensor_fault_injection_holds_the_safe_stop_and_recovers()
    test_costmap_keeps_only_lethal_cells()
    test_hooks_can_stop_the_command()
    test_stamped_velocity_fields_name_the_message()
    test_yaml_lists_nav2_frames_and_weights()
    print("smoke ok")
