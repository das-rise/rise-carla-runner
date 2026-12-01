"""Tests for offset-time spawning semantics (no CARLA server needed).

A vehicle with trajectory points in [t_first, t_last] and a simulation
window [T0, T1] (adjusted scene time, i.e. including --offset_time):

- is not spawned at all when the intervals do not overlap
  (trajectory ended before T0, or starts after T1);
- spawns at the latest trajectory point with time <= T0 that still has a
  successor (the vehicle must have a future to follow), or at the first
  point when the window opens before the trajectory;
- holds each trajectory point until the next one is due (teleport), and
  finishes when the simulation time passes the last point.

Reuses the fake world/actor harness from test_vehicle_spawn.

Run with pytest, or standalone:  python tests/test_offset_spawning.py
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
sys.path.insert(0, os.path.dirname(__file__))

from test_vehicle_spawn import _FakeActor, _FakeWorld  # noqa: E402

from rirun.kinetics.movement import (  # noqa: E402
    BehaviorMovement,
    PIDMovementTimestampAdvanced,
)
from rirun.kinetics.trajectory import Trajectory  # noqa: E402
from rirun.kinetics.vehicle_tools import Vehicle  # noqa: E402

# ---------------------------------------------------------------------------
# Extended fakes: record spawn transforms, velocities, and controls
# ---------------------------------------------------------------------------


class _FakeActorVel(_FakeActor):
    def __init__(self, bb_half_height: float = 0.9) -> None:
        super().__init__(bb_half_height)
        self.transforms = []
        self.velocity = None
        self.controls = []

    def set_transform(self, transform) -> None:
        self.transforms.append(transform)
        super().set_transform(transform)

    def set_target_velocity(self, vec) -> None:
        self.velocity = vec

    def apply_control(self, control) -> None:
        self.controls.append(control)


class _FakeWorldVel(_FakeWorld):
    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.spawn_transforms = []

    def try_spawn_actor(self, blueprint, transform):
        self.spawn_transforms.append(transform)
        if self._fail_below_z is not None and transform.location.z < self._fail_below_z:
            return None
        actor = _FakeActorVel(self._bb_half_height)
        self.spawned.append((blueprint, actor))
        return actor


def _make_vehicle(
    blueprint: str = "vehicle.tesla.model3",
    window=None,
    movement="teleport",
    name: str = "test_vehicle",
):
    world = _FakeWorldVel([blueprint])
    vehicle = Vehicle(
        world,
        _make_traj(100.0, 120.0, 10.0),
        name,
        movement=movement,
        blueprint=blueprint,
        simulation_window=window,
    )
    return world, vehicle


def _make_traj(t_start: float, t_end: float, dt: float, speed_kmh: float = 36.0):
    """Trajectory with one point per dt seconds; x = 10 m/s * t, y = 0."""
    points = []
    t = t_start
    while t <= t_end + 1e-9:
        points.append((t * 10.0, 0.0, t, 0.0, speed_kmh))
        t += dt
    return Trajectory(points)


# ---------------------------------------------------------------------------
# Inactivity: trajectory outside the simulation window
# ---------------------------------------------------------------------------


def test_inactive_when_window_starts_after_trajectory_end() -> None:
    # user case: points at 100/110/120, simulation starts at 130
    _, v = _make_vehicle(window=(130.0, 200.0))
    assert not v.is_active()
    v.step(130.0)
    v.step(200.0)
    assert not v.is_spawned()
    assert not v._destroyed  # skipped, not "failed"


def test_inactive_when_window_ends_before_trajectory_start() -> None:
    # user case: points at 100/110/120, simulation ends at 90
    _, v = _make_vehicle(window=(0.0, 90.0))
    assert not v.is_active()
    v.step(0.0)
    v.step(90.0)
    assert not v.is_spawned()


def test_active_when_window_starts_exactly_at_trajectory_end() -> None:
    # boundary: start == last point time -> still overlaps, spawns
    _, v = _make_vehicle(window=(120.0, 200.0))
    assert v.is_active()
    v.step(120.0)
    assert v.is_spawned()


def test_active_when_window_ends_exactly_at_trajectory_start() -> None:
    # boundary: end == first point time -> still overlaps
    _, v = _make_vehicle(window=(0.0, 100.0))
    assert v.is_active()


def test_inactive_step_is_noop() -> None:
    _, v = _make_vehicle(window=(130.0, 200.0))
    # no exception, no state change at any time
    for t in (130.0, 150.0, 1000.0):
        v.step(t)
    assert not v.is_spawned()
    assert not v._destroyed


# ---------------------------------------------------------------------------
# Initial point selection (P_init)
# ---------------------------------------------------------------------------


def test_window_before_trajectory_starts_at_first_point() -> None:
    _, v = _make_vehicle(window=(0.0, 200.0))
    assert v.is_active()
    assert v.get_current_trajectory_point().time == 100.0
    assert v.first_trajectory_point.transform.location.x == 1000.0


def test_window_mid_trajectory_starts_at_latest_past_point() -> None:
    _, v = _make_vehicle(window=(115.0, 200.0))
    assert v.is_active()
    assert v.get_current_trajectory_point().time == 110.0
    assert v.first_trajectory_point.transform.location.x == 1100.0


def test_window_starting_exactly_at_point_uses_that_point() -> None:
    # 110 has a successor (120), so it is a valid starting point
    _, v = _make_vehicle(window=(110.0, 200.0))
    assert v.is_active()
    assert v.get_current_trajectory_point().time == 110.0
    assert v.first_trajectory_point.transform.location.x == 1100.0


def test_window_starting_at_last_point_uses_predecessor() -> None:
    # user case: points at 100/110/120, simulation starts at 120 -> the
    # current point must be the 110 point (120 has no future to follow)
    _, v = _make_vehicle(window=(120.0, 200.0))
    assert v.is_active()
    assert v.get_current_trajectory_point().time == 110.0
    assert v.first_trajectory_point.transform.location.x == 1100.0


def test_no_window_starts_at_first_point() -> None:
    # legacy behavior, with the spawn location fixed to the first point
    # (previously the vehicle spawned at the second point)
    _, v = _make_vehicle()
    assert v.is_active()
    assert v.get_current_trajectory_point().time == 100.0
    assert v.first_trajectory_point.transform.location.x == 1000.0


def test_dense_trajectory_mid_window_selection() -> None:
    # 10 Hz points in [0, 5]: window start 2.6 -> latest point 2.5
    world = _FakeWorldVel(["vehicle.tesla.model3"])
    v = Vehicle(
        world,
        _make_traj(0.0, 5.0, 0.5),
        "dense",
        movement="teleport",
        blueprint="vehicle.tesla.model3",
        simulation_window=(2.6, 10.0),
    )
    assert v.get_current_trajectory_point().time == 2.5
    assert v.first_trajectory_point.transform.location.x == 25.0


def test_single_point_trajectory() -> None:
    # degenerate: one point, window overlaps -> active, starts (and ends) there
    world = _FakeWorldVel(["vehicle.tesla.model3"])
    v = Vehicle(
        world,
        Trajectory([(50.0, 0.0, 5.0, 0.0, 30.0)]),
        "single",
        movement="teleport",
        blueprint="vehicle.tesla.model3",
        simulation_window=(0.0, 10.0),
    )
    assert v.is_active()
    assert v.get_current_trajectory_point().time == 5.0


def test_single_point_trajectory_outside_window() -> None:
    world = _FakeWorldVel(["vehicle.tesla.model3"])
    v = Vehicle(
        world,
        Trajectory([(50.0, 0.0, 25.0, 0.0, 30.0)]),
        "single",
        movement="teleport",
        blueprint="vehicle.tesla.model3",
        simulation_window=(30.0, 40.0),
    )
    assert not v.is_active()


# ---------------------------------------------------------------------------
# Trajectory point accessors
# ---------------------------------------------------------------------------


def test_advance_trajectory_walks_points_and_stops_at_end() -> None:
    _, v = _make_vehicle()
    times = []
    while True:
        times.append(v.get_current_trajectory_point().time)
        if not v.has_next_trajectory_point():
            break
        v.advance_trajectory()
    assert times == [100.0, 110.0, 120.0]
    try:
        v.advance_trajectory()
        raise AssertionError("expected StopIteration at the end of the trajectory")
    except StopIteration:
        pass


def test_get_next_trajectory_point() -> None:
    _, v = _make_vehicle(window=(115.0, 200.0))
    assert v.get_next_trajectory_point().time == 120.0
    v.advance_trajectory()
    assert v.get_current_trajectory_point().time == 120.0
    assert v.get_next_trajectory_point() is None


# ---------------------------------------------------------------------------
# Spawn timing and position (teleport movement)
# ---------------------------------------------------------------------------


def test_spawn_position_is_initial_point() -> None:
    world, v = _make_vehicle(window=(115.0, 200.0))
    v.step(115.0)
    assert v.is_spawned()
    spawn_loc = world.spawn_transforms[0].location
    assert spawn_loc.x == 1100.0  # P_init (t=110), not the first point


def test_spawn_trigger_respects_first_point_time() -> None:
    # window opens before the trajectory: no spawn until t_first (minus
    # the temporal trigger of 0.01 s)
    _, v = _make_vehicle(window=(0.0, 200.0))
    v.step(99.9)
    assert not v.is_spawned()
    v.step(100.0)
    assert v.is_spawned()
    assert v._world.spawn_transforms[0].location.x == 1000.0


def test_spawn_immediate_when_window_starts_after_first_point() -> None:
    _, v = _make_vehicle(window=(115.0, 200.0))
    v.step(115.0)  # first step is at the window start -> spawns immediately
    assert v.is_spawned()


def test_teleport_holds_point_until_next_is_due() -> None:
    world, v = _make_vehicle(window=(115.0, 200.0))
    v.step(115.0)  # spawn at P(110)
    for t in (115.05, 119.9, 120.0):
        v.step(t)
        actor = world.spawned[0][1]
        # latest point with time <= t is the 110 point (120 only due at 120.01)
        assert actor.transforms[-1].location.x == 1100.0, f"t={t}"
    assert not v._destroyed


def test_teleport_destroys_after_last_point_time() -> None:
    world, v = _make_vehicle(window=(115.0, 200.0))
    v.step(115.0)
    v.step(120.0)
    assert not v._destroyed
    v.step(120.03)  # last point time + trigger passed -> trajectory done
    assert v._destroyed
    assert world.spawned[0][1].destroyed


def test_teleport_replay_follows_time_not_ticks() -> None:
    # 10 Hz trajectory replayed at 20 Hz: the old one-point-per-tick
    # behavior would have burned through the 11 points in ~0.5 s and
    # destroyed the vehicle; the replay must follow the trajectory's own
    # timeline instead.
    world = _FakeWorldVel(["vehicle.tesla.model3"])
    v = Vehicle(
        world,
        _make_traj(0.0, 5.0, 0.5),
        "dense",
        movement="teleport",
        blueprint="vehicle.tesla.model3",
        simulation_window=(0.0, 10.0),
    )
    t = 0.0
    while t <= 2.6:
        v.step(t)
        t += 0.05
    assert not v._destroyed, "vehicle must not have finished its 5 s trajectory"
    actor = world.spawned[0][1]
    # latest point with time <= 2.6 is t=2.5 -> x = 25
    assert actor.transforms[-1].location.x == 25.0
    # keep stepping to the end: destroyed shortly after the last point (5.0)
    t = 2.65
    while not v._destroyed and t <= 10.0:
        v.step(t)
        t += 0.05
    assert v._destroyed
    assert t < 6.0, f"vehicle should finish around t=5.0, finished at {t}"


def test_teleport_velocity_matches_point_speed() -> None:
    world, v = _make_vehicle(window=(115.0, 200.0))
    v.step(115.0)
    v.step(115.05)
    actor = world.spawned[0][1]
    # speed 36 km/h = 10 m/s, heading 0 -> (10, 0, 0)
    assert math.isclose(actor.velocity.x, 10.0)
    assert math.isclose(actor.velocity.y, 0.0)


# ---------------------------------------------------------------------------
# PID with timestamp-based advancement
# ---------------------------------------------------------------------------


class _FakeController:
    def __init__(self) -> None:
        self.targets = []

    def run_step(self, target_speed, waypoint):
        self.targets.append((target_speed, waypoint))
        return None


def _make_pid_ts_vehicle(window):
    world = _FakeWorldVel(["vehicle.tesla.model3"])
    mover = PIDMovementTimestampAdvanced()
    controller = _FakeController()
    mover.on_spawn = lambda vehicle: setattr(mover, "_controller", controller)
    v = Vehicle(
        world,
        _make_traj(100.0, 120.0, 10.0),
        "pid_ts",
        movement=mover,
        blueprint="vehicle.tesla.model3",
        simulation_window=window,
    )
    return world, v, controller


def test_pid_ts_spawn_kick_uses_initial_point_speed() -> None:
    world, v, _ = _make_pid_ts_vehicle(window=(115.0, 200.0))
    v.step(115.0)
    actor = world.spawned[0][1]
    assert math.isclose(actor.velocity.x, 10.0)  # 36 km/h at the 110 point


def test_pid_ts_targets_future_point_at_window_start() -> None:
    world, v, controller = _make_pid_ts_vehicle(window=(115.0, 200.0))
    v.step(115.0)  # spawn
    v.step(115.05)
    assert len(controller.targets) == 1
    speed, waypoint = controller.targets[0]
    assert waypoint.time == 120.0  # advanced past the due 110 point
    assert speed == 36.0


def test_pid_ts_finishes_at_last_point_time() -> None:
    world, v, controller = _make_pid_ts_vehicle(window=(115.0, 200.0))
    v.step(115.0)
    v.step(115.05)
    v.step(120.03)  # past the last point (120) + trigger
    assert v._destroyed
    assert world.spawned[0][1].destroyed


def test_pid_ts_inactive_window_never_spawns() -> None:
    world, v, controller = _make_pid_ts_vehicle(window=(130.0, 200.0))
    v.step(130.0)
    v.step(200.0)
    assert not v.is_spawned()
    assert controller.targets == []


# ---------------------------------------------------------------------------
# BehaviorMovement spawn trigger via the windowed Vehicle
# ---------------------------------------------------------------------------


def test_behavior_movement_spawns_at_initial_point_time() -> None:
    world = _FakeWorldVel(["vehicle.tesla.model3"])
    v = Vehicle(
        world,
        _make_traj(100.0, 120.0, 10.0),
        "behavior",
        movement=BehaviorMovement(client=object()),
        blueprint="vehicle.tesla.model3",
        simulation_window=(0.0, 200.0),
    )
    v.step(99.9)
    assert not v.is_spawned()
    v.step(100.0)
    assert v.is_spawned()
    assert world.spawn_transforms[0].location.x == 1000.0


def test_behavior_movement_inactive_outside_window() -> None:
    world = _FakeWorldVel(["vehicle.tesla.model3"])
    v = Vehicle(
        world,
        _make_traj(100.0, 120.0, 10.0),
        "behavior",
        movement=BehaviorMovement(client=object()),
        blueprint="vehicle.tesla.model3",
        simulation_window=(130.0, 200.0),
    )
    v.step(130.0)
    assert not v.is_spawned()
    assert world.spawn_transforms == []


# ---------------------------------------------------------------------------
# Trajectory validation
# ---------------------------------------------------------------------------


def test_trajectory_rejects_empty_route() -> None:
    try:
        Trajectory([])
        raise AssertionError("expected ValueError for an empty trajectory")
    except ValueError:
        pass


def test_trajectory_rejects_non_increasing_times() -> None:
    try:
        Trajectory([(0.0, 0.0, 1.0, 0.0, 10.0), (1.0, 0.0, 1.0, 0.0, 10.0)])
        raise AssertionError("expected ValueError for equal timestamps")
    except ValueError:
        pass
    try:
        Trajectory([(0.0, 0.0, 2.0, 0.0, 10.0), (1.0, 0.0, 1.0, 0.0, 10.0)])
        raise AssertionError("expected ValueError for decreasing timestamps")
    except ValueError:
        pass


if __name__ == "__main__":
    import traceback

    failures = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"PASS {name}")
            except Exception:
                failures += 1
                print(f"FAIL {name}")
                traceback.print_exc()
    print(f"\n{'all tests passed' if failures == 0 else f'{failures} test(s) failed'}")
    raise SystemExit(1 if failures else 0)
