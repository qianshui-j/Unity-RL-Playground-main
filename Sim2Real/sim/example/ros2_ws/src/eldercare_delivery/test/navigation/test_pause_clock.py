from eldercare_delivery.navigation.pause_clock import PauseClock
from eldercare_delivery.navigation.demo import NavigationSession, ElderCareNavigationDemo
from eldercare_delivery.navigation.executor import ElderCareNavigationExecutor
from types import SimpleNamespace


def test_navigation_deadline_excludes_repeated_pause_intervals():
    wall = [100.0]
    clock = PauseClock(lambda: wall[0])
    session = NavigationSession(10.0)
    session.begin(clock.now())
    wall[0] += 4.0
    clock.set_paused(True)
    wall[0] += 600.0
    clock.set_paused(True)
    assert clock.now() == 104.0
    assert not session.overdue(clock.now())
    clock.set_paused(False)
    wall[0] += 5.0
    assert not session.overdue(clock.now())
    wall[0] += 2.0
    assert session.overdue(clock.now())


def test_paused_navigation_tick_holds_without_entering_controllers():
    clock = PauseClock()
    clock.set_paused(True)
    commands = []
    node = SimpleNamespace(
        execution_clock=clock,
        publish_command=commands.append,
        update_path_following=lambda: (_ for _ in ()).throw(AssertionError()),
    )
    ElderCareNavigationExecutor.tick(node)
    assert commands == [(0.0, 0.0, 0.0)]
    # The demo must not declare a timeout during the same paused interval.
    ElderCareNavigationDemo.tick(SimpleNamespace(execution_clock=clock))


def test_cancel_wins_race_with_successful_planner_result():
    from action_msgs.msg import GoalStatus
    from eldercare_delivery.msg import NavigationStatus

    finished = []
    node = SimpleNamespace(
        accepted_goals={7: object()},
        cancel_requested={7},
        finish=lambda *args: finished.append(args),
    )
    future = SimpleNamespace(result=lambda: SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
    ElderCareNavigationExecutor.goal_result(node, 7, future)
    assert finished[0][0:2] == (7, NavigationStatus.CANCELED)
