import copy
from typing import List, Optional, Tuple

from commonroad.common.util import Interval
from commonroad.planning.planning_problem import PlanningProblemSet
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.state import State
from commonroad.scenario.trajectory import Trajectory


def downsample_scenario(
    scenario: Scenario, planning_problems: PlanningProblemSet, new_dt: float
) -> Tuple[Scenario, PlanningProblemSet]:
    """Down samples a scenario to a new time delta (only works for scenarios with trajectory predictions)."""
    assert new_dt > 0, "New time delta must be positive"
    assert scenario.dt <= new_dt, "New time delta must be larger than the old one"
    assert new_dt % scenario.dt == 0, "New time delta must be a multiple of the old one"

    scenario_downsampled = copy.deepcopy(scenario)
    pps_downsampled = copy.deepcopy(planning_problems)

    step_width = int(round(new_dt / scenario.dt))

    if step_width == 1:
        return scenario_downsampled, pps_downsampled

    for planning_problem in planning_problems.planning_problem_dict.values():
        planning_problem.initial_state.time_step = planning_problem.initial_state.time_step // step_width
        planning_problem.goal.state_list = _downsample_state_list(planning_problem.goal.state_list, step_width)

    for obs in scenario_downsampled.dynamic_obstacles:
        if obs.initial_state.time_step % step_width != 0:
            # find minimum time step in prediction that is a multiple of step_width
            step = min(
                state.time_step
                for state in obs.prediction.trajectory.state_list
                if state.time_step % step_width == 0 and state.time_step >= obs.initial_state.time_step
            )
            obs.initial_state = obs.prediction.trajectory.state_at_time_step(step)
        obs.initial_state.time_step = obs.initial_state.time_step // step_width
        obs.prediction.trajectory = _downsample_trajectory(obs.prediction.trajectory, step_width)
        obs.history = _downsample_state_list(obs.history, step_width)
        # TODO: also downsample signal states if they are present

    # TODO: downsample traffic light cycles

    return scenario_downsampled, pps_downsampled


def _downsample_trajectory(trajectory: Trajectory, step_width: int) -> Optional[Trajectory]:
    """Down samples a trajectory with the given step width."""
    state_list = _downsample_state_list(trajectory.state_list, step_width)

    if not state_list:
        return None

    return Trajectory(state_list[0].time_step, state_list)


def _downsample_state_list(state_list: List[State], step_width: int) -> List[State]:
    """Down samples a list of states with the given step width."""
    state_list = [
        state
        for state in state_list
        if (isinstance(state.time_step, int) and state.time_step % step_width == 0)
        or (isinstance(state.time_step, Interval) and state.time_step.length >= step_width)
    ]
    for state in state_list:
        if isinstance(state.time_step, Interval):
            state.time_step = Interval(state.time_step.start // step_width, state.time_step.end // step_width)
        else:
            state.time_step = state.time_step // step_width
    return state_list
