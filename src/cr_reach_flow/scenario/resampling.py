import copy
import math
from typing import Tuple

from commonroad.common.util import Interval
from commonroad.planning.planning_problem import PlanningProblemSet
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.state import InitialState
from commonroad.scenario.trajectory import Trajectory


def resample_scenario(
    scenario: Scenario, planning_problems: PlanningProblemSet, new_dt: float
) -> Tuple[Scenario, PlanningProblemSet]:
    """Resamples a scenario to a new time step size (only works for scenarios with trajectory predictions)."""
    assert new_dt > 0, "New time step size must be positive"
    assert scenario.dt <= new_dt, "New time step size must be larger than the old one"
    assert math.isclose(new_dt % scenario.dt, 0, abs_tol=1e-12) or math.isclose(
        new_dt % scenario.dt, scenario.dt, abs_tol=1e-12
    ), "New time step size must be a multiple of the old one"

    scenario_downsampled = copy.deepcopy(scenario)
    pps_downsampled = copy.deepcopy(planning_problems)

    step_width = int(round(new_dt / scenario.dt))

    if step_width == 1:
        return scenario_downsampled, pps_downsampled

    for planning_problem in pps_downsampled.planning_problem_dict.values():
        planning_problem.initial_state.time_step = planning_problem.initial_state.time_step // step_width
        planning_problem.goal.state_list = _resample_state_list(planning_problem.goal.state_list, step_width)

    scenario_downsampled.dt = new_dt
    for obs in scenario_downsampled.dynamic_obstacles:
        if not obs.prediction:
            # print(f"Dynamic Obstacle {obs.obstacle_id} does not have a prediction. Continuing...")
            continue
        prediction_state_list = obs.prediction.trajectory.state_list
        # add acceleration to the statelist if not existent yet
        for state in prediction_state_list:
            val = getattr(state, "acceleration", None)
            # Checks both if the attribute exists AND if it has a value set (not None)
            # acceleration has to be set, as the World initializer requires it
            if val is None:
                state.add_attribute("acceleration")
                state.set_value("acceleration", 0.0)
        if not math.isclose(obs.initial_state.time_step % step_width, 0, abs_tol=1e-12):
            # find minimum time step in prediction that is a multiple of step_width
            candidates = [
                state.time_step
                for state in prediction_state_list
                if math.isclose(state.time_step % step_width, 0, abs_tol=1e-12)
                and state.time_step >= obs.initial_state.time_step
            ]
            if not candidates:
                # no aligned future state — remove obstacle and continue
                scenario_downsampled.dynamic_obstacles.remove(obs)
                continue

            step = min(candidates)

            initial_state = obs.prediction.trajectory.state_at_time_step(step)
            prediction_state_list.remove(initial_state)
            obs.initial_state = initial_state.convert_state_to_state(InitialState())

            obs.initial_signal_state = obs.signal_state_at_time_step(step)
            if obs.initial_signal_state:
                obs.signal_series.remove(obs.initial_signal_state)

            # Unset initial lanelet info
            obs.initial_center_lanelet_ids = None
            obs.initial_shape_lanelet_ids = None
        obs.initial_state.time_step //= step_width
        if obs.initial_signal_state:
            obs.initial_signal_state.time_step //= step_width
        resampled_prediction_state_list = _resample_state_list(prediction_state_list, step_width)
        if resampled_prediction_state_list:
            obs.prediction.trajectory = Trajectory(
                resampled_prediction_state_list[0].time_step, resampled_prediction_state_list
            )
        else:
            obs.prediction = None
        obs.history = _resample_state_list(obs.history, step_width)
        obs.signal_series = _resample_state_list(obs.signal_series, step_width)
        obs.signal_history = _resample_state_list(obs.signal_history, step_width)
        # unset meta information states
        # TODO: Implement once this is needed
        obs.initial_meta_information_state = None
        obs.meta_information_series = None

    for traffic_light in scenario_downsampled.lanelet_network.traffic_lights:
        traffic_light.traffic_light_cycle.time_offset //= step_width
        for cycle_element in traffic_light.traffic_light_cycle.cycle_elements:
            cycle_element.duration //= step_width

    return scenario_downsampled, pps_downsampled


def _resample_state_list(state_list: list, step_width: int) -> list:
    """Resamples a list of states with the given step width."""
    state_list = [
        state
        for state in state_list
        if (isinstance(state.time_step, int) and math.isclose(state.time_step % step_width, 0, abs_tol=1e-12))
        or (isinstance(state.time_step, Interval) and state.time_step.length >= step_width)
    ]
    for state in state_list:
        if isinstance(state.time_step, Interval):
            state.time_step = Interval(state.time_step.start // step_width, state.time_step.end // step_width)
        else:
            state.time_step //= step_width
    return state_list
