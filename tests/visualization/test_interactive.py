from pathlib import Path
from typing import Tuple

import cr_reach_flow.cr_reach_flow_core as core
import crcpp
import pytest
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from commonroad_clcs.clcs import CurvilinearCoordinateSystem
from cr_reach_flow.types import ReachGraph
from cr_reach_flow.visualization.interactive import InteractiveVisualization


@pytest.fixture(params=(True, False), ids=("with_states", "without_states"))
def reach_graph(
    request: pytest.FixtureRequest, zam_merge_scenario: Tuple[Scenario, PlanningProblem, CurvilinearCoordinateSystem]
) -> ReachGraph:
    scenario, planning_problem, ccs = zam_merge_scenario
    init = core.initializers.base_set.CurvilinearUncertaintyInitializer(ccs, *([0.01] * 4))
    layers = [core.layers.propagation.PointMassPropagator(scenario.dt, core.layers.propagation.PointMassParameters())]
    if request.param:
        layers.append(
            core.layers.semantic.SemanticSplitter(
                core.model_checking.FiniteAutomaton(["true"]),
                crcpp.World(scenario),
                ccs,
                core.layers.semantic.SemanticSplitterParameters(),
            )
        )
    layer = core.layers.meta.Sequential(layers)
    rs = core.executors.DynamicReachExecutor(0, 4, init, layer)
    state = planning_problem.initial_state
    rs.initialize(
        state.time_step, state.position[0], state.position[1], state.velocity, state.acceleration, state.orientation
    )
    rs.compute()
    return rs.reach_graph


@pytest.fixture
def interactive_visualization(
    zam_merge_scenario: Tuple[Scenario, PlanningProblem, CurvilinearCoordinateSystem],
) -> InteractiveVisualization:
    scenario, planning_problem, ccs = zam_merge_scenario
    return InteractiveVisualization(scenario, planning_problem, ccs)


def test_interactive_visualization(
    project_dir: Path, interactive_visualization: InteractiveVisualization, reach_graph: ReachGraph
) -> None:
    output_path = project_dir / "output" / "test" / "interactive"
    interactive_visualization.draw_interactive_reach_graph(reach_graph, output_path=output_path, show=False)
    assert output_path.exists()
    assert (output_path / "reach_graph.html").exists()
    assert len(list((output_path / "img").glob("reach_node_*.svg"))) == reach_graph.num_nodes
