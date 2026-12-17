# Copyright (C) 2026 ROS-Industrial Consortium Asia Pacific
# Advanced Remanufacturing and Technology Centre
# A*STAR Research Entities (Co. Registration No. 199702110H)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import uuid
from typing import List

from res_map.grid.grid_utils import GridMap
from res_mapf_planning.mapf_solve.models.models import SolverPlan
from res_mapf_planning.mapf_solve.solvers.cbs_adapter import CBSAdapter
from res_mapf_planning.planning.mapf_coordinator import MAPFCoordinator
from res_mapf_planning.planning.multi_agent_context import MultiAgentContext
from res_mapf_planning.traffic_dependencies.models.plan_id import PlanId
from res_plan_server.models.task import Task


def nodes(plan: SolverPlan) -> List[str]:
    return [plan.steps[0].step_from.node] + [step.step_to.node for step in plan.steps]


def test_agent_that_completed_its_task_is_planned_around() -> None:
    #   +---+---+---+
    # 2 |   |   |   |
    #   +---+---+---+
    # 1 | B | A | b |
    #   +---+---+---+
    # 0 |   |   |   |
    #   +---+---+---+
    #     0   1   2
    # A has completed a task at c1_1 and stays there; B is sent to c2_1.
    grid_map = GridMap(
        grid_nodes={f"c{x}_{y}": (x, y) for x in range(3) for y in range(3)},
        dimension=[3, 3],
    )
    context = MultiAgentContext()
    context.initialise_agent("A", "c2_1")
    context.initialise_agent("B", "c0_1")
    plan_id = PlanId(uuid.uuid4(), 1)
    context.on_solve_success({}, [Task("t1", "A", "c1_1")], {"A": plan_id})
    context.on_completed("A", plan_id)
    coordinator = MAPFCoordinator(context, CBSAdapter(grid_map))

    (plan,) = coordinator.solve(
        new_tasks=[Task("t2", "B", "c2_1")],
        committed_locations={},
        stationary_agents={"A"},
        obstacles=[],
    )

    assert plan.agent_name == "B"
    assert nodes(plan)[-1] == "c2_1"
    assert "c1_1" not in nodes(plan)
