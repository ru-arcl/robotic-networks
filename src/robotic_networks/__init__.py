"""Target assignment in robotic networks (Yu, Chung and Voulgaris, IEEE TAC 2015)."""

from .assignment import optimal_assignment, optimal_cost
from .connectivity import all_targets_observed, components, is_connected, optimality_achievable
from .grid import cells_per_side_comm
from .hierarchical import hierarchical_assignment, quad_levels
from .instance import Instance, random_instance
from .plan import Plan
from .strategies import solve, strategy1, strategy2, strategy3, strategy4, strategy5

__all__ = [
    "Instance", "Plan", "random_instance", "optimal_assignment", "optimal_cost",
    "components", "is_connected", "all_targets_observed", "optimality_achievable",
    "cells_per_side_comm", "hierarchical_assignment", "quad_levels",
    "solve", "strategy1", "strategy2", "strategy3", "strategy4", "strategy5",
]

__version__ = "1.0.0"
