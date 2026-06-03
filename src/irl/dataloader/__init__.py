"""
Dataloader module for IRL training and inference.
Provides unified interface for scenario loading with environment creation and caching.
"""

from irl.dataloader.scenario_dataloader import ScenarioDataLoader
from irl.dataloader.scenario_dataset import ScenarioDataset, ScenarioItem

__all__ = ["ScenarioDataLoader", "ScenarioDataset", "ScenarioItem"]
