"""
History-augmented MDP wrapper for MaxEnt Deep IRL (Option A).

Expands the state space to s_hat = (s, h) where h is the previous state (or a
start sentinel at episode beginning). This keeps MEDIRL Markov while encoding
decision history in both dynamics and features.
"""

from __future__ import annotations

import typing

import torch

import irl.utils.config as config
from irl.environmets.base_mdp import BaseMDP
from irl.environmets.cr_mdp import ReachGraphMDP


class HistoryAugmentedMDP(BaseMDP):
    """
    Augmented state: (s, prev_1, prev_2, ..., prev_k)
    Feature vector:  [features(s) | features(prev_1) | ... | features(prev_k)]
    Sentinel value n_base_states fills history slots before the episode has
    enough steps to fill them (start of episode), giving zero features.
    """

    def __init__(self, base_mdp: ReachGraphMDP):
        assert config.HISTORY_AUGMENTED_DEPTH >= 1, "history_depth must be at least 1"
        self.base_mdp = base_mdp
        self.n_base_states = base_mdp.n_states
        self.n_base_features = base_mdp.n_features
        self._n_actions = base_mdp.n_actions
        self.history_depth = config.HISTORY_AUGMENTED_DEPTH
        self.sentinel = self.n_base_states  # index meaning "no state yet"

        self._build_augmented_structure()
        self._current_aug_state: int | None = None

        assert self.reward.shape == (self.n_states,)
        assert self.transition_probabilities.shape == (self.n_states, self.n_states, self.n_actions)

    @property
    def history_dim(self) -> int:
        return self.n_base_features * self.history_depth

    @property
    def n_states(self) -> int:
        return len(self._aug_keys)

    @property
    def n_actions(self) -> int:
        return self._n_actions

    @property
    def n_features(self) -> int:
        # Returns per-token feature size. The sequence dimension (seq_len)
        # is separate — the feature matrix is now 3D: (n_aug, seq_len, n_base_features).
        return self.n_base_features

    @property
    def seq_len(self) -> int:
        return 1 + self.history_depth

    @property
    def reward(self) -> torch.Tensor:
        return self._reward

    @property
    def transition_probabilities(self) -> torch.Tensor:
        return self._transition_probabilities

    @property
    def feature_matrix(self) -> torch.Tensor:
        return self._feature_matrix

    @property
    def initial_state_distribution(self) -> torch.distributions.Categorical:
        return self._initial_state_distribution

    @property
    def action_mask(self):
        return self._action_mask

    def get_base_state(self, aug_state: int) -> int:
        return self._aug_to_base[aug_state].item()

    def get_history(self, aug_state: int) -> tuple[int, ...]:
        """Returns (prev_1, prev_2, ..., prev_k) for this augmented state."""
        return self._aug_keys[aug_state][1:]

    def get_augmented_index(self, key: tuple[int, ...]) -> int:
        return self._key_to_index[key]

    def get_augmented_successor(self, aug_state: int, action: int) -> int:
        current_key = self._aug_keys[aug_state]
        base_state = current_key[0]
        base_next = torch.argmax(self.base_mdp.transition_probabilities[:, base_state, action]).item()
        # shift history: drop oldest, prepend current base_state
        new_key = (base_next, base_state) + current_key[1 : self.history_depth]
        return self._key_to_index[new_key]

    def reset(self, seed=None, options=None):
        _, info = self.base_mdp.reset(seed=seed, options=options)
        base_state = self.base_mdp.current_state
        start_key = (base_state,) + (self.sentinel,) * self.history_depth
        self._current_aug_state = self._key_to_index[start_key]
        return self._current_aug_state, info

    def step(self, action, deterministic=True, validate_action=True):
        current_key = self._aug_keys[self._current_aug_state]
        leaving_base_state = current_key[0]

        _, reward, terminated, truncated, info = self.base_mdp.step(
            action, deterministic=deterministic, validate_action=validate_action
        )

        arrived_base_state = self.base_mdp.current_state

        # If the action was masked, the base MDP's behaviour is undefined (argmax on
        # zero column returns 0 regardless of graph structure). Don't follow it.
        if self.base_mdp.action_mask[leaving_base_state, action] == 0:
            # Masked action was taken — base MDP stayed put due to zero transition column.
            # Keep the current augmented state unchanged to avoid a KeyError.
            # This mirrors the base MDP's accidental behaviour and only happens on
            # corrupt demonstrations that already trigger the action_mask warning.
            return self._current_aug_state, reward, terminated, truncated, info

        new_key = (arrived_base_state, leaving_base_state) + current_key[1 : self.history_depth]
        self._current_aug_state = self._key_to_index[new_key]
        return self._current_aug_state, reward, terminated, truncated, info

    def __getattr__(self, name: str):
        return getattr(self.base_mdp, name)

    def _make_start_key(self, base_state: int) -> tuple[int, ...]:
        return (base_state,) + (self.sentinel,) * self.history_depth

    def _shift_key(self, current_key: tuple[int, ...], base_next: int) -> tuple[int, ...]:
        """New key when transitioning: push current state into history, drop oldest."""
        return (base_next, current_key[0]) + current_key[1 : self.history_depth]

    def _is_terminal_selfloop(self, base_state: int, base_next: int, base_action_mask) -> bool:
        if base_next != base_state:
            return False
        # Only skip if it's the artefact: terminal states have exactly one valid action
        valid_actions = int(torch.as_tensor(base_action_mask[base_state]).sum().item())
        return valid_actions == 1

    def _build_augmented_structure(self) -> None:
        base_transitions = self.base_mdp.transition_probabilities
        base_action_mask = self.base_mdp.action_mask
        base_features = self.base_mdp.feature_matrix
        base_reward = self.base_mdp.reward
        init_probs = self.base_mdp.initial_state_distribution.probs

        key_to_index: dict[tuple[int, ...], int] = {}
        aug_keys: list[tuple[int, ...]] = []

        def register_key(key: tuple[int, ...]) -> int:
            if key not in key_to_index:
                key_to_index[key] = len(aug_keys)
                aug_keys.append(key)
            return key_to_index[key]

        queue: list[tuple[int, ...]] = []
        for base_state, prob in enumerate(init_probs):
            if prob <= 0:
                continue
            start_key = self._make_start_key(base_state)
            register_key(start_key)
            queue.append(start_key)

        visited = set(queue)

        while queue:
            current_key = queue.pop(0)
            base_state = current_key[0]
            for action in range(self._n_actions):
                if base_action_mask[base_state, action] == 0:
                    continue
                base_next = torch.argmax(base_transitions[:, base_state, action]).item()
                if self._is_terminal_selfloop(base_state, base_next, base_action_mask):
                    continue
                next_key = self._shift_key(current_key, base_next)
                if next_key not in visited:
                    visited.add(next_key)
                    register_key(next_key)
                    queue.append(next_key)

        n_aug = len(aug_keys)
        aug_to_base = torch.zeros(n_aug, dtype=torch.long)
        reward = torch.zeros(n_aug, dtype=base_reward.dtype)
        seq_len = self.seq_len
        feature_matrix = torch.zeros(n_aug, seq_len, self.n_base_features, dtype=base_features.dtype)
        action_mask = torch.zeros(n_aug, self._n_actions, dtype=torch.float32)
        transitions = torch.zeros(n_aug, n_aug, self._n_actions, dtype=base_transitions.dtype)

        for aug_idx, key in enumerate(aug_keys):
            base_state = key[0]
            history = key[1:]

            aug_to_base[aug_idx] = base_state
            reward[aug_idx] = base_reward[base_state]
            action_mask[aug_idx] = torch.as_tensor(base_action_mask[base_state], dtype=torch.float32)

            feature_matrix[aug_idx, 0] = base_features[base_state]  # token 0: current
            for depth_idx, prev_state in enumerate(history):
                if prev_state != self.sentinel:
                    feature_matrix[aug_idx, depth_idx + 1] = base_features[prev_state]
                # sentinel slots stay as zeros — the model sees a zero token for "no history yet"

            for action in range(self._n_actions):
                if base_action_mask[base_state, action] == 0:
                    continue
                base_next = torch.argmax(base_transitions[:, base_state, action]).item()
                if self._is_terminal_selfloop(base_state, base_next, base_action_mask):
                    continue
                next_key = self._shift_key(key, base_next)
                next_aug = key_to_index[next_key]
                # transition here is always 1.0, even if there are multiple valid actions in one state
                # this is because the base MDP does the decision for us (maps the probability to get into state s' when coming from s - P(s'|s))
                # but here, we already get the action from the base MDP and therefore, we will always have a deterministic next state - P(s'|s,a) = 1.0
                transitions[next_aug, aug_idx, action] = 1.0

        init_distribution = torch.zeros(n_aug, dtype=init_probs.dtype)
        for base_state, prob in enumerate(init_probs):
            if prob <= 0:
                continue
            init_distribution[key_to_index[self._make_start_key(base_state)]] = prob

        self._key_to_index = key_to_index
        self._aug_keys = aug_keys
        self._aug_to_base = aug_to_base
        self._reward = reward
        self._feature_matrix = feature_matrix
        self._action_mask = action_mask
        self._transition_probabilities = transitions
        self._initial_state_distribution = torch.distributions.Categorical(init_distribution)


def maybe_wrap_with_history(mdp: ReachGraphMDP) -> typing.Union[ReachGraphMDP, HistoryAugmentedMDP]:
    from irl.utils import config

    # Only apply history augmentation if scenario and history encoding is enabled
    if getattr(config, "USE_SCENARIO_AND_HISTORY_ENCODING", True) and getattr(
        config, "USE_HISTORY_AUGMENTED_MDP", False
    ):
        return HistoryAugmentedMDP(mdp)
    return mdp


def reward_input_dim(base_n_features=None) -> int:
    """Returns the per-token feature dimension for the reward network.
    With 3D feature matrices, seq_len is handled by the matrix shape
    — not by concatenation — so this is always just n_base_features.
    """
    base = base_n_features if base_n_features is not None else config.N_FEATURES
    return base


if __name__ == "__main__":
    import tempfile
    from pathlib import Path

    import pandas as pd

    from irl.utils import config

    demo_rows = [
        {
            "ConnComp_id": 0,
            "Successor": "[1, 2]",
            "Expert_trajectory": 1,
            "p_lon_max_bb": 1.0,
            "p_lon_min_bb": 0.0,
            "p_lat_max_bb": 1.0,
            "p_lat_min_bb": 0.0,
            "v_lon_max_bb": 1.0,
            "v_lon_min_bb": 0.0,
            "v_lat_max_bb": 1.0,
            "v_lat_min_bb": 0.0,
        },
        {
            "ConnComp_id": 1,
            "Successor": "[3]",
            "Expert_trajectory": 1,
            "p_lon_max_bb": 2.0,
            "p_lon_min_bb": 1.0,
            "p_lat_max_bb": 2.0,
            "p_lat_min_bb": 1.0,
            "v_lon_max_bb": 2.0,
            "v_lon_min_bb": 1.0,
            "v_lat_max_bb": 2.0,
            "v_lat_min_bb": 1.0,
        },
        {
            "ConnComp_id": 2,
            "Successor": "[3]",
            "Expert_trajectory": 0,
            "p_lon_max_bb": 3.0,
            "p_lon_min_bb": 2.0,
            "p_lat_max_bb": 3.0,
            "p_lat_min_bb": 2.0,
            "v_lon_max_bb": 3.0,
            "v_lon_min_bb": 2.0,
            "v_lat_max_bb": 3.0,
            "v_lat_min_bb": 2.0,
        },
        {
            "ConnComp_id": 3,
            "Successor": "[]",
            "Expert_trajectory": 1,
            "p_lon_max_bb": 4.0,
            "p_lon_min_bb": 3.0,
            "p_lat_max_bb": 4.0,
            "p_lat_min_bb": 3.0,
            "v_lon_max_bb": 4.0,
            "v_lon_min_bb": 3.0,
            "v_lat_max_bb": 4.0,
            "v_lat_min_bb": 3.0,
        },
    ]

    filename = "DEU_LocationBLower2-1_216801_T-16950_ConnCompGraph.parquet"

    with tempfile.TemporaryDirectory() as tmpdir:
        if not filename:
            parquet_path = Path(tmpdir) / "demo_chain_ConnCompGraph.parquet"
            pd.DataFrame(demo_rows).to_parquet(parquet_path, index=False)
        else:
            parquet_path = Path("../../..") / config.folder_path_DF_train / filename

        config.USE_HISTORY_AUGMENTED_MDP = True
        base_mdp = ReachGraphMDP(initial_state_distribution=0, parquet_filepath=str(parquet_path))
        aug_mdp = maybe_wrap_with_history(base_mdp)

        feature_names = base_mdp.training_features  # trigger n_features side-effect to populate this

        print(f"Base states:      {base_mdp.n_states}")
        print(f"Augmented states: {aug_mdp.n_states}")
        print(
            f"Feature dim:      {aug_mdp.n_features} = {base_mdp.n_features} (current) + {aug_mdp.history_dim} (prev state features)"
        )
        print()

        print("Augmented state structure:")
        for aug_idx, key in enumerate(aug_mdp._aug_keys):
            base_state = key[0]
            history = key[1:]
            history_label = ", ".join("start" if h == aug_mdp.sentinel else str(h) for h in history)
            feats = aug_mdp.feature_matrix[aug_idx]
            current = feats[: aug_mdp.n_base_features].tolist()
            print(
                f"  aug[{aug_idx}] = (s={base_state}, prev=[{history_label}])  features={[f'{v:.1f}' for v in feats.tolist()]}"
            )

        print()
        print(
            f"Feature layout: [{', '.join(f'cur_{f}' for f in feature_names)} | {', '.join(f'prev_{f}' for f in feature_names)}]"
        )
