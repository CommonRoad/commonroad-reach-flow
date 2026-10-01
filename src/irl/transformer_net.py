import torch
import torch.nn as nn

import irl.utils.config as config


class PolylineLayer(nn.Module):
    """VectorNet polyline layer: g_enc (Linear+LN+ReLU) -> concat with maxpool(g_enc)."""

    def __init__(self, dim_in: int, dim_q: int):
        super().__init__()
        self.linear = nn.Linear(dim_in, dim_q // 2)
        self.norm = nn.LayerNorm(dim_q // 2)
        self.act = nn.ReLU()

    def forward(self, h, mask):
        g_enc = self.act(self.norm(self.linear(h)))  # (batch, seq_len, q/2)
        g_masked = g_enc.masked_fill(
            mask.unsqueeze(-1), float("-inf")
        )  # used only that padded states (where history is not given), don't influence the max pool
        g = g_masked.max(dim=1, keepdim=True).values  # (batch, 1, q/2)
        g = torch.where(
            torch.isinf(g), torch.zeros_like(g), g
        )  # this is for the case when the whole history is only padding, so max would be -inf which would propagate badly
        return torch.cat([g_enc, g.expand(-1, h.size(1), -1)], dim=-1)  # (batch, seq_len, q)


class PolylineEncoder(nn.Module):
    def __init__(self, dim_in: int, dim_q: int, num_layers: int = 3):
        super().__init__()
        layers = [PolylineLayer(dim_in, dim_q)]
        layers += [PolylineLayer(dim_q, dim_q) for _ in range(num_layers - 1)]
        self.layers = nn.ModuleList(layers)

    def forward(self, x, mask):
        for layer in self.layers:
            x = layer(x, mask)
        return x  # (batch, seq_len, dim_q) — constant width, no final projection needed


class RoadNetworkEncoder(nn.Module):
    """
    Encodes the static, per-scenario road network as a sequence of `sl` polyline
    tokens. Each polyline token is built from its flattened sampled-point
    coordinates (coord_dim = 2*sp) concatenated with its one-hot lane-marking
    encoding (marking_dim = dl).

    No longer does its own self-attention / CLS pooling — it returns raw
    per-polyline tokens + mask, and self-attention now happens once, jointly
    with the obstacle tokens, at the TransformerRewardNetwork level.
    """

    def __init__(self, coord_dim: int, marking_dim: int, dim_road: int):
        super().__init__()
        self.input_proj = nn.Linear(coord_dim + marking_dim, dim_road)
        self.polyline_encoder = PolylineEncoder(dim_in=dim_road, dim_q=dim_road, num_layers=3)

    def forward(self, coordinates, markings):
        """
        :param coordinates: (1, sl, coord_dim)
        :param markings:    (1, sl, marking_dim)
        :return: tokens (1, sl, dim_road), mask (1, sl)  True = ignore
        """
        # padded polylines are all-zero in BOTH coordinates and markings
        mask = torch.all(coordinates == 0, dim=-1) & torch.all(markings == 0, dim=-1)  # (1, sl)

        fused = torch.cat([coordinates, markings], dim=-1)  # (1, sl, coord_dim+marking_dim)
        tok = self.input_proj(fused)  # (1, sl, dim_road)
        tok = self.polyline_encoder(tok, mask)  # (1, sl, dim_road)

        return tok, mask


class FlatTrajectoryEncoder(nn.Module):
    """Flattens a fixed-length trajectory (plus per-step validity flag) into one vector."""

    def __init__(self, state_dim, dim_model, t_fixed=config.OTL):
        super().__init__()
        self.t_fixed = t_fixed
        self.proj = nn.Sequential(
            nn.Linear(t_fixed * (state_dim + 1), dim_model),
            nn.ReLU(),
            nn.Linear(dim_model, dim_model),
            nn.ReLU(),
        )

    def forward(self, traj, lengths):  # traj (N, t_fixed, D), lengths (N,)
        assert traj.shape[1] == self.t_fixed, f"expected {self.t_fixed} steps, got {traj.shape[1]}"
        valid = torch.arange(self.t_fixed, device=traj.device)[None] < lengths[:, None]  # (N, T)
        valid = valid.unsqueeze(-1).to(traj.dtype)  # (N, T, 1)
        x = torch.cat([traj * valid, valid], dim=-1)  # zero padded steps, append validity flag
        return self.proj(x.flatten(1))  # (N, dim_model)


class FlatTrajectoryEncoderMeanPool(nn.Module):
    """Flattens a fixed-length trajectory (plus per-step validity flag) into one vector,
    and concatenates it with a masked mean-pool of per-step features."""

    def __init__(self, state_dim, dim_model, t_fixed=config.OTL):
        super().__init__()
        self.t_fixed = t_fixed
        dim_flat = dim_model - dim_model // 2  # handles odd dim_model
        dim_pool = dim_model // 2
        self.proj = nn.Sequential(nn.Linear(t_fixed * (state_dim + 1), dim_flat), nn.ReLU())
        self.step_mlp = nn.Sequential(nn.Linear(state_dim + 1, dim_pool), nn.ReLU())

    def forward(self, traj, lengths):  # traj (N, t_fixed, D), lengths (N,)
        assert traj.shape[1] == self.t_fixed, f"expected {self.t_fixed} steps, got {traj.shape[1]}"
        valid = torch.arange(self.t_fixed, device=traj.device)[None] < lengths[:, None]  # (N, T)
        valid = valid.unsqueeze(-1).to(traj.dtype)  # (N, T, 1)
        x = torch.cat([traj * valid, valid], dim=-1)  # (N, T, D+1) zero padded steps, append validity flag

        flat = self.proj(x.flatten(1))  # (N, dim_flat)

        h = self.step_mlp(x) * valid  # (N, T, dim_pool), padded steps zeroed so they don't contribute
        mean = h.sum(dim=1) / valid.sum(dim=1).clamp(min=1.0)  # (N, dim_pool), clamp -> all-padding rows give 0

        return torch.cat([flat, mean], dim=-1)  # (N, dim_model)


class TrajectoryPolylineEncoder(nn.Module):
    def __init__(self, state_dim, dim_model, num_layers=2):
        super().__init__()
        self.enc = PolylineEncoder(2 * state_dim + 1, dim_model, num_layers)

    def forward(self, traj, lengths):  # traj (N, T, D)
        n, t, _ = traj.shape
        steps = torch.arange(t, device=traj.device)
        pad_mask = steps[None] >= lengths[:, None]  # True = padding
        delta = torch.diff(traj, dim=1, prepend=traj[:, :1])  # step-to-step motion
        time = (steps / max(t - 1, 1)).view(1, t, 1).expand(n, t, 1)  # normalized time index
        h = self.enc(torch.cat([traj, delta, time], dim=-1), pad_mask)  # (N, T, dim_model)
        h = h.masked_fill(pad_mask.unsqueeze(-1), float("-inf")).max(dim=1).values
        return torch.where(torch.isinf(h), torch.zeros_like(h), h)  # (N, dim_model)


class ObstacleEncoder(nn.Module):
    """
    Encodes up to `on` nearest dynamic obstacles as MULTIPLE tokens per
    obstacle -- one token per feature (type, shape, initial_state,
    trajectory) -- concatenated with the road tokens for the shared
    self-attention step at the TransformerRewardNetwork level, rather than
    fused into a single per-obstacle token via elementwise sum. This lets
    self-attention learn how to combine/weigh individual features itself.

    All four features are required per call (ablations showed no accuracy
    difference between using all features vs. dropping some, so the
    optional-feature plumbing was removed).

    Each feature-kind gets a learnable embedding added after projection, so
    self-attention can distinguish "this is a shape token" from "this is a
    trajectory token" by role, not just by its (otherwise indistinguishable)
    position in the same dim_model space -- the same purpose a segment/type
    embedding serves in BERT.
    """

    NUM_FEATURES = 4  # type, shape, initial_state, trajectory -- order fixed, matches feature_kind_embedding rows

    def __init__(self, type_dim: int, shape_dim: int, obstacle_state_dim: int, dim_model: int, traj_len=config.OTL):
        """
        :param type_dim: Width of the one-hot/multi-hot obstacle-class encoding.
        :param shape_dim: Width of the obstacle size vector (``[width, length]``).
        :param obstacle_state_dim: Width of a single obstacle kinematic state
            (also the per-timestep feature width of `trajectories`).
        :param dim_model: Shared output width every feature is projected into,
            matching TransformerRewardNetwork's dim_model.
        :param traj_len: Fixed length of the trajectories.
        """
        super().__init__()

        self.type_proj = nn.Sequential(nn.Linear(type_dim, dim_model), nn.ReLU())
        self.shape_proj = nn.Sequential(nn.Linear(shape_dim, dim_model), nn.ReLU())
        self.state_proj = nn.Sequential(nn.Linear(obstacle_state_dim, dim_model), nn.ReLU())
        # self.traj_proj = nn.Sequential(nn.Linear(obstacle_state_dim, dim_model), nn.ReLU())  # replaces traj_proj
        self.traj_enc = FlatTrajectoryEncoder(obstacle_state_dim, dim_model)  # replaces traj_proj
        # one learnable embedding per feature kind, broadcast-added after projection;
        # row order must match the torch.stack order below (type, shape, state, traj)
        # self.feature_kind_embedding = nn.Parameter(torch.randn(self.NUM_FEATURES, dim_model))

        self.token_norm = nn.LayerNorm(dim_model)

    @staticmethod
    def _masked_mean(trajectories, trajectory_lengths):
        """
        :param trajectories: (N, T, state_dim)
        :param trajectory_lengths: (N,) valid steps per row, 0 => no trajectory
        :return: (N, state_dim) mean over valid timesteps, zero row if length == 0
        """
        n, t, _ = trajectories.shape
        arange = torch.arange(t, device=trajectories.device).unsqueeze(0)  # (1, T)
        valid_mask = (arange < trajectory_lengths.unsqueeze(1)).to(trajectories.dtype)  # (N, T) 1=valid
        denom = valid_mask.sum(dim=1, keepdim=True).clamp(min=1.0)  # avoid div-by-zero for length==0
        pooled = (trajectories * valid_mask.unsqueeze(-1)).sum(dim=1) / denom
        return pooled

    def forward(self, initial_states, valid, types, shapes, trajectories, trajectory_lengths):
        """
        :param initial_states:     (batch, on, obstacle_state_dim)
        :param valid:               (batch, on) bool, True = real obstacle
        :param types:               (batch, on, type_dim)
        :param shapes:              (batch, on, shape_dim)  e.g. [width, length]
        :param trajectories:        (batch, on, T, obstacle_state_dim)
        :param trajectory_lengths:  (batch, on)
        :return: tokens (batch, on*NUM_FEATURES, dim_model), mask (batch, on*NUM_FEATURES)  True = ignore
        """
        batch, on = initial_states.shape[:2]

        type_tok = self.type_proj(types)
        shape_tok = self.shape_proj(shapes)
        state_tok = self.state_proj(initial_states)

        t, state_dim = trajectories.shape[2], trajectories.shape[3]
        # traj_flat = trajectories.reshape(batch * on, t, state_dim)
        # len_flat = trajectory_lengths.reshape(batch * on)
        # traj_pooled = self._masked_mean(traj_flat, len_flat).reshape(batch, on, state_dim)
        # traj_tok = self.traj_proj(traj_pooled)  # (batch, on, dim_model)

        traj_tok = self.traj_enc(
            trajectories.reshape(batch * on, t, state_dim),
            trajectory_lengths.reshape(batch * on),
        ).reshape(batch, on, -1)  # (batch, on, dim_model)

        # (batch, on, NUM_FEATURES, dim_model) -- stack order MUST match feature_kind_embedding rows
        feature_tokens = torch.stack([type_tok, shape_tok, state_tok, traj_tok], dim=2)
        # feature_tokens = feature_tokens + self.feature_kind_embedding.view(1, 1, self.NUM_FEATURES, -1)
        feature_tokens = self.token_norm(feature_tokens)
        tok = feature_tokens.reshape(batch, on * self.NUM_FEATURES, -1)

        mask = (~valid).unsqueeze(-1).expand(batch, on, self.NUM_FEATURES).reshape(batch, on * self.NUM_FEATURES)
        return tok, mask


class PlanningProblemEncoder(nn.Module):
    """
    Encodes the planning problem -- initial state, goal region, and reference
    path -- into tokens that join the combined environment sequence.

    Initial state and goal region are each a single fixed-size vector, so
    they're projected with a small MLP into one token each (mirroring how
    ObstacleEncoder projects an obstacle's initial_state/shape). The
    reference path is a variable-length polyline, so it's encoded with a
    PolylineEncoder into one token per sampled point (mirroring
    RoadNetworkEncoder), letting self-attention decide how much of the path
    shape matters rather than pooling it away up front.

    Expects the dict layout produced by `_extract_planning_problem_tensor`:
    initial_state, goal_position, reference_path, reference_path_mask.
    """

    # goal_position(2)
    GOAL_FEATURE_DIM = 2

    def __init__(self, initial_state_dim: int, dim_model: int):
        """
        :param initial_state_dim: width of the flattened initial_state vector
        :param dim_model: shared output width, matching TransformerRewardNetwork's dim_model
        """
        super().__init__()

        self.initial_state_proj = None
        if config.p_p_init_state:
            self.initial_state_proj = nn.Sequential(nn.Linear(initial_state_dim, dim_model), nn.ReLU())

        self.goal_proj = None
        if config.p_p_goal_region:
            self.goal_proj = nn.Sequential(nn.Linear(self.GOAL_FEATURE_DIM, dim_model), nn.ReLU())

        self.reference_path_encoder = None
        if config.p_p_reference_path:
            self.reference_path_encoder = PolylineEncoder(dim_in=2, dim_q=dim_model, num_layers=3)

        self.token_norm = nn.LayerNorm(dim_model)

    def forward(self, planning_problem: dict):
        """
        :param planning_problem: dict with keys "initial_state" (batch, initial_state_dim),
            "reference_path" (batch, rp_points, 2), "reference_path_mask" (batch, rp_points)
            bool True=valid, plus the goal_* fields listed above.
        :return: tokens (batch, n_tokens, dim_model), mask (batch, n_tokens)  True = ignore
        """
        batch = planning_problem["initial_state"].shape[0]
        device = planning_problem["initial_state"].device

        tokens = []
        masks = []

        if self.initial_state_proj is not None:
            init_tok = self.initial_state_proj(planning_problem["initial_state"]).unsqueeze(1)  # (batch, 1, dim_model)
            tokens.append(init_tok)
            masks.append(torch.zeros(batch, 1, dtype=torch.bool, device=device))

        if self.goal_proj is not None:
            goal_tok = self.goal_proj(planning_problem["goal_position"]).unsqueeze(1)  # (batch, 1, dim_model)
            tokens.append(goal_tok)
            masks.append(torch.zeros(batch, 1, dtype=torch.bool, device=device))

        if tokens:
            fixed_tokens = self.token_norm(torch.cat(tokens, dim=1))  # normalize only the fixed tokens, as before
            tokens = [fixed_tokens]

        if self.reference_path_encoder is not None:
            reference_path = planning_problem["reference_path"]  # (batch, rp_points, 2)
            rp_pad_mask = ~planning_problem["reference_path_mask"]  # True = pad, for PolylineEncoder
            rp_tokens = self.reference_path_encoder(reference_path, rp_pad_mask)  # (batch, rp_points, dim_model)
            tokens.append(rp_tokens)
            masks.append(rp_pad_mask)

        tokens = torch.cat(tokens, dim=1)  # (batch, n_tokens, dim_model)
        mask = torch.cat(masks, dim=1)  # (batch, n_tokens)

        return tokens, mask


class TransformerRewardNetwork(nn.Module):
    """
    Transformer-based reward network for MaxEnt Deep IRL.

    Without history: treats each state as a single token (seq_len=1).
    With history-augmented MDP: receives (n_states, seq_len, n_base_features)
    where seq_len = 1 + history_depth.  Self-attention operates across the
    sequence dimension, learning which historical context matters for reward.

    The final transformer encoder operates on a 2-token sequence:
    [current_state_token, history_token]. When no history is present, the
    history token is masked out via src_key_padding_mask.

    Environment context (road network + dynamic obstacles) is folded in via
    a single combined path: road tokens and obstacle tokens are concatenated
    into one "environment" sequence, self-attend to each other once, and the
    [current, history] tokens then cross-attend into that combined sequence
    once (gated residual) -- rather than two separate cross-attentions.
    """

    def __init__(
        self,
        num_features: int,
        dim_model: int = 64,
        dim_history: int = 32,
        num_heads: int = 4,
        num_layers: int = 2,
        dim_feedforward: int = 128,
        dropout: float = 0.1,
        use_positional_encoding: bool = True,
        max_history_len: int = 15,
        coord_dim: int | None = None,
        marking_dim: int | None = None,
        obstacle_type_dim: int | None = None,
        obstacle_shape_dim: int | None = None,
        obstacle_state_dim: int | None = None,
        planning_problem_initial_state_dim: int | None = None,
    ):
        """
        :param num_features: Per-token feature size (n_base_features, NOT multiplied by history depth)
        :param dim_model: Transformer hidden dimension (must be divisible by num_heads)
        :param dim_history: Multiheadattention dimenstion used for creating embedding of history states
        :param num_heads: Number of attention heads
        :param num_layers: Number of transformer encoder layers
        :param dim_feedforward: FFN hidden dimension
        :param dropout: Dropout rate
        :param use_positional_encoding: Learnable position embedding over history tokens
        :param max_history_len: Maximum history length
        TODO: add doc string for missing params
        """
        super().__init__()

        self.n_features = num_features
        self.d_model = dim_model
        dim_history = dim_model  # for now set history and model dimensions to the same
        self.d_history = dim_history
        self.n_heads = num_heads
        self.n_layers = num_layers
        self.d_feedforward = dim_feedforward
        self.dropout = dropout
        self.use_positional_encoding = use_positional_encoding

        self.polyline_encoder_history = PolylineEncoder(dim_in=num_features, dim_q=dim_history, num_layers=3)

        self.history_attention = nn.MultiheadAttention(
            embed_dim=dim_history,
            num_heads=1,
            dropout=dropout,
            batch_first=True,
        )

        self.history_norm = nn.LayerNorm(dim_history)

        self.history_cls = nn.Parameter(torch.randn(1, 1, dim_history))

        self.i = 0

        if use_positional_encoding:
            # use learnable Embedding as positional encoding
            self.pos_embedding = nn.Embedding(max_history_len, dim_history)

        # current state and history are projected into two SEPARATE tokens
        self.polyline_encoder_current = PolylineEncoder(dim_in=num_features, dim_q=dim_model, num_layers=3)

        self.coord_dim = coord_dim
        self.marking_dim = marking_dim
        self.road_encoder = None
        if coord_dim is not None and marking_dim is not None:
            self.road_encoder = RoadNetworkEncoder(coord_dim=coord_dim, marking_dim=marking_dim, dim_road=dim_model)

        self.obstacle_type_dim = obstacle_type_dim
        self.obstacle_shape_dim = obstacle_shape_dim
        self.obstacle_state_dim = obstacle_state_dim
        self.obstacle_encoder = None
        if obstacle_type_dim is not None and obstacle_shape_dim is not None and obstacle_state_dim is not None:
            self.obstacle_encoder = ObstacleEncoder(
                type_dim=obstacle_type_dim,
                shape_dim=obstacle_shape_dim,
                obstacle_state_dim=obstacle_state_dim,
                dim_model=dim_model,
            )

        self.planning_problem_initial_state_dim = planning_problem_initial_state_dim
        self.planning_problem_encoder = None
        if planning_problem_initial_state_dim is not None:
            self.planning_problem_encoder = PlanningProblemEncoder(
                initial_state_dim=planning_problem_initial_state_dim,
                dim_model=dim_model,
            )

        # Single combined environment path: road tokens + obstacle tokens self-attend
        # to each other once, then [current, history] cross-attends into them once.
        if (
            self.road_encoder is not None
            or self.obstacle_encoder is not None
            or self.planning_problem_encoder is not None
        ):
            self.env_cls = nn.Parameter(torch.randn(1, 1, dim_model))
            self.env_self_attention = nn.MultiheadAttention(
                embed_dim=dim_model, num_heads=self.n_heads, dropout=dropout, batch_first=True
            )
            self.env_self_norm = nn.LayerNorm(dim_model)

            self.env_cross_attention = nn.MultiheadAttention(
                embed_dim=dim_model, num_heads=self.n_heads, dropout=dropout, batch_first=True
            )
            self.env_cross_norm = nn.LayerNorm(dim_model)

        encoder_layer = nn.TransformerEncoderLayer(
            d_model=self.d_model,
            nhead=self.n_heads,
            dim_feedforward=self.d_feedforward,
            dropout=self.dropout,
            batch_first=True,
            norm_first=True,  # pre-LN: more stable for small/shallow models
        )
        self.transformer_encoder = nn.TransformerEncoder(encoder_layer, num_layers=self.n_layers)

        self.output_head = nn.Sequential(
            nn.Linear(self.d_model, self.d_feedforward // 2),
            nn.ReLU(),
            nn.Dropout(self.dropout),
            nn.Linear(self.d_feedforward // 2, 1),
        )

        self._init_weights()

    def _init_weights(self):
        for p in self.parameters():
            if p.dim() > 1:
                nn.init.xavier_uniform_(p)

    def forward(
        self,
        x: torch.Tensor,
        road_network: dict | None = None,
        obstacles: dict | None = None,
        planning_problem: dict | None = None,
    ) -> torch.Tensor:
        """
        :param x: One of:
               (n_features,)                1D — single state, no history
               (n_states, n_features)       2D — batch, no history
               (n_states, seq_len, n_f)     3D — batch with history (normal training path)

               For single-state history inference, callers must unsqueeze(0) first
               so the 2D ambiguity between (n_states, n_features) and (seq_len, n_features)
               is resolved by the caller, not guessed here.
        :param road_network: optional dict with "coordinates" (1, n_c, coord_dim) and
            "markings" (1, n_m, marking_dim). Shared across the whole batch, internally
            broadcast via .expand(). If None, or if the network wasn't built with
            coord_dim/marking_dim, the road branch is skipped entirely.
        :param obstacles: optional dict with "initial_states" (1, on, state_dim) and
            "valid" (1, on) required; "types", "shapes", "trajectories" +
            "trajectory_lengths" are each optional -- pass None (or omit the key)
            for any of them to skip that feature for this call. Shared across the
            whole batch, internally broadcast via .expand(). If None, the obstacle
            branch is skipped entirely.
        :param planning_problem: optional dict with "initial_state" (1, initial_state_dim),
            "reference_path" (1, rp_points, 2), "reference_path_mask" (1, rp_points), and
            the goal_* fields produced by `_extract_planning_problem_tensor`. Shared
            across the whole batch, internally broadcast via .expand(). If None, or if
            the network wasn't built with planning_problem_initial_state_dim, this
            branch is skipped entirely.
        Returns:
            (n_states, 1)  or  scalar tensor for single-sample input
        """
        single_sample = False
        if x.dim() == 1:
            # (n_features,) → (1, 1, n_features)
            x = x.unsqueeze(0).unsqueeze(0)
            single_sample = True
        elif x.dim() == 2:
            # (n_states, n_features) — no history: add seq_len=1 dimension
            x = x.unsqueeze(1)  # → (n_states, 1, n_features)
        # dim == 3: (n_states, seq_len, n_features) — already correct

        # split current state from the history
        current = x[:, 0]  # (batch, num_features)
        # even if there is no history included, this will not throw an error as pytorch slicing can handle this and will just return (batch_size, 0, num_features)
        history = x[:, 1:]  # (batch, history_len, num_features)

        batch_size = current.size(0)

        if history.size(1) == 0:
            # no history dimension present at all → history token is fully masked
            # out below, so we skip the projection entirely and just use zeros
            history_token = torch.zeros(batch_size, self.d_model, device=x.device)  # (batch, d_model)
            history_token_mask = torch.ones(batch_size, 1, dtype=torch.bool, device=x.device)  # True = ignore
        else:
            # create mask for attention layer to not pay attention to sentinel tokens in the history
            mask = torch.all(history == 0, dim=-1)  # (batch, k), True = pad
            history_tokens = self.polyline_encoder_history(history, mask)

            cls = self.history_cls.expand(batch_size, -1, -1)
            history_seq = torch.cat([cls, history_tokens], dim=1)
            # pad mask with a False column for CLS so shapes match
            cls_mask = torch.zeros(batch_size, 1, dtype=torch.bool, device=mask.device)
            full_mask = torch.cat([cls_mask, mask], dim=1)  # (batch, 1+history_len)
            if self.use_positional_encoding:
                history_len = history_seq.size(1) - 1  # exclude CLS
                positions = torch.arange(
                    history_len,
                    device=x.device,
                )
                history_seq[:, 1:] += self.pos_embedding(positions)
            # apply self-attention to the history
            attn_out, _ = self.history_attention(history_seq, history_seq, history_seq, key_padding_mask=full_mask)
            history_seq = self.history_norm(history_seq + attn_out)  # nn.LayerNorm(dim_history)
            history_token = history_seq[:, 0]  # (batch, dim_history)
            # per-sample: if a given sample's entire history is sentinel-padding,
            #  mask its history token out in the final encoder too
            history_token_mask = mask.all(dim=1, keepdim=True)  # (batch, 1), True = ignore

        # project current state into its own token via PE
        current_seq = current.unsqueeze(1)  # (batch, 1, num_features)
        current_mask = torch.zeros(batch_size, 1, dtype=torch.bool, device=x.device)  # nothing to mask
        current_token = self.polyline_encoder_current(current_seq, current_mask)  # (batch, 1, dim_model)
        current_token = current_token.squeeze(1)  # (batch, dim_model)

        tokens = torch.stack([current_token, history_token], dim=1)  # (batch, 2, d_model)

        # current token is never masked; history token is masked per the logic above
        current_token_mask = torch.zeros(batch_size, 1, dtype=torch.bool, device=x.device)
        src_key_padding_mask = torch.cat([current_token_mask, history_token_mask], dim=1)  # (batch, 2)

        # Encode the [current, history] sequence — self-attention now genuinely
        # decides whether/how much to pull from the history token, and ignores
        # it entirely (via the mask) when there is none.
        x = self.transformer_encoder(tokens, src_key_padding_mask=src_key_padding_mask)  # (batch, 2, d_model)

        # ---- combined environment path (road + obstacles + planning problem) ----
        env_tokens_list = []
        env_mask_list = []

        if self.road_encoder is not None and road_network is not None:
            road_tokens, road_mask = self.road_encoder(road_network["coordinates"], road_network["markings"])
            env_tokens_list.append(road_tokens.expand(batch_size, -1, -1))
            env_mask_list.append(road_mask.expand(batch_size, -1))

        if self.obstacle_encoder is not None and obstacles is not None:
            obstacle_tokens, obstacle_mask = self.obstacle_encoder(
                initial_states=obstacles["initial_states"],
                valid=obstacles["valid"],
                types=obstacles["types"],
                shapes=obstacles["shapes"],
                trajectories=obstacles["trajectories"],
                trajectory_lengths=obstacles["trajectory_lengths"],
            )
            env_tokens_list.append(obstacle_tokens.expand(batch_size, -1, -1))
            env_mask_list.append(obstacle_mask.expand(batch_size, -1))

        if self.planning_problem_encoder is not None and planning_problem is not None:
            pp_tokens, pp_mask = self.planning_problem_encoder(planning_problem)
            env_tokens_list.append(pp_tokens.expand(batch_size, -1, -1))
            env_mask_list.append(pp_mask.expand(batch_size, -1))

        if env_tokens_list:
            env_tokens = torch.cat(env_tokens_list, dim=1)  # (batch, n_env, d_model)
            env_mask = torch.cat(env_mask_list, dim=1)  # (batch, n_env)

            cls = self.env_cls.expand(batch_size, -1, -1)
            env_tokens = torch.cat([cls, env_tokens], dim=1)
            cls_mask = torch.zeros(batch_size, 1, dtype=torch.bool, device=env_mask.device)
            env_mask = torch.cat([cls_mask, env_mask], dim=1)

            # road+obstacle tokens self-attend to each other once
            self_out, _ = self.env_self_attention(env_tokens, env_tokens, env_tokens, key_padding_mask=env_mask)
            self_out = torch.nan_to_num(self_out, nan=0.0)  # guard rows where env_mask is entirely True
            env_tokens = self.env_self_norm(env_tokens + self_out)

            # [current, history] cross-attends into the combined environment once
            cross_out, _ = self.env_cross_attention(
                query=x, key=env_tokens, value=env_tokens, key_padding_mask=env_mask
            )
            cross_out = torch.nan_to_num(cross_out, nan=0.0)
            # x = self.env_cross_norm(x + self.env_gate * cross_out)
            x = self.env_cross_norm(x + cross_out)

        x = x[:, 0]  # (batch, d_model) — current-state representation
        reward = self.output_head(x)

        self.i += 1
        if single_sample:
            return reward.squeeze(0)
        return reward
