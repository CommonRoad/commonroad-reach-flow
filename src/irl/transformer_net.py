import torch
import torch.nn as nn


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
    encoding (marking_dim = dl), i.e. coordinates[i] and markings[i] describe
    the SAME polyline and must be fused per-token, not treated as separate
    sequences.

    Padded/empty polylines (sl reached without enough real lanelets) have both
    coordinates and markings all-zero, so they're masked out via `mask` before
    the maxpool/self-attention, matching how the history branch masks sentinel
    padding.
    """

    def __init__(self, coord_dim: int, marking_dim: int, dim_road: int, dropout: float = 0.1):
        super().__init__()
        self.input_proj = nn.Linear(coord_dim + marking_dim, dim_road)

        self.polyline_encoder = PolylineEncoder(dim_in=dim_road, dim_q=dim_road, num_layers=3)

        self.self_attention = nn.MultiheadAttention(embed_dim=dim_road, num_heads=1, dropout=dropout, batch_first=True)
        self.norm = nn.LayerNorm(dim_road)
        self.cls = nn.Parameter(torch.randn(1, 1, dim_road))

    def forward(self, coordinates, markings):
        """
        :param coordinates: (1, sl, coord_dim)
        :param markings:    (1, sl, marking_dim)
        :return: tokens (1, 1 + sl, dim_road), key_padding_mask (1, 1 + sl), True = ignore
        """
        batch = coordinates.size(0)

        # padded polylines are all-zero in BOTH coordinates and markings
        mask = torch.all(coordinates == 0, dim=-1) & torch.all(markings == 0, dim=-1)  # (1, sl)

        fused = torch.cat([coordinates, markings], dim=-1)  # (1, sl, coord_dim+marking_dim)
        tok = self.input_proj(fused)  # (1, sl, dim_road)

        tok = self.polyline_encoder(tok, mask)  # (1, sl, dim_road) — per-polyline + maxpool context

        cls = self.cls.expand(batch, -1, -1)
        seq = torch.cat([cls, tok], dim=1)
        cls_mask = torch.zeros(batch, 1, dtype=torch.bool, device=mask.device)
        full_mask = torch.cat([cls_mask, mask], dim=1)  # (1, 1+sl)

        attn_out, _ = self.self_attention(seq, seq, seq, key_padding_mask=full_mask)
        seq = self.norm(seq + attn_out)

        return seq, full_mask


class ObstacleTrajectoryEncoder(nn.Module):
    """
    Collapses each obstacle's variable-length future trajectory (T timesteps,
    T differing per obstacle within the padded (on, T, state_dim) tensor) into
    a single fixed-size vector, via the same masked-maxpool trick used for the
    history branch: a masked PolylineEncoder over the time axis, then a masked
    max over time.

    Padding timesteps (t >= trajectory_lengths[i]) are excluded from the
    maxpool. Note this is a *within-trajectory* (time-axis) mask -- it is
    distinct from the *per-obstacle-slot* validity mask used in ObstacleEncoder
    (an obstacle can be a real, valid obstacle with a short or empty
    trajectory; the two concerns don't imply each other).
    """

    def __init__(self, state_dim: int, dim_out: int, num_layers: int = 2):
        super().__init__()
        self.polyline_encoder = PolylineEncoder(dim_in=state_dim, dim_q=dim_out, num_layers=num_layers)

    def forward(self, trajectories, trajectory_lengths):
        """
        :param trajectories: (N, T, state_dim) -- N = batch * on, flattened
        :param trajectory_lengths: (N,) actual valid length per obstacle (0 => no predicted trajectory)
        :return: (N, dim_out)
        """
        n, t, _ = trajectories.shape
        arange = torch.arange(t, device=trajectories.device).unsqueeze(0)  # (1, T)
        time_mask = arange >= trajectory_lengths.unsqueeze(1)  # (N, T)  True = pad timestep

        tok = self.polyline_encoder(trajectories, time_mask)  # (N, T, dim_out)
        tok = tok.masked_fill(time_mask.unsqueeze(-1), float("-inf"))
        pooled = tok.max(dim=1).values
        # rows where trajectory_length == 0 (whole thing is padding) -> -inf -> 0.
        # This correctly produces a zero trajectory-embedding for a *valid* obstacle
        # that simply has no prediction; ObstacleEncoder's slot mask (from `valid`)
        # is what decides whether the obstacle itself is attended to at all.
        pooled = torch.where(torch.isinf(pooled), torch.zeros_like(pooled), pooled)
        return pooled


class ObstacleEncoder(nn.Module):
    """
    Encodes up to `on` nearest dynamic obstacles into `on` tokens (analogous to
    RoadNetworkEncoder's `sl` polyline tokens), so the reward transformer can
    cross-attend into "what's happening around the ego vehicle" the same way
    it cross-attends into the road network.

    Each obstacle token fuses four heterogeneous per-obstacle features into
    ONE vector before self-attention across obstacles (they describe the SAME
    obstacle, not separate obstacles/timesteps):
      - type            (type_dim,)                one-hot/multi-hot class
      - shape           (shape_points, 2)           flattened polygon samples
      - initial_state   (obstacle_state_dim,)       state at t=0
      - trajectory      (T, obstacle_state_dim)     variable-length future,
                         collapsed to (dim_model,) by ObstacleTrajectoryEncoder

    Which of the `on` slots are real obstacles (vs. unused padding, when fewer
    than `on` obstacles were present in the scene) is read directly from the
    explicit `valid` tensor produced during extraction -- NOT inferred from
    trajectory_lengths, types, or any other feature that a genuine obstacle
    could legitimately have zeroed out.
    """

    def __init__(self, type_dim: int, shape_points: int, obstacle_state_dim: int, dim_model: int, dropout: float = 0.1):
        """
        :param type_dim: Width of the one-hot/multi-hot obstacle-class encoding
            (last dim of `types`, shape (1, on, type_dim)). Comes from
            `_encode_obstacle_type`'s `obstacle_type_dim`. Feeds directly into `fused_dim`
            below, unchanged (no separate projection for this feature alone).
        :param shape_points: Number of sampled polygon points per obstacle shape
            (second-to-last dim of `shapes`, shape (1, on, shape_points, 2)).
            Comes from `config.SP` / `shape_points` arg in
            `_extract_nearest_dynamic_obstacles`. Gets flattened to
            `shape_flat_dim = shape_points * 2` (x,y per point) before fusing,
            since `shapes` arrives as (batch, on, shape_points, 2) but `fused`
            needs a single flat feature axis per obstacle token.
        :param obstacle_state_dim: Width of a single obstacle kinematic state
            (last dim of `initial_states`, shape (1, on, obstacle_state_dim)).
            Comes from `_state_to_tensor`'s output width (coming from
            `_extract_nearest_dynamic_obstacles`). NOTE: this is also the
            per-timestep feature width of `trajectories` (1, on, T,
            obstacle_state_dim) and therefore the `state_dim` that would be
            passed to `ObstacleTrajectoryEncoder` if/when the trajectory
            branch is re-enabled (currently commented out below).
        :param dim_model: Output width of the whole encoder -- the size every
            obstacle token (and the CLS token) has AFTER `input_proj`, i.e. the
            dimension the rest of the transformer (self_attention, and
            downstream cross-attention in TransformerRewardNetwork) actually
            operates in. Fixed to match TransformerRewardNetwork's own
            `dim_model` so obstacle tokens and [current, history] tokens live
            in the same space for cross-attention. NOT the same axis as any of
            the three dims above -- those describe raw INPUT feature widths,
            this describes the shared OUTPUT width everything gets projected
            into by `input_proj` (fused_dim -> dim_model).
        """
        super().__init__()
        # shape_flat_dim = shape_points * 2

        self.trajectory_encoder = ObstacleTrajectoryEncoder(state_dim=obstacle_state_dim, dim_out=dim_model)

        # Per-modality projections instead of concat+linear: each feature gets its own
        # small linear layer into dim_model BEFORE combining, so no modality dominates
        # the fused token just because it happens to have more raw dimensions
        # (this was the mechanism behind shape/trajectory cancelling each other out).
        self.type_proj = nn.Linear(type_dim, dim_model)
        self.state_proj = nn.Linear(obstacle_state_dim, dim_model)
        self.traj_proj = nn.Linear(dim_model, dim_model)  # traj_embed is already dim_model-wide
        # self.shape_proj = nn.Linear(shape_flat_dim, dim_model)  # re-enable when shape comes back

        self.fusion_norm = nn.LayerNorm(dim_model)
        self.fusion_act = nn.ReLU()

        self.polyline_encoder = PolylineEncoder(dim_in=dim_model, dim_q=dim_model, num_layers=3)

        self.self_attention = nn.MultiheadAttention(embed_dim=dim_model, num_heads=1, dropout=dropout, batch_first=True)
        self.norm = nn.LayerNorm(dim_model)
        self.cls = nn.Parameter(torch.randn(1, 1, dim_model))

    def forward(self, types, shapes, initial_states, trajectories, trajectory_lengths, valid):
        """
        :param types:              (1, on, type_dim)
        :param shapes:             (1, on, shape_points, 2)
        :param initial_states:     (1, on, obstacle_state_dim)
        :param trajectories:       (1, on, T, obstacle_state_dim)
        :param trajectory_lengths: (1, on)
        :param valid:              (1, on) bool, True = real obstacle, False = padding slot
        :return: tokens (1, 1+on, dim_model), key_padding_mask (1, 1+on)  True = ignore
        """
        batch, on = types.shape[0], types.shape[1]
        t = trajectories.shape[2]

        traj_flat = trajectories.reshape(batch * on, t, -1)
        len_flat = trajectory_lengths.reshape(batch * on)
        traj_embed = self.trajectory_encoder(traj_flat, len_flat).reshape(batch, on, -1)

        # shapes_flat = shapes.reshape(batch, on, -1)  # (batch, on, shape_points*2)

        fused = self.type_proj(types) + self.state_proj(initial_states) + self.traj_proj(traj_embed)
        # fused = fused + self.shape_proj(shapes_flat)  # re-enable when shape comes back
        tok = self.fusion_act(self.fusion_norm(fused))  # (batch, on, dim_model)

        mask = ~valid  # (batch, on)  True = padding slot, straight from extraction
        tok = self.polyline_encoder(tok, mask)

        cls = self.cls.expand(batch, -1, -1)
        seq = torch.cat([cls, tok], dim=1)
        cls_mask = torch.zeros(batch, 1, dtype=torch.bool, device=mask.device)
        full_mask = torch.cat([cls_mask, mask], dim=1)  # (batch, 1+on)

        attn_out, _ = self.self_attention(seq, seq, seq, key_padding_mask=full_mask)
        seq = self.norm(seq + attn_out)

        return seq, full_mask


class TransformerRewardNetwork(nn.Module):
    """
    Transformer-based reward network for MaxEnt Deep IRL.

    Without history: treats each state as a single token (seq_len=1).
    With history-augmented MDP: receives (n_states, seq_len, n_base_features)
    where seq_len = 1 + history_depth.  Self-attention operates across the
    sequence dimension, learning which historical context matters for reward.

    The final transformer encoder now operates on a 2-token sequence:
    [current_state_token, history_token]. When no history is present (either
    globally, i.e. no history dimension at all, or per-sample, i.e. the whole
    history is sentinel-padding), the history token is masked out via
    src_key_padding_mask rather than being filled with a learned filler and
    concatenated into a single token.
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
        obstacle_shape_points: int | None = None,
        obstacle_state_dim: int | None = None,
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

        # current state and history are now projected into two SEPARATE tokens
        # instead of being concatenated into one, so the final transformer
        # encoder actually has a sequence (len=2) to attend/mask over.
        # self.current_projection = nn.Linear(num_features, dim_model)
        # self.current_projection = nn.Sequential(  # MLP structure
        #     nn.Linear(num_features, dim_model),
        #     nn.LayerNorm(dim_model),
        #     nn.ReLU(),
        #     # nn.Linear(dim_model, dim_model),  # just to give comparable depth to multiple PL layers in PE module
        # )
        self.polyline_encoder_current = PolylineEncoder(dim_in=num_features, dim_q=dim_model, num_layers=3)

        self.coord_dim = coord_dim
        self.marking_dim = marking_dim
        if coord_dim is not None and marking_dim is not None:
            self.road_encoder = RoadNetworkEncoder(
                coord_dim=coord_dim, marking_dim=marking_dim, dim_road=dim_model, dropout=dropout
            )
            self.road_cross_attention = nn.MultiheadAttention(
                embed_dim=dim_model, num_heads=self.n_heads, dropout=dropout, batch_first=True
            )
            self.road_cross_norm = nn.LayerNorm(dim_model)
            self.road_gate = nn.Parameter(torch.tensor(0.0))
        else:
            self.road_encoder = None

        self.obstacle_encoder = None
        self.obstacle_type_dim = obstacle_type_dim
        self.obstacle_shape_points = obstacle_shape_points
        self.obstacle_state_dim = obstacle_state_dim
        if obstacle_type_dim is not None and obstacle_shape_points is not None and obstacle_state_dim is not None:
            self.obstacle_encoder = ObstacleEncoder(
                type_dim=obstacle_type_dim,
                shape_points=obstacle_shape_points,
                obstacle_state_dim=obstacle_state_dim,
                dim_model=dim_model,
                dropout=dropout,
            )
            self.obstacle_cross_attention = nn.MultiheadAttention(
                embed_dim=dim_model, num_heads=self.n_heads, dropout=dropout, batch_first=True
            )
            self.obstacle_cross_norm = nn.LayerNorm(dim_model)
            self.obstacle_gate = nn.Parameter(torch.tensor(0.0))  # starts closed, opens as training finds it useful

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

    def forward(self, x: torch.Tensor, road_network: dict | None = None, obstacles: dict | None = None) -> torch.Tensor:
        """
        Args:
            x: One of:
               (n_features,)                1D — single state, no history
               (n_states, n_features)       2D — batch, no history
               (n_states, seq_len, n_f)     3D — batch with history (normal training path)

               For single-state history inference, callers must unsqueeze(0) first
               so the 2D ambiguity between (n_states, n_features) and (seq_len, n_features)
               is resolved by the caller, not guessed here.
            road_network: optional dict with "coordinates" (1, n_c, coord_dim) and
            "markings" (1, n_m, marking_dim) tensors describing the static scenario
            geometry. Shared across the whole batch (it's the same scenario for every
            state passed in a given call) — internally broadcast to batch_size via
            .expand(), so no memory is duplicated and gradients accumulate correctly.
            If None, or if the network wasn't built with coord_dim/marking_dim, the
            road branch is skipped entirely (fully backward compatible).
            obstacles: optional dict with "types" (1, n_o), "shapes" (1, n_o), and
            "initial_states" (1, n_o, state_dim) tensors describing the dynamic obstacle
            geometry. Shared across the whole batch (it's the same obstacles for every
            state passed in a given call) — internally broadcast to batch_size via
            .expand(), so no memory is duplicated and gradients accumulate correctly.
            If None, the obstacle branch is skipped entirely (fully backward compatible).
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
            history_tokens = self.polyline_encoder_history(
                history, mask
            )  # (batch, k, dim_history)  <-- this is your k x q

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

        # project current state into its own token
        # current_token = self.current_projection(current)  # (batch, d_model)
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

        # cross-attend into the road network, if available
        if self.road_encoder is not None and road_network is not None:
            road_tokens, road_mask = self.road_encoder(
                road_network["coordinates"], road_network["markings"]
            )  # (1, n_road_tokens, d_model), (1, n_road_tokens)

            road_tokens = road_tokens.expand(batch_size, -1, -1)
            road_mask = road_mask.expand(batch_size, -1)

            cross_out, _ = self.road_cross_attention(
                query=x, key=road_tokens, value=road_tokens, key_padding_mask=road_mask
            )
            x = self.road_cross_norm(x + self.road_gate * cross_out)

        if self.obstacle_encoder is not None and obstacles is not None:
            obstacle_tokens, obstacle_mask = self.obstacle_encoder(
                obstacles["types"],
                obstacles["shapes"],
                obstacles["initial_states"],
                obstacles["trajectories"],
                obstacles["trajectory_lengths"],
                obstacles["valid"],
            )  # (1, 1+on, d_model), (1, 1+on)

            obstacle_tokens = obstacle_tokens.expand(batch_size, -1, -1)
            obstacle_mask = obstacle_mask.expand(batch_size, -1)

            cross_out, _ = self.obstacle_cross_attention(
                query=x, key=obstacle_tokens, value=obstacle_tokens, key_padding_mask=obstacle_mask
            )
            x = self.obstacle_cross_norm(x + self.obstacle_gate * cross_out)

        # We only ever need the current-state representation, not the history
        # token's own representation. When history is masked, current_token's
        # output is computed from itself alone; when unmasked, self-attention
        # has already folded the history token's information into it.
        x = x[:, 0]  # (batch, d_model) — current-state representation
        reward = self.output_head(x)

        self.i += 1
        if single_sample:
            return reward.squeeze(0)
        return reward
