import torch
import torch.nn as nn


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
        self.d_history = dim_history
        self.n_heads = num_heads
        self.n_layers = num_layers
        self.d_feedforward = dim_feedforward
        self.dropout = dropout
        self.use_positional_encoding = use_positional_encoding

        # filler value used only when there is no history at all in the input;
        # it gets masked out in the final encoder, so its value never influences
        # the output — it just needs to exist so we always have a tensor to project.
        self.no_history = nn.Parameter(
            torch.randn(self.d_history)
        )

        # separate history from the current state
        self.history_projection = nn.Linear(num_features, dim_history)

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
        self.current_projection = nn.Linear(num_features, dim_model)
        self.history_to_model = nn.Linear(dim_history, dim_model)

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

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        """
        Args:
            x: One of:
               (n_features,)                1D — single state, no history
               (n_states, n_features)       2D — batch, no history
               (n_states, seq_len, n_f)     3D — batch with history (normal training path)

               For single-state history inference, callers must unsqueeze(0) first
               so the 2D ambiguity between (n_states, n_features) and (seq_len, n_features)
               is resolved by the caller, not guessed here.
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
            # no history dimension present at all → filler embedding, will be
            # fully masked out below so its actual value is irrelevant
            history_embedding = self.no_history.unsqueeze(0).expand(batch_size, -1)  # (batch, dim_history)
            history_token_mask = torch.ones(batch_size, 1, dtype=torch.bool, device=x.device)  # True = ignore
        else:
            # create mask for attention layer to not pay attention to sentinel tokens in the history
            mask = torch.all(history == 0, dim=-1)  # (batch, history_len)
            # project the history
            history_proj = self.history_projection(history)

            cls = self.history_cls.expand(batch_size, -1, -1)
            history_seq = torch.cat([cls, history_proj], dim=1)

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
            # as we use history for Q,K, and V, we have genuine self-attention, even though MHA is originally a cross-attention mechanism
            attn_out, _ = self.history_attention(history_seq, history_seq, history_seq, key_padding_mask=full_mask)
            history_seq = self.history_norm(history_seq + attn_out)  # nn.LayerNorm(dim_history)

            # now obtain one history embedding
            # instead of history_embedding = history.mean(dim=1) we use the learned CLS representation
            history_embedding = history_seq[:, 0]  # (batch, dim_history)

            # per-sample: if a given sample's entire history is sentinel-padding,
            # mask its history token out in the final encoder too
            history_token_mask = mask.all(dim=1, keepdim=True)  # (batch, 1), True = ignore

        # project current state and history embedding into separate tokens
        current_token = self.current_projection(current)          # (batch, d_model)
        history_token = self.history_to_model(history_embedding)  # (batch, d_model)

        tokens = torch.stack([current_token, history_token], dim=1)  # (batch, 2, d_model)

        # current token is never masked; history token is masked per the logic above
        current_token_mask = torch.zeros(batch_size, 1, dtype=torch.bool, device=x.device)
        src_key_padding_mask = torch.cat([current_token_mask, history_token_mask], dim=1)  # (batch, 2)

        # Encode the [current, history] sequence — self-attention now genuinely
        # decides whether/how much to pull from the history token, and ignores
        # it entirely (via the mask) when there is none.
        x = self.transformer_encoder(tokens, src_key_padding_mask=src_key_padding_mask)  # (batch, 2, d_model)

        # We only ever need the current-state representation, not the history
        # token's own representation. When history is masked, current_token's
        # output is computed from itself alone; when unmasked, self-attention
        # has already folded the history token's information into it.
        x = x[:, 0]  # (batch, d_model)

        reward = self.output_head(x)  # (n_states, 1)

        self.i += 1

        if single_sample:
            return reward.squeeze(0)  # → scalar tensor, matches old behaviour
        return reward