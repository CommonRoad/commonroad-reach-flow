import torch
import torch.nn as nn


class TransformerRewardNetwork(nn.Module):
    """
    Transformer-based reward network for MaxEnt Deep IRL.

    Without history: treats each state as a single token (seq_len=1).
    With history-augmented MDP: receives (n_states, seq_len, n_base_features)
    where seq_len = 1 + history_depth.  Self-attention operates across the
    sequence dimension, learning which historical context matters for reward.
    """

    def __init__(
        self,
        num_features: int,
        dim_model: int = 64,
        num_heads: int = 4,
        num_layers: int = 2,
        dim_feedforward: int = 128,
        dropout: float = 0.1,
        use_positional_encoding: bool = True,
        max_seq_len: int = 16,
    ):
        """
        :param num_features: Per-token feature size (n_base_features, NOT multiplied by history depth)
        :param dim_model: Transformer hidden dimension (must be divisible by num_heads)
        :param num_heads: Number of attention heads
        :param num_layers: Number of transformer encoder layers
        :param dim_feedforward: FFN hidden dimension
        :param dropout: Dropout rate
        :param use_positional_encoding: Learnable position embedding over history tokens
        :param max_seq_len: Maximum sequence length (1 + max history_depth)
        """
        super().__init__()

        self.n_features = num_features
        self.d_model = dim_model
        self.n_heads = num_heads
        self.n_layers = num_layers
        self.d_feedforward = dim_feedforward
        self.dropout = dropout
        self.use_positional_encoding = use_positional_encoding

        # Projects each token from n_base_features → d_model.
        # nn.Linear operates on the last dimension, so this works for both
        # 2D (batch, n_features) and 3D (batch, seq_len, n_features) inputs.
        self.input_projection = nn.Linear(num_features, dim_model)

        # Learnable positional embedding — position 0 = current state,
        # 1 = prev_1, 2 = prev_2, ... Sinusoidal PE is designed for long
        # sequences; for 2-5 history tokens, learned embeddings work better.
        if use_positional_encoding:
            self.pos_embedding = nn.Embedding(max_seq_len, dim_model)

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

        # Project each token: (n_states, seq_len, n_features) → (n_states, seq_len, d_model)
        x = self.input_projection(x)

        if self.use_positional_encoding:
            seq_len = x.size(1)
            positions = torch.arange(seq_len, device=x.device)
            x = x + self.pos_embedding(positions)  # broadcasts over batch

        # Self-attention across the sequence (history) dimension
        x = self.transformer_encoder(x)  # (n_states, seq_len, d_model)

        # Mean pool over seq_len — replaces the old squeeze(1) which only
        # worked for seq_len=1 and would silently break for longer sequences
        x = x.mean(dim=1)  # (n_states, d_model)

        reward = self.output_head(x)  # (n_states, 1)

        if single_sample:
            return reward.squeeze(0)  # → scalar tensor, matches old behaviour
        return reward
