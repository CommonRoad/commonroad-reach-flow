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
        self.no_history = nn.Parameter(
            torch.randn(self.d_history)
        )  # random filler if there is no history given in the input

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

        # the input projection is now in a new format as we separate the current state from the history embedding
        # therefore the new input dimension is num_features + size of history embedding
        # the output size should then only be dim_model, so that the Transformer Encoder Layer stays untouched
        self.input_projection = nn.Linear(
            num_features + dim_history,
            dim_model,
        )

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

        # if self.i%50 ==0:
        #     print("history: ", history.mean(), history.std())
        #     print("current: ", current.mean(), current.std())

        if history.size(1) == 0:
            history_embedding = (
                self.no_history.unsqueeze(0).expand(  # (dim_model,)  # (1, dim_model)
                    current.size(0), -1
                )  # (batch, dim_model) - -1 tells to keep second dimension the same
            )
        else:
            # create mask for attention layer to not pay attention to sentinel tokens in the history
            mask = torch.all(history == 0, dim=-1)
            # project the history
            history = self.history_projection(history)

            batch_size = history.size(0)
            cls = self.history_cls.expand(batch_size, -1, -1)
            history = torch.cat([cls, history], dim=1)

            # pad mask with a False column for CLS so shapes match
            cls_mask = torch.zeros(batch_size, 1, dtype=torch.bool, device=mask.device)
            mask = torch.cat([cls_mask, mask], dim=1)  # (batch, 1+history_len)

            if self.use_positional_encoding:
                history_len = history.size(1) - 1  # exclude CLS
                positions = torch.arange(
                    history_len,
                    device=x.device,
                )
                history[:, 1:] += self.pos_embedding(positions)

            # apply self-attention to the history
            # as we use history for Q,K, and V, we have genuine self-attention, even though MHA is originally a cross-attention mechanism
            attn_out, _ = self.history_attention(history, history, history, key_padding_mask=mask)
            history = self.history_norm(history + attn_out)  # nn.LayerNorm(dim_history)

            # now obtain one history embedding
            # instead of history_embedding = history.mean(dim=1) we use the learned CLS representation
            history_embedding = history[:, 0]  # (batch, d_model)

            # # test to remove MHA
            # history = self.history_projection(history)
            # history_embedding = history.mean(dim=1)

        # concatenate with the current state - suggestion of Tobias
        # Todo: check if there are also other options to combine these two (eg give them as two sequences into the encoder instead of one sequence
        #  so the transformer can decide himself with the inbuild self attention, which sequence is how important
        combined = torch.cat(
            [current, history_embedding],
            dim=-1,
        )  # (batch, num_features + d_model)

        # Project each token of the combined sequence and unsqueeze: (batch, d_model) → (batch,1,d_model) (as our sequence length here is only 1)
        combined = self.input_projection(combined).unsqueeze(1)  # (batch, 1, d_model)

        # Encode now the combined sequence - no self attention done as our seq_len is only 1
        x = self.transformer_encoder(combined)  # (n_states, 1, d_model)

        # Mean pool over seq_len — can be used if we want to use the transformer encoder for the history as well,
        # but currently we only have a sequence length of 1, so this is not necessary
        # x = x.mean(dim=1)  # (n_states, d_model)

        # squeeze as this works for sequence length 1
        x = x.squeeze(1)

        reward = self.output_head(x)  # (n_states, 1)

        self.i += 1

        if single_sample:
            return reward.squeeze(0)  # → scalar tensor, matches old behaviour
        return reward
