"""
Created on 19.11.25
Written by AI (claude) on 19.11.25
"""

import math

import torch
import torch.nn as nn


class TransformerRewardNetwork(nn.Module):
    """
    Transformer-based reward network for MaxEnt Deep IRL.

    This network treats state features as a sequence and uses self-attention
    to learn complex feature interactions for reward estimation.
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
    ):
        """
        Initialize the Transformer-based reward network.

        :param num_features: Number of input features per state
        :param dim_model: Dimension of the model (must be divisible by nhead)
        :param num_heads: Number of attention heads
        :param num_layers: Number of transformer encoder layers
        :param dim_feedforward: Dimension of feedforward network
        :param dropout: Dropout rate
        :param use_positional_encoding: Whether to use positional encoding between input features
        """
        super().__init__()

        self.n_features = num_features
        self.d_model = dim_model
        self.n_heads = num_heads
        self.n_layers = num_layers
        self.d_feedforward = dim_feedforward
        self.dropout = dropout
        self.use_positional_encoding = use_positional_encoding

        # Input projection to d_model dimensions
        self.input_projection = nn.Linear(self.n_features, self.d_model)

        # Positional encoding (optional, useful if features have sequential structure)
        if use_positional_encoding:
            self.pos_encoder = PositionalEncoding(self.d_model, self.dropout)

        # Transformer encoder
        encoder_layer = nn.TransformerEncoderLayer(
            d_model=self.d_model,
            nhead=self.n_heads,
            dim_feedforward=self.d_feedforward,
            dropout=self.dropout,
            batch_first=True,
        )
        self.transformer_encoder = nn.TransformerEncoder(encoder_layer, num_layers=self.n_layers)

        # Output head to predict reward
        self.output_head = nn.Sequential(
            nn.Linear(self.d_model, self.d_feedforward // 2),
            nn.ReLU(),
            nn.Dropout(self.dropout),
            nn.Linear(self.d_feedforward // 2, 1),
        )

        self._init_weights()

    def _init_weights(self):
        """Initialize weights with Xavier uniform initialization."""
        for p in self.parameters():
            if p.dim() > 1:
                nn.init.xavier_uniform_(p)

    def forward(self, x):
        """
        Forward pass through the transformer reward network.

        Args:
            x: Input features of shape (batch_size, n_features) or (n_features,)

        Returns:
            Reward estimates of shape (batch_size, 1) or (1,)
        """
        # Handle single sample input
        single_sample = False
        if x.dim() == 1:
            x = x.unsqueeze(0)  # (n_features,) -> (1, n_features)
            single_sample = True

        # batch_size = x.shape[0]

        # Project input to d_model dimensions
        x = self.input_projection(x)  # (batch_size, d_model)

        # Add sequence dimension for transformer
        # Treat as single-token sequence: (batch_size, 1, d_model)
        x = x.unsqueeze(1)

        # Apply positional encoding if enabled
        if self.use_positional_encoding:
            x = self.pos_encoder(x)

        # Pass through transformer encoder
        x = self.transformer_encoder(x)  # (batch_size, 1, d_model)

        # Take the output (remove sequence dimension)
        x = x.squeeze(1)  # (batch_size, d_model)

        # Predict reward
        reward = self.output_head(x)  # (batch_size, 1)

        # Return single value if input was single sample
        if single_sample:
            return reward.squeeze(0)  # (1,) -> scalar tensor

        return reward


class PositionalEncoding(nn.Module):
    """
    Positional encoding for transformer.
    Uses sinusoidal functions to encode position information.
    """

    def __init__(self, d_model: int, dropout: float = 0.1, max_len: int = 5000):
        super().__init__()
        self.dropout = nn.Dropout(p=dropout)

        # Create positional encoding matrix
        position = torch.arange(max_len).unsqueeze(1)
        div_term = torch.exp(torch.arange(0, d_model, 2) * (-math.log(10000.0) / d_model))

        pe = torch.zeros(1, max_len, d_model)
        pe[0, :, 0::2] = torch.sin(position * div_term)
        pe[0, :, 1::2] = torch.cos(position * div_term)

        self.register_buffer("pe", pe)

    def forward(self, x):
        """
        Args:
            x: Tensor of shape (batch_size, seq_len, d_model)
        """
        x = x + self.pe[:, : x.size(1), :]
        return self.dropout(x)


# Example usage
if __name__ == "__main__":
    # Basic transformer (treats state as single token)
    n_features = 10
    reward_net = TransformerRewardNetwork(
        n_features=n_features,
        d_model=64,
        nhead=4,
        num_layers=2,
        dim_feedforward=128,
        dropout=0.1,
        use_positional_encoding=False,  # Not needed for single-token input
    )

    # Test with single state
    state_features = torch.randn(n_features)
    reward = reward_net(state_features)
    print(f"Single state reward: {reward}")

    # Test with batch
    batch_features = torch.randn(32, n_features)
    rewards = reward_net(batch_features)
    print(f"Batch rewards shape: {rewards.shape}")
    print(f"Batch rewards: {rewards}")

    print(
        reward_net.n_features,
        reward_net.d_model,
        reward_net.nhead,
        reward_net.num_layers,
        reward_net.dim_feedforward,
        reward_net.dropout,
    )
