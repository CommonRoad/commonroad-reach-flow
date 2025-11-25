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
        n_features: int,
        d_model: int = 64,
        nhead: int = 4,
        num_layers: int = 2,
        dim_feedforward: int = 128,
        dropout: float = 0.1,
        use_positional_encoding: bool = True,
    ):
        """
        Initialize the Transformer-based reward network.

        Args:
            n_features: Number of input features per state
            d_model: Dimension of the model (must be divisible by nhead)
            nhead: Number of attention heads
            num_layers: Number of transformer encoder layers
            dim_feedforward: Dimension of feedforward network
            dropout: Dropout rate
            use_positional_encoding: Whether to use positional encoding
        """
        super().__init__()

        self.n_features = n_features
        self.d_model = d_model
        self.use_positional_encoding = use_positional_encoding

        # Input projection to d_model dimensions
        self.input_projection = nn.Linear(n_features, d_model)

        # Positional encoding (optional, useful if features have sequential structure)
        if use_positional_encoding:
            self.pos_encoder = PositionalEncoding(d_model, dropout)

        # Transformer encoder
        encoder_layer = nn.TransformerEncoderLayer(
            d_model=d_model, nhead=nhead, dim_feedforward=dim_feedforward, dropout=dropout, batch_first=True
        )
        self.transformer_encoder = nn.TransformerEncoder(encoder_layer, num_layers=num_layers)

        # Output head to predict reward
        self.output_head = nn.Sequential(
            nn.Linear(d_model, dim_feedforward // 2), nn.ReLU(), nn.Dropout(dropout), nn.Linear(dim_feedforward // 2, 1)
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


class FeatureSequenceTransformerRewardNetwork(nn.Module):
    """
    Alternative transformer architecture that treats each feature as a token.
    Useful when features have meaningful relationships or sequential structure.
    """

    def __init__(
        self,
        n_features: int,
        d_model: int = 64,
        nhead: int = 4,
        num_layers: int = 2,
        dim_feedforward: int = 128,
        dropout: float = 0.1,
    ):
        super().__init__()

        self.n_features = n_features
        self.d_model = d_model

        # Embed each feature independently
        self.feature_embedding = nn.Linear(1, d_model)

        # Positional encoding for feature positions
        self.pos_encoder = PositionalEncoding(d_model, dropout, max_len=n_features)

        # Transformer encoder
        encoder_layer = nn.TransformerEncoderLayer(
            d_model=d_model, nhead=nhead, dim_feedforward=dim_feedforward, dropout=dropout, batch_first=True
        )
        self.transformer_encoder = nn.TransformerEncoder(encoder_layer, num_layers=num_layers)

        # Global pooling and output
        self.pooling = nn.AdaptiveAvgPool1d(1)
        self.output_head = nn.Sequential(
            nn.Linear(d_model, dim_feedforward // 2), nn.ReLU(), nn.Dropout(dropout), nn.Linear(dim_feedforward // 2, 1)
        )

        self._init_weights()

    def _init_weights(self):
        for p in self.parameters():
            if p.dim() > 1:
                nn.init.xavier_uniform_(p)

    def forward(self, x):
        """
        Forward pass treating each feature as a token.

        Args:
            x: Input features of shape (batch_size, n_features) or (n_features,)

        Returns:
            Reward estimates of shape (batch_size, 1) or (1,)
        """
        single_sample = False
        if x.dim() == 1:
            x = x.unsqueeze(0)
            single_sample = True

        # batch_size = x.shape[0]

        # Reshape to treat each feature as a token
        x = x.unsqueeze(-1)  # (batch_size, n_features, 1)

        # Embed each feature
        x = self.feature_embedding(x)  # (batch_size, n_features, d_model)

        # Add positional encoding
        x = self.pos_encoder(x)

        # Pass through transformer
        x = self.transformer_encoder(x)  # (batch_size, n_features, d_model)

        # Pool across features
        x = x.transpose(1, 2)  # (batch_size, d_model, n_features)
        x = self.pooling(x).squeeze(-1)  # (batch_size, d_model)

        # Predict reward
        reward = self.output_head(x)

        if single_sample:
            return reward.squeeze(0)

        return reward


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

    # Feature-sequence transformer (treats each feature as a token)
    reward_net_seq = FeatureSequenceTransformerRewardNetwork(n_features=n_features, d_model=64, nhead=4, num_layers=2)

    reward_seq = reward_net_seq(state_features)
    print(f"Feature-sequence reward: {reward_seq}")
