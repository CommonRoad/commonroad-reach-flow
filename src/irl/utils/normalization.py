import torch

POS_SCALE_EPS = 1e-6
VEL_SCALE_LON = 63.9
VEL_SCALE_LAT = 10.0


def compute_pos_scale(coords: torch.Tensor, eps: float = POS_SCALE_EPS) -> float:
    """Per-scenario position scale: max absolute extent of the road network."""
    return max(float(coords.abs().max()), eps)
