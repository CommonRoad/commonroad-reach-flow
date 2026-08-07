import copy

import numpy
import torch


def _compute_effective_lr_stats(optimizer):
    """Return mean/min/max effective learning rate across all parameters."""
    effective_lrs = []
    for group in optimizer.param_groups:
        base_lr = group["lr"]
        eps = group.get("eps", 1e-10)
        beta1 = group.get("betas", (0.9, 0.999))[0]
        beta2 = group.get("betas", (0.9, 0.999))[1]

        for param in group["params"]:
            if param not in optimizer.state:
                effective_lrs.append(base_lr)
                continue

            state = optimizer.state[param]
            if isinstance(optimizer, torch.optim.Adagrad) and "sum" in state:
                effective_lr = base_lr / (torch.sqrt(state["sum"]) + eps)
            elif isinstance(optimizer, torch.optim.Adam) and "exp_avg_sq" in state:
                step = state.get("step", 1)
                bias_correction1 = 1 - beta1**step
                bias_correction2 = 1 - beta2**step
                m_hat = state["exp_avg"] / bias_correction1
                v_hat = state["exp_avg_sq"] / bias_correction2
                effective_lr = base_lr * m_hat.abs() / (torch.sqrt(v_hat) + eps)
            else:
                effective_lr = torch.full_like(param, base_lr)

            effective_lrs.append(effective_lr.mean().item())

    if not effective_lrs:
        return None, None, None
    return numpy.mean(effective_lrs), min(effective_lrs), max(effective_lrs)


def _compute_effective_lr_stats_by_group(optimizer, named_params, predicate):
    """Same computation as _compute_effective_lr_stats, restricted to params
    whose name matches `predicate`. named_params = list(model.named_parameters())."""
    id_to_name = {id(p): n for n, p in named_params}
    effective_lrs = []
    for group in optimizer.param_groups:
        base_lr = group["lr"]
        eps = group.get("eps", 1e-10)
        beta1, beta2 = group.get("betas", (0.9, 0.999))
        for param in group["params"]:
            name = id_to_name.get(id(param))
            if name is None or not predicate(name):
                continue

            if param not in optimizer.state:
                effective_lrs.append(base_lr)
                continue
            state = optimizer.state[param]
            if isinstance(optimizer, torch.optim.Adagrad) and "sum" in state:
                effective_lr = base_lr / (torch.sqrt(state["sum"]) + eps)
            elif isinstance(optimizer, torch.optim.Adam) and "exp_avg_sq" in state:
                step = state.get("step", 1)
                bias_correction1 = 1 - beta1**step
                bias_correction2 = 1 - beta2**step
                m_hat = state["exp_avg"] / bias_correction1
                v_hat = state["exp_avg_sq"] / bias_correction2
                effective_lr = base_lr * m_hat.abs() / (torch.sqrt(v_hat) + eps)
            else:
                effective_lr = torch.full_like(param, base_lr)
            effective_lrs.append(effective_lr.mean().item())

    if not effective_lrs:
        return None, None, None
    return numpy.mean(effective_lrs), min(effective_lrs), max(effective_lrs)


class EarlyStopping:
    """
    Tracks validation performance (lower is better, e.g. Expected Value Difference)
    and signals when training should stop due to lack of improvement.

    Also exposes a guard check for optimizer collapse (effective_lr underflow),
    which is tracked separately from "convergence" since a frozen optimizer
    can produce a flat/improving-looking validation curve for the wrong reasons.
    """

    def __init__(self, patience=5, min_delta=1e-4, mode="min"):
        """
        :param patience: number of epochs to wait for improvement before stopping
        :param min_delta: minimum change to count as an improvement
        :param mode: "min" if lower metric is better (e.g. EVD), "max" if higher is better
        """
        self.patience = patience
        self.min_delta = min_delta
        self.mode = mode
        self.best_score = float("inf") if mode == "min" else -float("inf")
        self.best_epoch = None
        self.best_state_dict = None
        self.counter = 0
        self.should_stop = False

    def _is_improvement(self, score):
        """Keeps the latest model on ties"""
        if self.mode == "min":
            return score <= self.best_score + self.min_delta
        else:
            return score >= self.best_score - self.min_delta

    def step(self, score, epoch, reward_net):
        """
        Call once per epoch with the current validation score.
        Updates best state dict if improved, and tracks patience.
        :return: True if this epoch's model is the new best
        """
        is_best = self._is_improvement(score)
        if is_best:
            self.best_score = score
            self.best_epoch = epoch
            self.best_state_dict = copy.deepcopy(reward_net.state_dict())
            self.counter = 0
        else:
            self.counter += 1
            if self.counter >= self.patience:
                self.should_stop = True
        return is_best

    def load_best(self, reward_net):
        """Load the best-known state dict back into the given network."""
        if self.best_state_dict is not None:
            reward_net.load_state_dict(self.best_state_dict)
        return reward_net


def check_optimizer_collapse(optimizer, threshold=1e-12):
    """
    Guard check: returns True if the optimizer's effective learning rate has
    collapsed (underflowed toward zero), which means parameter updates have
    become negligible/impossible regardless of validation metrics looking fine.
    This is logged/flagged separately from early stopping, since a frozen
    optimizer can produce a misleadingly flat or "converged-looking" validation curve.
    """
    _, effective_lr_min, _ = _compute_effective_lr_stats(optimizer)
    if effective_lr_min is None:
        return False
    return effective_lr_min < threshold
