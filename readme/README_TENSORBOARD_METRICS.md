# TensorBoard Metrics Reference

This document describes every scalar logged during training, validation, and testing.
Metrics are grouped by TensorBoard tag prefix.

---

## Metrics/

These track the **Expected Value Difference (EVD)** — the core IRL training signal.
The EVD for a state is the difference between the feature expectations of the expert demonstrations and the feature expectations of the agent's policy under the current reward estimate. A well-trained model drives EVD toward zero.

| Tag | Description | Calculation |
|-----|-------------|-------------|
| `Metrics/ExpectedValueDiff_mean` | Average EVD across all states at the **last** inner iteration | `mean(EVD_vector)` from `metrics["expected_value_differences"][-1]` |
| `Metrics/ExpectedValueDiff_std` | Spread of EVD values across states at the last inner iteration | `std(EVD_vector)` from `metrics["expected_value_differences"][-1]` |
| `Metrics/ExpectedValueDiff_first_iter` | Mean EVD at the **first** inner iteration of this scenario | `mean(metrics["expected_value_differences"][0])` |
| `Metrics/ExpectedValueDiff_last_iter` | Mean EVD at the **last** inner iteration of this scenario | `mean(metrics["expected_value_differences"][-1])` |
| `Metrics/ExpectedValueDiff_delta` | How much EVD improved across inner iterations | `EVD_first_iter_mean − EVD_last_iter_mean` (positive = improvement) |
| `Metrics/weight_update_norm_last` | Magnitude of parameter updates at the last inner iteration | `norm(Δθ)` from `metrics["weight_update_norms"][-1]` |
| `Metrics/weight_update_norm_mean` | Average parameter update magnitude across all inner iterations | `mean(metrics["weight_update_norms"])` |

---

## Loss/

The loss is computed from the EVD and drives the reward network's gradient updates via backpropagation.

| Tag | Description | Calculation |
|-----|-------------|-------------|
| `Loss/mean` | Average loss across states at the **last** inner iteration | `mean(loss_vector)` from `metrics["losses"][-1]` |
| `Loss/first_iter_mean` | Mean loss at the **first** inner iteration | `mean(metrics["losses"][0])` |
| `Loss/last_iter_mean` | Mean loss at the **last** inner iteration | `mean(metrics["losses"][-1])` |
| `Loss/delta_first_to_last` | How much loss decreased across inner iterations | `loss_first_iter_mean − loss_last_iter_mean` (positive = the loss went down) |
| `Loss/std_across_iters` | Variability of per-iteration mean losses within a single scenario | `std([mean(loss_i) for each inner iteration i])` |

---

## Reward/

Tracks the reward values assigned to states by the reward network at the last inner iteration.

| Tag | Description | Calculation |
|-----|-------------|-------------|
| `Reward/mean` | Average estimated reward across all states | `mean(reward_vector)` from `metrics["rewards"][-1]` |
| `Reward/std` | Spread of estimated rewards across states | `std(reward_vector)` |
| `Reward/min` | Lowest reward assigned to any state | `min(reward_vector)` |
| `Reward/max` | Highest reward assigned to any state | `max(reward_vector)` |
| `Reward/range` | Difference between max and min reward — indicates how discriminative the reward function is | `max(reward_vector) − min(reward_vector)` |

---

## Gradients/

Gradient diagnostics help detect vanishing/exploding gradients and training instability.
All values are computed over the reward network's parameters after the final `optimizer.step()` of the scenario.

| Tag | Description | Calculation |
|-----|-------------|-------------|
| `Gradients/grad_norm_sum` | Total gradient magnitude across all parameters at the **last** step | `sum(‖∇p‖ for p in parameters if p.grad is not None)` |
| `Gradients/grad_norm_mean` | Average per-parameter gradient norm at the last step | `mean([‖∇p‖ for p in parameters])` |
| `Gradients/grad_norm_max` | Largest single-parameter gradient norm — flags exploding gradients | `max([‖∇p‖ for p in parameters])` |
| `Gradients/grad_norm_sum_first_iter` | Summed gradient norm at the **first** inner iteration | `metrics["grad_norms"][0]` |
| `Gradients/grad_norm_sum_last_iter` | Summed gradient norm at the **last** inner iteration | `metrics["grad_norms"][-1]` |
| `Gradients/grad_norm_sum_mean_over_iters` | Mean of per-iteration summed gradient norms across all inner iterations | `mean(metrics["grad_norms"])` |
| `Gradients/loss_gradient_norm_last` | Norm of the gradient of the loss w.r.t. network parameters at the last inner iteration | `metrics["loss_gradient_norms"][-1]` |
| `Gradients/loss_gradient_norm_mean` | Average loss gradient norm across inner iterations | `mean(metrics["loss_gradient_norms"])` |

---

## Parameters/

| Tag | Description | Calculation |
|-----|-------------|-------------|
| `Parameters/param_norm_sum` | Total L2 norm of all network weights — a proxy for model weight growth or collapse | `sum(‖p‖ for p in parameters)` |

---

## Optimizer/

These metrics expose the internal state of the optimizer, which is especially important for **Adagrad** (the default for the FCN model), whose per-parameter learning rates decay monotonically and can collapse to near-zero.

| Tag | Description | Calculation |
|-----|-------------|-------------|
| `Optimizer/optimizer_lr` | The base learning rate from the optimizer config | `optimizer.param_groups[0]["lr"]` |
| `Optimizer/effective_lr_mean` | Mean **effective** per-parameter learning rate across all parameters | For Adagrad: `base_lr / (√accumulated_sq_grad + ε)`; for Adam: `base_lr × \|m̂\| / (√v̂ + ε)`; averaged across all params |
| `Optimizer/effective_lr_min` | Minimum effective learning rate across all parameters — the most collapsed parameter | Same formula, `min` over params |
| `Optimizer/effective_lr_max` | Maximum effective learning rate across all parameters | Same formula, `max` over params |
| `Optimizer/effective_lr_collapsed` | Binary flag: `1` if the epoch's median effective LR fell below `OPTIMIZER_COLLAPSE_THRESHOLD` (default `1e-12`) | `1` if `median(effective_lr_history) < threshold`, else `0` |

> **Note on Adagrad collapse:** Adagrad accumulates the sum of squared gradients in its denominator indefinitely. Over many updates this sum grows large, driving the effective LR toward zero and halting learning even while the base LR remains unchanged. `effective_lr_min` and `effective_lr_collapsed` are the primary signals for this condition.

---

## Validation/

Logged once per epoch, after iterating over the full validation set.

| Tag | Description | Calculation |
|-----|-------------|-------------|
| `Validation/Expert_trajectory_EpochN` | Whether the agent reproduced the expert trajectory on validation scenario `i` at epoch `N` | Binary `0`/`1` per scenario |
| `Validation/Percentage_Expert_Trajectory_Found` | Fraction of validation scenarios where the agent matched the expert trajectory | `sum(found) / len(found)` |
| `Validation/action_mask_violation_scenarios` | Number of scenarios that produced action-mask violations during demonstration generation (logged once after epoch 0) | Count of violating scenarios |

---

## EarlyStopping/

Logged every epoch regardless of whether early stopping is enabled (the best model is always tracked).

| Tag | Description | Calculation |
|-----|-------------|-------------|
| `EarlyStopping/best_validation_score` | Best validation score seen so far | Running max of `Validation/Percentage_Expert_Trajectory_Found` |
| `EarlyStopping/patience_counter` | Epochs elapsed without a new best score | Increments by 1 each epoch that does not improve; resets to 0 on improvement |
| `EarlyStopping/is_best_epoch` | `1` if this epoch set a new best score, `0` otherwise | Boolean comparison against `best_score + min_delta` |
| `EarlyStopping/should_stop` | `1` if the patience counter has reached the patience limit | `1` when `counter >= patience` |

---

## Test/

Logged once at the end of training, using the best model (by validation score).

| Tag | Description | Calculation |
|-----|-------------|-------------|
| `Test/Expert_trajectory_EpochN` | Whether the agent matched the expert trajectory on test scenario `i` | Binary `0`/`1` per scenario |
| `Test/Percentage_Expert_Trajectory_Found` | Final test score: fraction of test scenarios where the agent reproduced the expert trajectory | `sum(found) / len(found)` |

---

## Time/

All time values are in **seconds**.

| Tag | Description |
|-----|-------------|
| `Time/per_scenario_training` | Wall-clock time to process one training scenario (forward pass + VI + gradient update) |
| `Time/per_scenario_validation` | Wall-clock time to process one validation scenario |
| `Time/per_scenario_test` | Wall-clock time to process one test scenario |
| `Time/n_states_training` | Training time plotted against MDP size (`n_states`) — reveals how runtime scales with graph complexity |
| `Time/n_states_validation` | Validation time vs. `n_states` |
| `Time/n_states_test` | Test time vs. `n_states` |
| `Time/VI_Taken_Iterations` | Number of Value Iteration sweeps actually performed before convergence |
| `Time/Epoch_time` | Total wall-clock time for one full epoch (train + validation) |
