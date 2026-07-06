import time

import torch

from irl.dataloader import ScenarioDataLoader
from irl.environmets.history_augmented_mdp import maybe_wrap_with_history
from irl.IRL_agent import MaximumEntropyDeepIRL, load_network_checkpoint
from irl.IRL_main import create_writer, set_seed
from irl.utils import config


def compare_models(model_path_a, model_path_b, run_name=None, name_a="Model A", name_b="Model B"):
    """
    Load two reward network checkpoints and compare their decisions on the test set.
    Reports where they agree/disagree, which is more accurate, and compares reward networks.

    :param model_path_a: Path to first model checkpoint (.pth)
    :param model_path_b: Path to second model checkpoint (.pth)
    :param run_name: Optional tensorboard run name
    :param name_a: Display name for model A (used in print statements)
    :param name_b: Display name for model B (used in print statements)
    """
    import re
    from collections import defaultdict

    def extract_config_from_path(path):
        match = re.search(r"_HISTORY_(True|False)_DEPTH_(\d+)", path)
        if match is None:
            return False, 1
        return match.group(1) == "True", int(match.group(2))

    def setup_config_for_model(path):
        use_history, depth = extract_config_from_path(path)
        config.USE_HISTORY_AUGMENTED_MDP = use_history
        config.HISTORY_AUGMENTED_DEPTH = depth
        return use_history, depth

    verbose = config.verbose
    seed = config.SEED
    set_seed(seed)
    discount = config.DISCOUNT_FACTOR

    # --- Load both models ---
    print(f"Loading {name_a}...")
    use_history_a, depth_a = setup_config_for_model(model_path_a)
    reward_net_a, optimizer_a, epochs_a = load_network_checkpoint(model_path_a)
    reward_net_a.eval()

    print(f"Loading {name_b}...")
    use_history_b, depth_b = setup_config_for_model(model_path_b)
    reward_net_b, optimizer_b, epochs_b = load_network_checkpoint(model_path_b)
    reward_net_b.eval()

    if run_name is None:
        run_name = f"Compare_{name_a}_epoch{epochs_a}_vs_{name_b}_epoch{epochs_b}"
    writer = create_writer(run_name=run_name, use_mlflow=False)

    print(f"\n{name_a}: {model_path_a.split('/')[-1]}")
    print(f"  History: {use_history_a}, Depth: {depth_a}, Epochs: {epochs_a}")
    print(f"{name_b}: {model_path_b.split('/')[-1]}")
    print(f"  History: {use_history_b}, Depth: {depth_b}, Epochs: {epochs_b}")

    # --- Compare reward network architectures ---
    print("\n--- Reward Network Comparison ---")

    def describe_network(name, net):
        total_params = sum(p.numel() for p in net.parameters())
        trainable_params = sum(p.numel() for p in net.parameters() if p.requires_grad)
        print(f"  {name}: {net.__class__.__name__}, " f"total_params={total_params}, trainable={trainable_params}")
        for layer_name, param in net.named_parameters():
            print(
                f"    {layer_name}: shape={list(param.shape)}, "
                f"mean={param.data.mean():.4f}, std={param.data.std():.4f}"
            )

    describe_network(name_a, reward_net_a)
    describe_network(name_b, reward_net_b)

    # Weight similarity if architectures match
    params_a = dict(reward_net_a.named_parameters())
    params_b = dict(reward_net_b.named_parameters())
    shared_layers = set(params_a.keys()) & set(params_b.keys())
    if shared_layers:
        print(f"\n  Layer-wise weight differences ({name_a} vs {name_b}, shared layers):")
        for layer_name in sorted(shared_layers):
            if params_a[layer_name].shape == params_b[layer_name].shape:
                diff = (params_a[layer_name].data - params_b[layer_name].data).norm().item()
                cos_sim = torch.nn.functional.cosine_similarity(
                    params_a[layer_name].data.flatten().unsqueeze(0), params_b[layer_name].data.flatten().unsqueeze(0)
                ).item()
                print(f"    {layer_name}: L2_diff={diff:.4f}, cosine_sim={cos_sim:.4f}")
            else:
                print(
                    f"    {layer_name}: shape mismatch "
                    f"{list(params_a[layer_name].shape)} vs {list(params_b[layer_name].shape)}"
                )

    # --- Dataloader ---
    # set history to False to enforce base MDP creation — wrapping happens per model in the loop
    config.USE_HISTORY_AUGMENTED_MDP = False
    config.HISTORY_AUGMENTED_DEPTH = 1
    dataloader = ScenarioDataLoader(enable_cache=True, verbose=verbose)
    dataset_sizes = dataloader.get_sizes()

    # --- Per-scenario accumulators ---
    results = []

    both_correct = 0
    both_wrong = 0
    only_a_correct = 0
    only_b_correct = 0

    history_stats = {
        "a": {"split_diffs": [], "n_splits": 0, "total_base": 0, "total_aug": 0},
        "b": {"split_diffs": [], "n_splits": 0, "total_base": 0, "total_aug": 0},
    }

    test_phase_start = time.perf_counter()

    with torch.no_grad():
        for i_test, scenario_item in enumerate(dataloader.iterate_test(show_progress=True)):
            tic = time.perf_counter()

            # --- Run Model A ---
            config.USE_HISTORY_AUGMENTED_MDP = use_history_a
            config.HISTORY_AUGMENTED_DEPTH = depth_a
            mdp_a = maybe_wrap_with_history(scenario_item.env)

            irl_a = MaximumEntropyDeepIRL(
                mdp_a,
                [],
                reward_net=reward_net_a,
                optimizer=optimizer_a,
                scheduler=None,
                iterations=1,
                current_epoch=epochs_a,
                gamma=discount,
            )
            result_a = irl_a.validate()

            # --- Run Model B ---
            config.USE_HISTORY_AUGMENTED_MDP = use_history_b
            config.HISTORY_AUGMENTED_DEPTH = depth_b
            mdp_b = maybe_wrap_with_history(scenario_item.env)

            irl_b = MaximumEntropyDeepIRL(
                mdp_b,
                [],
                reward_net=reward_net_b,
                optimizer=optimizer_b,
                scheduler=None,
                iterations=1,
                current_epoch=epochs_b,
                gamma=discount,
            )
            result_b = irl_b.validate()

            # ── Attention weight logging (first 20 scenarios, then every 50th) ────────────
            ATTN_LOG_SCENARIOS = set(range(20)) | set(range(0, dataset_sizes["test"], 50))

            if i_test in ATTN_LOG_SCENARIOS:
                for net, mdp, uses_history, depth, name in [
                    (reward_net_a, mdp_a, use_history_a, depth_a, name_a),
                    (reward_net_b, mdp_b, use_history_b, depth_b, name_b),
                ]:
                    features = mdp.feature_matrix  # 3D if history, 2D if not
                    seq_len = (1 + depth) if uses_history else 1

                    attn = extract_attention_weights(net, features)
                    print_attention_summary(
                        attn,
                        seq_len=seq_len,
                        model_name=name,
                        writer=writer,
                        global_step=i_test,
                    )

            # --- Tally outcomes ---
            if result_a and result_b:
                both_correct += 1
                outcome = "both_correct"
            elif not result_a and not result_b:
                both_wrong += 1
                outcome = "both_wrong"
            elif result_a and not result_b:
                only_a_correct += 1
                outcome = f"only_{name_a}_correct"
            else:
                only_b_correct += 1
                outcome = f"only_{name_b}_correct"

            results.append(
                {
                    "scenario": i_test,
                    "result_a": result_a,
                    "result_b": result_b,
                    "outcome": outcome,
                }
            )

            log_index = i_test
            writer.add_scalar(f"Compare/result_{name_a}", result_a, log_index)
            writer.add_scalar(f"Compare/result_{name_b}", result_b, log_index)
            writer.add_scalar("Compare/agreement", int(result_a == result_b), log_index)
            writer.add_scalar("Time/per_scenario", time.perf_counter() - tic, log_index)

            # --- History diagnostics ---
            for label, mdp, uses_history, net, stats, name in [
                ("a", mdp_a, use_history_a, reward_net_a, history_stats["a"], name_a),
                ("b", mdp_b, use_history_b, reward_net_b, history_stats["b"], name_b),
            ]:
                if uses_history and hasattr(mdp, "_aug_keys"):
                    n_base = mdp.n_base_states
                    n_aug = mdp.n_states
                    stats["total_base"] += n_base
                    stats["total_aug"] += n_aug

                    base_to_aug = defaultdict(list)
                    for aug_idx, key in enumerate(mdp._aug_keys):
                        base_to_aug[key[0]].append(aug_idx)

                    rewards = net(mdp.feature_matrix).flatten()
                    scenario_max_diff = 0.0
                    scenario_has_split = False

                    for base_state, aug_indices in base_to_aug.items():
                        if len(aug_indices) > 1:
                            scenario_has_split = True
                            aug_rewards = [rewards[i].item() for i in aug_indices]
                            reward_diff = max(aug_rewards) - min(aug_rewards)
                            scenario_max_diff = max(scenario_max_diff, reward_diff)

                    if scenario_has_split:
                        stats["n_splits"] += 1
                        stats["split_diffs"].append(scenario_max_diff)
                        writer.add_scalar(f"History_{name}/max_reward_diff_split_states", scenario_max_diff, log_index)

                    writer.add_scalar(f"History_{name}/aug_minus_base", n_aug - n_base, log_index)

            # Reset config to base MDP for next dataloader iteration
            config.USE_HISTORY_AUGMENTED_MDP = False
            config.HISTORY_AUGMENTED_DEPTH = 1

    # --- Summary ---
    total = len(results)
    disagreement_outcomes = {f"only_{name_a}_correct", f"only_{name_b}_correct"}
    disagreement_scenarios = [r["scenario"] for r in results if r["outcome"] in disagreement_outcomes]

    print(f"\n{'='*50}")
    print(f"COMPARISON SUMMARY ({total} scenarios)")
    print(f"{'='*50}")
    print(f"  Both correct:          {both_correct:4d} / {total} ({100*both_correct/total:.1f}%)")
    print(f"  Both wrong:            {both_wrong:4d} / {total} ({100*both_wrong/total:.1f}%)")
    print(f"  Only {name_a} correct: {only_a_correct:4d} / {total} ({100*only_a_correct/total:.1f}%)")
    print(f"  Only {name_b} correct: {only_b_correct:4d} / {total} ({100*only_b_correct/total:.1f}%)")
    print(f"\n  {name_a} accuracy: {(both_correct + only_a_correct)/total:.3f}")
    print(f"  {name_b} accuracy: {(both_correct + only_b_correct)/total:.3f}")
    print(f"\n  Scenarios where models disagree: {len(disagreement_scenarios)}")
    print(f"  Scenario indices: {disagreement_scenarios[:20]}{'...' if len(disagreement_scenarios) > 20 else ''}")

    for label, stats, name in [("a", history_stats["a"], name_a), ("b", history_stats["b"], name_b)]:
        if stats["total_aug"] > 0:
            avg_diff = sum(stats["split_diffs"]) / max(len(stats["split_diffs"]), 1)
            print(f"\n  {name} history stats:")
            print(f"    Scenarios with split states: {stats['n_splits']}/{total}")
            print(f"    Avg max reward diff in split states: {avg_diff:.4f}")
            print(f"    Aug/base state ratio: {stats['total_aug']/max(stats['total_base'],1):.3f}")

    # --- Tensorboard summary scalars ---
    acc_a = (both_correct + only_a_correct) / total
    acc_b = (both_correct + only_b_correct) / total
    writer.add_scalar(f"Summary/accuracy_{name_a}", acc_a, 0)
    writer.add_scalar(f"Summary/accuracy_{name_b}", acc_b, 0)
    writer.add_scalar("Summary/both_correct_pct", both_correct / total, 0)
    writer.add_scalar("Summary/both_wrong_pct", both_wrong / total, 0)
    writer.add_scalar(f"Summary/only_{name_a}_correct_pct", only_a_correct / total, 0)
    writer.add_scalar(f"Summary/only_{name_b}_correct_pct", only_b_correct / total, 0)
    writer.add_scalar("Summary/disagreement_pct", len(disagreement_scenarios) / total, 0)

    hparams = {
        f"model_{name_a}": model_path_a.split("/")[-1],
        f"model_{name_b}": model_path_b.split("/")[-1],
        f"epochs_{name_a}": epochs_a,
        f"epochs_{name_b}": epochs_b,
        f"use_history_{name_a}": use_history_a,
        f"use_history_{name_b}": use_history_b,
        f"depth_{name_a}": depth_a,
        f"depth_{name_b}": depth_b,
        "seed": seed,
        "discount": discount,
        **dataset_sizes,
        "runtime_sec": time.perf_counter() - test_phase_start,
    }
    writer.add_hparams(
        hparams,
        metric_dict={
            f"Summary/accuracy_{name_a}": acc_a,
            f"Summary/accuracy_{name_b}": acc_b,
        },
    )
    writer.flush()
    return results


# ── Attention weight extraction ───────────────────────────────────────────────


def extract_attention_weights(net: torch.nn.Module, x: torch.Tensor) -> list[torch.Tensor]:
    """
    Run a manual forward pass through each TransformerEncoderLayer,
    calling self_attn directly with need_weights=True so we can capture
    the weights. This bypasses the internal F.multi_head_attention_forward
    call that ignores need_weights when patching self_attn.forward.

    Returns list of (batch, n_heads, seq_len, seq_len) tensors, one per layer.
    """
    if not hasattr(net, "transformer_encoder"):
        return []

    captured_weights = []

    with torch.no_grad():
        # Replicate TransformerRewardNetwork.forward up to the encoder
        if x.dim() == 1:
            x = x.unsqueeze(0).unsqueeze(0)
        elif x.dim() == 2:
            x = x.unsqueeze(1)
        # x is now (batch, seq_len, n_features)

        x = net.input_projection(x)  # (batch, seq_len, d_model)

        if net.use_positional_encoding:
            seq_len = x.size(1)
            positions = torch.arange(seq_len, device=x.device)
            x = x + net.pos_embedding(positions)

        # Manually step through each encoder layer
        for layer in net.transformer_encoder.layers:
            # Call self_attn directly — this is the only way to pass
            # need_weights=True and actually get weights back
            attn_out, attn_weights = layer.self_attn(
                x,
                x,
                x,
                need_weights=True,
                average_attn_weights=False,  # keep per-head: (batch, n_heads, seq, seq)
            )
            captured_weights.append(attn_weights.detach().cpu())

            # Now complete the rest of the layer manually
            # (mirrors TransformerEncoderLayer.forward with norm_first=True)
            if layer.norm_first:
                x = x + layer.dropout1(attn_out)
                x = layer.norm1(x)
                x = x + layer.dropout2(layer.linear2(layer.dropout(layer.activation(layer.linear1(x)))))
                x = layer.norm2(x)
            else:
                x = layer.norm1(x + layer.dropout1(attn_out))
                x = layer.norm2(x + layer.dropout2(layer.linear2(layer.dropout(layer.activation(layer.linear1(x))))))

    return captured_weights


def print_attention_summary(
    attn_weights_list: list,
    seq_len: int,
    model_name: str,
    writer=None,
    global_step: int = 0,
):
    """
    Print per-layer mean attention matrices and log key scalars to TensorBoard.

    attn_weights_list: output of extract_attention_weights()
                       each entry: (batch, n_heads, seq_len, seq_len)
    """
    token_names = ["current"] + [f"prev_{i}" for i in range(1, seq_len)]
    col_w = 9

    print(f"\n  [{model_name}] Attention weights (mean over batch and heads):")

    for layer_idx, weights in enumerate(attn_weights_list):
        if weights is None:
            print(f"    Layer {layer_idx}: no weights captured")
            continue

        # (batch, n_heads, seq_len, seq_len) → (seq_len, seq_len)
        mean_w = weights.mean(dim=(0, 1))

        # Header row
        header = " " * 10 + "  ".join(f"{n:>{col_w}}" for n in token_names)
        print(f"\n    Layer {layer_idx} — row = query token, col = key token")
        print(f"    {header}")

        for i, row_name in enumerate(token_names):
            row_vals = "  ".join(f"{mean_w[i, j].item():{col_w}.4f}" for j in range(seq_len))
            print(f"    {row_name:>9}: {row_vals}")

        # Per-head breakdown (useful to spot specialised heads)
        n_heads = weights.shape[1]
        if seq_len > 1:
            per_head = weights.mean(dim=0)  # (n_heads, seq_len, seq_len)
            print("    Per-head weight from 'current' → history tokens:")
            for h in range(n_heads):
                history_w = per_head[h, 0, 1:].tolist()
                bars = " | ".join(f"prev_{j+1}: {'█' * int(w * 20):.<20} {w:.3f}" for j, w in enumerate(history_w))
                print(f"      head {h}: {bars}")

        # Key summary scalar: how much does the current-state token attend to history?
        if seq_len > 1:
            self_w = mean_w[0, 0].item()
            hist_w = mean_w[0, 1:].sum().item()
            print(f"\n    → current state attends: {self_w:.1%} to itself, {hist_w:.1%} to history")

            if writer is not None:
                writer.add_scalar(f"Attention_{model_name}/layer{layer_idx}_current_self", self_w, global_step)
                writer.add_scalar(f"Attention_{model_name}/layer{layer_idx}_current_to_history", hist_w, global_step)
                for j in range(1, seq_len):
                    writer.add_scalar(
                        f"Attention_{model_name}/layer{layer_idx}_current_to_prev{j}",
                        mean_w[0, j].item(),
                        global_step,
                    )


if __name__ == "__main__":
    model_without_history = "26.07.05:19:25:35_IRLagent_epoch5_transformer-1_HISTORY_False_DEPTH_10.pth"
    model_with_history = "26.07.05:20:13:24_IRLagent_epoch1_transformer-1_HISTORY_True_DEPTH_10.pth"
    model_path_without_history = f"../../data/networks/{model_without_history}"
    model_path_with_history = f"../../data/networks/{model_with_history}"

    compare_models(
        model_path_without_history,
        model_path_with_history,
        run_name=f"TestOnly_{model_without_history}vs{model_with_history}",
        name_a="Baseline",
        name_b="History_k10",
    )
