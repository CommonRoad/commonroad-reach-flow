"""
Retroactive MLflow import from a TensorBoard run + matching .pth checkpoints.

Usage:
    python retroactive_mlflow_import.py \
        --tb_run_dir /path/to/runs/Transformer_IRL/20231225_Seed42_GIT_abc1234 \
        --checkpoints_dir /path/to/data/networks \
        --experiment_name Transformer_IRL
"""

import re
from pathlib import Path

from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

import mlflow
import mlflow.pytorch
from irl.IRL_agent import load_network_checkpoint
from irl.utils import config


def read_tb_scalars(tb_run_dir: str) -> dict[str, list[tuple[int, float]]]:
    """
    Read all scalar tags from a TensorBoard event directory.
    Returns {tag: [(step, value), ...]}
    """
    acc = EventAccumulator(tb_run_dir)
    acc.Reload()
    tags = acc.Tags().get("scalars", [])
    return {tag: [(e.step, e.value) for e in acc.Scalars(tag)] for tag in tags}


def find_checkpoints(checkpoints_dir: str, run_timestamp: str, seed: str) -> list[Path]:
    ckpt_re = re.compile(r"^(?P<timestamp>[\d.]+:[\d:]+)_IRLagent_epoch(?P<epoch>\d+)_transformer-(?P<seed>\d+)")

    candidates = []
    for p in Path(checkpoints_dir).glob("*.pth"):
        m = ckpt_re.match(p.name)
        if not m:
            continue
        if m.group("timestamp") == run_timestamp and m.group("seed") == seed.replace("Seed", ""):
            candidates.append(p)

    def epoch_key(p: Path) -> int:
        m = ckpt_re.match(p.name)
        return int(m.group("epoch")) if m else -1

    return sorted(candidates, key=epoch_key)


def import_run(tb_run_dir: str, checkpoints_dir: str, experiment_name: str):
    run_name = Path(tb_run_dir).name
    print(f"Importing TB run: {run_name}")

    # ── Read TensorBoard scalars ──────────────────────────────────────────────
    scalars = read_tb_scalars(tb_run_dir)
    if not scalars:
        print("  No scalars found — check the path.")
        return

    # ── Try to extract timestamp from run name to match checkpoints ───────────
    # run names look like: 20231225:22:38:05_Seed42_GIT_abc1234
    RUN_RE = re.compile(r"^(?P<timestamp>[\d.]+:[\d:]+)_(?P<seed>Seed\d+)")

    m = RUN_RE.match(run_name)
    if not m:
        raise ValueError(f"Cannot parse run name: {run_name}")

    run_timestamp = m.group("timestamp")
    run_seed = m.group("seed")

    checkpoints = find_checkpoints(checkpoints_dir, run_timestamp, run_seed)
    print(f"  Found {len(checkpoints)} checkpoint(s): {[p.name for p in checkpoints]}")

    # ── Start MLflow run ──────────────────────────────────────────────────────
    mlflow.set_tracking_uri(getattr(config, "MLFLOW_TRACKING_URI", "file:../../../mlflow"))
    mlflow.set_experiment(experiment_name)

    with mlflow.start_run(run_name=f"{run_name}"):
        mlflow.set_tag("retroactive_import", "true")
        mlflow.set_tag("source_tb_run", run_name)
        mlflow.set_tag("tb_run_dir", str(tb_run_dir))

        # ── Replay all scalars into MLflow ────────────────────────────────────
        print(f"  Logging {len(scalars)} scalar tags...")
        accepted_tags = ["Validation/Percentage_Expert_Trajectory_Found", "Optimizer/effective_lr_collapsed"]
        best_score = -1.0
        best_step = 0
        for tag, events in scalars.items():
            if tag in accepted_tags:
                for step, value in events:
                    if tag == "Validation/Percentage_Expert_Trajectory_Found" and value >= best_score:
                        best_score = value
                        best_step = step
                    mlflow.log_metric(tag, value, step=step)
            if tag == "Test/Percentage_Expert_Trajectory_Found":
                for _, value in events:
                    mlflow.log_metric(tag, value)
                    break
        # ── Log each checkpoint as an artifact ────
        best_checkpoint_path = None
        for ckpt_path in checkpoints:
            print(f"  Logging checkpoint: {ckpt_path.name}")
            mlflow.log_artifact(str(ckpt_path), artifact_path="checkpoints")
            if f"_epoch{best_step}_transformer-1.pth" in ckpt_path.name:
                best_checkpoint_path = ckpt_path
                print(f"  Found best checkpoint: {ckpt_path.name}")

        # ── Log best checkpoint as model ────
        if best_checkpoint_path:
            try:
                reward_net, _, trained_epochs = load_network_checkpoint(str(best_checkpoint_path))
                reward_net.eval()
                mlflow.pytorch.log_model(
                    reward_net,
                    artifact_path="final_model",
                )
            except Exception as e:
                print(f"    Could not load checkpoint as model: {e}")

    print(f"  Done: {run_name}")


if __name__ == "__main__":
    runs_root = Path("../../../runs/Transformer_IRL")
    checkpoint_dir = "../../../data/networks"
    experiment_name = "Transformer_IRL"

    # Find all TensorBoard run directories
    run_dirs = sorted(
        d
        for d in runs_root.iterdir()
        if d.is_dir() and any(f.name.startswith("events.out.tfevents") for f in d.iterdir())
    )

    print(f"Found {len(run_dirs)} TensorBoard runs:")
    for run_dir in run_dirs:
        print(f"  - {run_dir.name}")

    print("\nStarting import...\n")

    for run_dir in run_dirs:
        try:
            import_run(str(run_dir), checkpoint_dir, experiment_name)
        except Exception as e:
            print(f"Failed to import {run_dir.name}: {e}")
