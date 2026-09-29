# visualize_reward_net.py
import re
from pathlib import Path

import torch
from torchview import draw_graph

from irl.dataloader.scenario_dataloader import ScenarioDataLoader
from irl.environmets.history_augmented_mdp import reward_input_dim
from irl.IRL_agent import MaximumEntropyDeepIRL, load_network_checkpoint
from irl.IRL_main import (
    initialize_reward_network,
    set_seed,
)

# adjust these imports to wherever they live in your project
from irl.utils import config


class _InputCaptured(BaseException):
    """BaseException so a broad `except Exception` inside validate() can't swallow it."""


def _detach_clone(obj):
    if torch.is_tensor(obj):
        return obj.detach().clone().cpu()
    if isinstance(obj, (list, tuple)):
        return type(obj)(_detach_clone(o) for o in obj)
    if isinstance(obj, dict):
        return {k: _detach_clone(v) for k, v in obj.items()}
    return obj


def capture_example_input(reward_net, dataloader, optimizer, discount):
    """Run validate() on the first test scenario and grab the first forward() call's inputs."""
    captured = {}

    def pre_hook(module, args, kwargs):
        captured["args"] = _detach_clone(args)
        captured["kwargs"] = _detach_clone(kwargs)
        raise _InputCaptured()

    handle = reward_net.register_forward_pre_hook(pre_hook, with_kwargs=True)
    try:
        with torch.no_grad():
            for scenario_item in dataloader.iterate_test(show_progress=False, source_filter=None):
                mdp = scenario_item.env
                maxent = MaximumEntropyDeepIRL(
                    mdp,
                    [],
                    reward_net,
                    optimizer,
                    None,
                    iterations=1,
                    current_epoch=0,
                    gamma=discount,
                )
                try:
                    maxent.validate()
                except _InputCaptured:
                    pass
                if "args" in captured:
                    break  # got it; otherwise try the next scenario (e.g. one was skipped)
    finally:
        handle.remove()

    if "args" not in captured:
        raise RuntimeError(
            "reward_net.forward() was never called during validate(). "
            "It probably calls another method (e.g. reward_net.get_reward / compute_reward); "
            "tell me the name or paste the relevant part of MaximumEntropyDeepIRL."
        )

    print("Captured forward inputs:")
    for i, a in enumerate(captured["args"]):
        print(f"  arg[{i}]: {tuple(a.shape) if torch.is_tensor(a) else type(a)}")
    for k, v in captured["kwargs"].items():
        print(f"  kwarg '{k}': {tuple(v.shape) if torch.is_tensor(v) else type(v)}")
    return captured["args"], captured["kwargs"]


class _KwargsWrapper(torch.nn.Module):
    """Used only when forward got a mix of positional and keyword args."""

    def __init__(self, net, n_args, kwarg_names):
        super().__init__()
        self.net, self.n_args, self.kwarg_names = net, n_args, list(kwarg_names)

    def forward(self, *tensors):
        args = tensors[: self.n_args]
        kwargs = dict(zip(self.kwarg_names, tensors[self.n_args :]))
        return self.net(*args, **kwargs)


def visualize_reward_net(
    model_path=None,
    out_dir="model_graphs",
    graph_name="reward_net",
    depth=3,
    expand_nested=True,
):
    # Same history-augmented config handling as run_test_only
    if model_path is not None:
        match = re.search(r"_HISTORY_(True|False)_DEPTH_(\d+)", model_path)
        if match is None:
            config.USE_HISTORY_AUGMENTED_MDP = False
            config.HISTORY_AUGMENTED_DEPTH = 1
        else:
            config.USE_HISTORY_AUGMENTED_MDP = match.group(1) == "True"
            config.HISTORY_AUGMENTED_DEPTH = int(match.group(2))

    set_seed(config.SEED)
    discount = config.DISCOUNT_FACTOR
    dataloader = ScenarioDataLoader(enable_cache=True, verbose=config.verbose)

    if model_path is not None:
        reward_net, optimizer, _ = load_network_checkpoint(model_path)
    else:
        _, reward_net = initialize_reward_network(dataloader, {}, reward_input_dim())
        optimizer = torch.optim.Adam(reward_net.parameters(), lr=config.LR)
    reward_net.eval()

    args, kwargs = capture_example_input(reward_net, dataloader, optimizer, discount)

    reward_net.cpu()
    model, input_data = reward_net, None
    if args and not kwargs:
        input_data = args  # tuple -> forward(*args)
    elif kwargs and not args:
        input_data = kwargs  # dict  -> forward(**kwargs)
    else:
        model = _KwargsWrapper(reward_net, len(args), kwargs.keys())
        input_data = (*args, *kwargs.values())

    Path(out_dir).mkdir(parents=True, exist_ok=True)
    graph = draw_graph(
        model,
        input_data=input_data,
        depth=depth,
        expand_nested=expand_nested,
        graph_name=graph_name,
        save_graph=True,
        directory=out_dir,
        filename=graph_name,
        device="cpu",
    )
    print(f"Saved to {Path(out_dir) / (graph_name + '.png')}")
    return graph


if __name__ == "__main__":
    visualize_reward_net(
        model_path="../../data/networks/0227_26.09.29:19:45:38_IRLagent_epoch0_transformer-42_HISTORY_True_DEPTH_15.pth",
        depth=2,
    )
