"""Low-host-RAM loader for the pi0.5 base checkpoint.

The stock ``PI05Policy.from_pretrained`` constructs a full fp32 model and then
loads the complete 14 GB safetensors file into a Python dict.  On a 15 GB host
that is killed by the OOM killer before training starts.

This loader instead:
1. builds the policy on the ``meta`` device (no storage),
2. materialises the bf16 parameters directly on the GPU,
3. recomputes the six non-persistent buffers,
4. streams the checkpoint tensor by tensor into the model, remapping the
   PaliGemma vision-tower keys used by the lerobot/pi05_base checkpoint.

It is imported by ``train_pi05_lowmem.py``; the normal ``lerobot-train`` path is
left untouched.
"""
from __future__ import annotations

import os
from pathlib import Path
import torch
from safetensors import safe_open


def _checkpoint_file(model_id: str | Path, **hub_kwargs) -> Path:
    root = Path(model_id).expanduser()
    if root.is_dir():
        single = root / "model.safetensors"
        if single.is_file():
            return single
        raise FileNotFoundError(f"{root} has no model.safetensors")
    from huggingface_hub import hf_hub_download

    return Path(hf_hub_download(repo_id=str(model_id), filename="model.safetensors", **hub_kwargs))


def _init_buffers(policy: torch.nn.Module) -> None:
    for name, buf in policy.named_buffers():
        if name.endswith("position_ids"):
            buf.copy_(torch.arange(buf.numel(), device=buf.device, dtype=buf.dtype).reshape(buf.shape))
        elif name.endswith("embed_scale"):
            module = policy.get_submodule(name.rsplit(".", 1)[0])
            buf.fill_(module.scalar_embed_scale)
        elif "rotary_emb.inv_freq" in name or "rotary_emb.original_inv_freq" in name:
            module = policy.get_submodule(name.rsplit(".", 1)[0])
            config = module.config
            base = config.rope_parameters["rope_theta"]
            dim = getattr(config, "head_dim", None) or config.hidden_size // config.num_attention_heads
            inv = 1.0 / (base ** (torch.arange(0, dim, 2, dtype=torch.float32) / dim))
            buf.copy_(inv.to(device=buf.device, dtype=buf.dtype))


def _load_stream(policy: torch.nn.Module, checkpoint: Path) -> tuple[int, list[str], list[str]]:
    params = dict(policy.named_parameters())
    buffers = dict(policy.named_buffers())
    loaded: set[str] = set()
    unexpected: list[str] = []
    with safe_open(str(checkpoint), framework="pt", device="cpu") as handle:
        for key in handle.keys():
            tensor = handle.get_tensor(key)
            fixed = policy._fix_pytorch_state_dict_keys({key: tensor}, policy.config)
            for new_key, value in fixed.items():
                if not new_key.startswith("model."):
                    new_key = f"model.{new_key}"
                # lerobot/pi05_base stores the SigLIP tower as
                # ``vision_tower.vision_model.*``; the current PI05 model uses
                # ``vision_tower.*``.
                new_key = new_key.replace(".vision_tower.vision_model.", ".vision_tower.")
                target = params.get(new_key)
                if target is None:
                    target = buffers.get(new_key)
                    if target is None:
                        unexpected.append(new_key)
                        continue
                    if tuple(target.shape) != tuple(value.shape):
                        unexpected.append(f"{new_key}: shape {tuple(value.shape)} != {tuple(target.shape)}")
                        continue
                    target.copy_(value.to(device=target.device, dtype=target.dtype))
                else:
                    if tuple(target.shape) != tuple(value.shape):
                        unexpected.append(f"{new_key}: shape {tuple(value.shape)} != {tuple(target.shape)}")
                        continue
                    target.data.copy_(value.to(device=target.device, dtype=target.dtype))
                loaded.add(new_key)
            del tensor
    missing = sorted(set(params) - loaded)
    return len(loaded), missing, unexpected


def load_pi05_lowmem(
    cls,
    pretrained_name_or_path,
    *,
    config=None,
    force_download=False,
    resume_download=None,
    proxies=None,
    token=None,
    cache_dir=None,
    local_files_only=False,
    revision=None,
    trust_remote_code=None,
    strict=True,
    **kwargs,
):
    """Drop-in replacement for ``PI05Policy.from_pretrained``."""
    if config is None:
        from lerobot.configs.policies import PreTrainedConfig

        config = PreTrainedConfig.from_pretrained(
            pretrained_name_or_path,
            force_download=force_download,
            resume_download=resume_download,
            proxies=proxies,
            token=token,
            cache_dir=cache_dir,
            local_files_only=local_files_only,
            revision=revision,
            trust_remote_code=bool(trust_remote_code),
            **kwargs,
        )
    target_device = config.device if config.device not in (None, "meta") else "cuda"
    checkpoint = _checkpoint_file(
        pretrained_name_or_path,
        force_download=force_download,
        token=token,
        cache_dir=cache_dir,
        revision=revision,
        local_files_only=local_files_only,
    )
    old_dtype = torch.get_default_dtype()
    try:
        torch.set_default_dtype(torch.bfloat16)
        config.dtype = torch.bfloat16
        config.device = "meta"
        with torch.device("meta"):
            policy = cls(config, **kwargs)
    finally:
        torch.set_default_dtype(old_dtype)
    policy.to_empty(device=target_device)
    _init_buffers(policy)
    loaded, missing, unexpected = _load_stream(policy, checkpoint)
    if missing:
        raise RuntimeError(
            f"pi0.5 low-memory loader left {len(missing)} parameters uninitialised; "
            f"first: {missing[:5]}"
        )
    if unexpected:
        print(f"pi0.5 low-memory loader: {len(unexpected)} unexpected checkpoint keys (first: {unexpected[:5]})")
    config.device = target_device
    policy.to(target_device)
    policy.eval()
    print(f"pi0.5 low-memory loader: loaded {loaded} tensors on {target_device}")
    return policy
