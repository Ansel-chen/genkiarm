#!/usr/bin/env python3
"""Create a local pi0.5 checkpoint view with the tokenizer path rewritten.

The official ``lerobot/pi05_base`` preprocessor names the PaliGemma tokenizer by
its Hub repo id.  This helper copies the small metadata files, symlinks the
14 GB weights (no duplicate), and points the tokenizer step at a local directory
so offline training works.
"""
import argparse
import json
import os
from pathlib import Path
import shutil


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, required=True, help="pi05_base directory")
    parser.add_argument("--tokenizer", type=Path, required=True, help="pi05_tokenizer directory")
    parser.add_argument("--output", type=Path, required=True, help="derived checkpoint directory")
    args = parser.parse_args()
    base = args.base.expanduser().resolve()
    tokenizer = args.tokenizer.expanduser().resolve()
    output = args.output.expanduser().resolve()
    if not (base / "model.safetensors").is_file():
        raise SystemExit(f"missing {base / 'model.safetensors'}")
    if not (tokenizer / "tokenizer.json").is_file():
        raise SystemExit(f"missing {tokenizer / 'tokenizer.json'}")
    output.mkdir(parents=True, exist_ok=True)
    for name in ("config.json", "policy_preprocessor.json", "policy_postprocessor.json", "README.md"):
        source = base / name
        if source.is_file():
            shutil.copy2(source, output / name)
    link = output / "model.safetensors"
    if link.is_symlink() or link.exists():
        link.unlink()
    link.symlink_to(base / "model.safetensors")
    preprocessor = output / "policy_preprocessor.json"
    config = json.loads(preprocessor.read_text())
    changed = 0
    for step in config.get("steps", []):
        step_config = step.get("config", {})
        if step_config.get("tokenizer_name") == "google/paligemma-3b-pt-224":
            step_config["tokenizer_name"] = str(tokenizer)
            changed += 1
    preprocessor.write_text(json.dumps(config, ensure_ascii=False, indent=2) + "\n")
    print(f"created {output}")
    print(f"tokenizer_name -> {tokenizer} ({changed} step)")


if __name__ == "__main__":
    main()
