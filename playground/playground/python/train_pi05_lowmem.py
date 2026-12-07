"""Run lerobot-train with the low-host-RAM pi0.5 loader patched in."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from lerobot.policies.pi05.configuration_pi05 import PI05Config  # noqa: F401  (registers pi05)
from lerobot.policies.pi05.modeling_pi05 import PI05Policy
from pi05_lowmem_loader import load_pi05_lowmem

PI05Policy.from_pretrained = classmethod(load_pi05_lowmem)

from lerobot.scripts.lerobot_train import main  # noqa: E402

if __name__ == "__main__":
    main()
