"""Run the local pi0.5 LoRA policy and return its official action chunks."""
import base64
from io import BytesIO
import json
import os
from pathlib import Path
import sys

import numpy as np
from PIL import Image
import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))

from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.pi05.configuration_pi05 import PI05Config
from lerobot.policies.pi05.modeling_pi05 import PI05Policy
from peft import PeftModel
from pi05_lowmem_loader import load_pi05_lowmem

CAMERAS = ('observation.images.front', 'observation.images.wrist')
STATE = 'observation.state'
ACTION_FPS = float(os.environ.get('GENKI_PI05_ACTION_FPS', '25'))
DEFAULT_TASK = os.environ.get('GENKI_PI05_TASK', 'u盘放入盒中')


class Pi05Inference:
    def __init__(self, checkpoint):
        path = Path(checkpoint).expanduser().resolve()
        cfg = PI05Config.from_pretrained(path, local_files_only=True)
        if cfg.type != 'pi05':
            raise ValueError('checkpoint is not pi0.5')
        adapter_path = path / 'adapter_config.json'
        if not adapter_path.is_file():
            raise ValueError('pi0.5 checkpoint is missing adapter_config.json')
        adapter = json.loads(adapter_path.read_text())
        base_path = os.environ.get('GENKI_PI05_BASE') or adapter.get('base_model_name_or_path')
        if not base_path:
            base_path = str(Path(__file__).resolve().parents[1] / 'teaching_recordings' / 'pi05_base_local')
        base_path = Path(base_path).expanduser().resolve()
        if not (base_path / 'model.safetensors').is_file():
            raise ValueError(f'pi0.5 base model not found: {base_path}')
        cfg.device = 'cuda' if torch.cuda.is_available() else 'cpu'
        cfg.dtype = torch.bfloat16
        cfg.pretrained_path = str(base_path)
        base_policy = load_pi05_lowmem(PI05Policy, str(base_path), config=cfg, local_files_only=True)
        self.policy = PeftModel.from_pretrained(base_policy, path, is_trainable=False).eval()
        self.pre, self.post = make_pre_post_processors(
            cfg, pretrained_path=path,
            preprocessor_overrides={'device_processor': {'device': cfg.device}})
        self.device = cfg.device
        self.latest_frame_time = 0
        self.task = DEFAULT_TASK

    @torch.inference_mode()
    def predict_chunk(self, message):
        stamps = message['timestamps_ms']
        camera_time = (stamps['front'] + stamps['wrist']) / 2
        if max(stamps.values()) - min(stamps.values()) > 40:
            raise ValueError('双摄画面不同步，pi0.5 已停止')
        if camera_time < self.latest_frame_time - 250:
            raise ValueError(f'双摄时间戳大幅倒退，pi0.5 已停止：{camera_time:.0f} < {self.latest_frame_time:.0f}')
        state = np.asarray(message['state'], dtype=np.float32)
        if state.shape != (6,) or not np.isfinite(state).all():
            raise ValueError(f'六轴状态无效，pi0.5 已停止：{message.get("state")!r}')
        task = message.get('task') or self.task
        if not isinstance(task, str) or not task.strip():
            raise ValueError('pi0.5 缺少任务描述')
        self.task = task.strip()
        batch = {STATE: torch.from_numpy(state), 'task': self.task}
        for key in CAMERAS:
            view = key.rsplit('.', 1)[1]
            with Image.open(BytesIO(base64.b64decode(message[view], validate=True))) as image:
                expected_size = (640, 480) if view == 'front' else (480, 640)
                if image.size != expected_size:
                    raise ValueError(f'pi0.5 {view} 相机图像尺寸无效：{image.size}，预期 {expected_size}')
                array = np.array(image.convert('RGB'))
            batch[key] = torch.from_numpy(array).permute(2, 0, 1).float().div_(255)
        frame_at = message['frame_at']
        state_at = message['state_at']
        low, high = min(stamps.values()), max(stamps.values())
        if not low - 2 <= frame_at <= high + 2:
            raise ValueError('双摄画面与时间戳不匹配')
        prepared = self.pre(batch)
        queue = getattr(self.policy, '_action_queue', None)
        fresh = queue is None or len(queue) == 0
        with torch.autocast('cuda', dtype=torch.bfloat16):
            action = self.policy.select_action(prepared)
        action = self.post(action)
        if action.ndim == 1:
            action = action.unsqueeze(0)
        if action.ndim != 2 or action.shape[1] != 6 or not torch.isfinite(action).all():
            raise ValueError('pi0.5 返回的六轴动作无效')
        self.latest_frame_time = max(self.latest_frame_time, camera_time)
        return {
            'actions': [action[0].cpu().numpy().astype(float).tolist()],
            'frame_at': frame_at,
            'state_at': state_at,
            'fresh': fresh,
        }

    def reset(self):
        self.policy.reset()
        self.latest_frame_time = 0


def main():
    if len(sys.argv) != 2:
        raise ValueError('usage: pi05_inference.py CHECKPOINT')
    model = Pi05Inference(sys.argv[1])
    print(json.dumps({
        'ready': True,
        'family': 'pi05',
        'device': model.device,
        'chunkSize': model.policy.config.chunk_size,
        'nActionSteps': model.policy.config.n_action_steps,
        'actionFps': ACTION_FPS,
    }), flush=True)
    for line in sys.stdin:
        try:
            message = json.loads(line)
            if message.get('reset'):
                model.reset()
                result = {'reset': True}
            else:
                result = {'sequence': message['sequence'], **model.predict_chunk(message)}
        except Exception as error:
            result = {'error': str(error)}
        print(json.dumps(result, allow_nan=False), flush=True)


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        sys.exit(f'pi0.5 load failed: {error}')
