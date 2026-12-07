"""Run the trained local LeRobot ACT policy and return its official action chunks."""
import base64
from io import BytesIO
import json
from pathlib import Path
import sys

import os

import numpy as np
from PIL import Image
import torch

from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors

CAMERAS = ('observation.images.front', 'observation.images.wrist')
STATE = 'observation.state'
# The teleoperation dataset used to train these checkpoints was recorded at 25 FPS.
# One action per 40 ms matches the training/eval control rate; the web server
# ticks at 60 Hz, which would otherwise replay the action chunk 2.4x too fast.
ACTION_FPS = float(os.environ.get('GENKI_ACT_ACTION_FPS', '25'))


class ActInference:
    def __init__(self, checkpoint):
        path=Path(checkpoint).expanduser().resolve()
        cfg=PreTrainedConfig.from_pretrained(path,local_files_only=True)
        if cfg.type!='act' or set(cfg.image_features)!=set(CAMERAS):
            raise ValueError('ACT checkpoint must include both trained cameras')
        if cfg.input_features[STATE].shape!=(6,) or cfg.output_features['action'].shape!=(6,):
            raise ValueError('ACT checkpoint must use six-joint state and actions')
        cfg.device='cuda' if torch.cuda.is_available() else 'cpu'
        cfg.pretrained_backbone_weights=None
        self.policy=ACTPolicy.from_pretrained(path,config=cfg,local_files_only=True).eval()
        self.pre,self.post=make_pre_post_processors(
            cfg,pretrained_path=path,preprocessor_overrides={'device_processor':{'device':cfg.device}})
        self.device=cfg.device
        self.latest_frame_time=0

    @torch.inference_mode()
    def predict_chunk(self, message):
        stamps=message['timestamps_ms']
        camera_time=(stamps['front']+stamps['wrist'])/2
        if max(stamps.values())-min(stamps.values())>40:
            raise ValueError('双摄画面不同步，ACT 已停止')
        # The action loop runs at 25 FPS, the cameras also at 25 FPS, so the
        # same camera pair is occasionally sent twice. Its midpoint can also
        # jitter a few milliseconds backwards. Only a large rewind (a broken
        # stream) is a real fault; equality and small jitter are normal.
        if camera_time < self.latest_frame_time - 250:
            raise ValueError(f'双摄时间戳大幅倒退，ACT 已停止：{camera_time:.0f} < {self.latest_frame_time:.0f}')
        state=np.asarray(message['state'],dtype=np.float32)
        if state.shape!=(6,) or not np.isfinite(state).all():
            raise ValueError(f'六轴状态无效，ACT 已停止：{message.get("state")!r}')
        batch={STATE:torch.from_numpy(state)}
        for key in CAMERAS:
            view=key.rsplit('.',1)[1]
            with Image.open(BytesIO(base64.b64decode(message[view],validate=True))) as image:
                expected_size=(640,480) if view=='front' else (480,640)
                if image.size!=expected_size:
                    raise ValueError(f'ACT {view} 相机图像尺寸无效：{image.size}，预期 {expected_size}')
                array=np.array(image.convert('RGB'))
            batch[key]=torch.from_numpy(array).permute(2,0,1).float().div_(255)
        frame_at=message['frame_at']
        state_at=message['state_at']
        # frame_at is the midpoint of the two camera timestamps. The pair may
        # legitimately be up to 40 ms apart, so only require the midpoint to
        # lie inside the pair; comparing it to max(timestamps) within 2 ms
        # rejected every real multi-camera frame.
        low, high = min(stamps.values()), max(stamps.values())
        if not low - 2 <= frame_at <= high + 2:
            raise ValueError('双摄画面与时间戳不匹配')
        prepared=self.pre(batch)
        # select_action keeps a 100-step queue internally. Only the call that
        # fills that queue has a fresh camera/state pair; later dequeued actions
        # are intentionally old and must not be rejected by the 500 ms check.
        fresh=len(self.policy._action_queue)==0
        action=self.post(self.policy.select_action(prepared))
        if action.ndim!=2 or action.shape!=(1,6) or not torch.isfinite(action).all():
            raise ValueError('ACT 返回的六轴动作无效')
        self.latest_frame_time=max(self.latest_frame_time,camera_time)
        return {
            'actions':[action[0].cpu().numpy().astype(float).tolist()],
            'frame_at':frame_at,
            'state_at':state_at,
            'fresh':fresh,
        }


def main():
    if len(sys.argv)!=2:raise ValueError('usage: act_inference.py CHECKPOINT')
    model=ActInference(sys.argv[1])
    print(json.dumps({'ready':True,'device':model.device,'chunkSize':model.policy.config.chunk_size,
                      'nActionSteps':model.policy.config.n_action_steps,'actionFps':ACTION_FPS}),flush=True)
    for line in sys.stdin:
        try:
            message=json.loads(line)
            if message.get('reset'):
                model.policy.reset()
                result={'reset':True}
            else:
                result={'sequence':message['sequence'],**model.predict_chunk(message)}
        except Exception as error:
            result={'error':str(error)}
        print(json.dumps(result,allow_nan=False),flush=True)


if __name__=='__main__':
    try:main()
    except Exception as error:
        sys.exit(f'ACT load failed: {error}')
