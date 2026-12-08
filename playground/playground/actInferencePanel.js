export function setupActInferencePanel(request, stopManualControls) {
  const el=id=>document.getElementById(id);
  const start=el('actInferenceStart'), stop=el('actInferenceStop'), close=el('actInferenceClose'), status=el('actInferenceStatus');
  const model=el('actInferenceModel'), task=el('actInferenceTask'), taskRow=el('actInferenceTaskRow');
  const views=el('actInferenceViews'), front=el('actInferenceFront'), wrist=el('actInferenceWrist');
  const cameraStatus=el('actInferenceCameraStatus');
  let hardware={},busy=false,error='',modelSignature='';
  function updateImage(img,view,camera){
    const frame=String(camera.frame);
    if(img.dataset.frame===frame)return;
    // Keep at most one pending image request; a new frame will be fetched later.
    if(img.complete===false&&img.getAttribute('src'))return;
    img.dataset.frame=frame;
    img.src=`/teaching-preview.jpg?kind=act&view=${view}&token=${encodeURIComponent(camera.token)}&frame=${frame}`;
  }
  function render(){
    const running=!!hardware.actRun;
    const models=Array.isArray(hardware.actModels)?hardware.actModels:[];
    const signature=JSON.stringify(models);
    if(signature!==modelSignature){
      const previous=model.value;
      const escape=value=>String(value).replaceAll('&','&amp;').replaceAll('<','&lt;').replaceAll('>','&gt;').replaceAll('"','&quot;');
      model.innerHTML=models.map(item=>`<option value="${escape(item.id)}">${escape(item.label)}</option>`).join('');
      if(models.some(item=>item.id===previous))model.value=previous;
      else if(models.some(item=>item.id==='pi05-lora-multi-25k/checkpoints/024000/pretrained_model'))model.value='pi05-lora-multi-25k/checkpoints/024000/pretrained_model';
      else if(models.some(item=>item.id==='act-teleop-5000/checkpoints/005000/pretrained_model'))model.value='act-teleop-5000/checkpoints/005000/pretrained_model';
      modelSignature=signature;
    }
    model.disabled=running||busy||!models.length;
    const selected=models.find(item=>item.id===model.value);
    if(taskRow){
      taskRow.hidden=selected?.family!=='pi05';
      if(task)task.disabled=running||busy;
    }
    if(!models.length)model.innerHTML='<option>未找到本地模型</option>';
    start.hidden=running;
    stop.hidden=!running;
    close.hidden=running||!hardware.actWarm;
    close.disabled=busy;
    start.textContent=hardware.actReady?'开始推理（复用已加载模型）':'开始推理并运行';
    start.disabled=busy||!models.length||!hardware.online||!hardware.connected||!hardware.owned||hardware.teleop||
      hardware.running||hardware.planning||!!hardware.stopWarning||!!hardware.deviceFaults?.length;
    stop.disabled=busy||!hardware.online||!hardware.owned;
    const camera=hardware.actCamera;
    if(camera?.ready){
      views.hidden=false;
      updateImage(front,'front',camera);
      updateImage(wrist,'wrist',camera);
      cameraStatus.textContent=`推理相机 · ${camera.fps} FPS${hardware.actReady?' · 模型已加载':''}`;
    }else if(hardware.actWarm){
      views.hidden=false;
      cameraStatus.textContent=hardware.actReady?'模型已加载，等待相机画面…':'正在加载模型并连接双摄…';
    }else{
      views.hidden=true;
      for(const img of [front,wrist]){img.removeAttribute('src');img.dataset.frame='';}
      cameraStatus.textContent='推理相机未启动。';
    }
    const clip=hardware.actRun?.clip;
    const clipNote=clip?.clips?.length?` · ${clip.clips.map(item=>`${item.joint}号限位`).join('、')}已钳位`:'';
    status.textContent=running
      ? (hardware.actRun.error||({
          loading:'正在加载本地 ACT 模型并连接双摄…',
          starting:'正在初始化 ACT 推理…',
          running:`模型正在推理和执行 · 队列 ${hardware.actRun.queued ?? 0} 步`,
          stopping:'正在停止推理…',
        }[hardware.actRun.phase]||'模型正在运行')+clipNote)
      : error||(hardware.connected
          ? `${models.find(item=>item.id===model.value)?.label||'本地ACT checkpoint'} · ${hardware.actReady?'模型已加载，可直接开始':(hardware.actWarm?'模型加载中…':'前视与腕部图像 · 六轴动作')}`
          : '连接机械臂后直接运行本地 ACT 模型。');
  }
  async function run(op){
    const selected=(Array.isArray(hardware.actModels)?hardware.actModels:[]).find(item=>item.id===model.value);
    busy=true;error='';render();
    if(op==='act_start')stopManualControls();
    try{await request(op,op==='act_start'?{model:model.value,...(selected?.family==='pi05'?{task:task?.value||'u盘放入盒中'}:{})}:{});}
    catch(e){error=e.message;}
    finally{busy=false;render();}
  }
  model.addEventListener('change',render);
  start.addEventListener('click',()=>void run('act_start'));
  stop.addEventListener('click',()=>void run('act_stop'));
  close.addEventListener('click',()=>void run('act_release'));
  return {
    update(state){hardware=state;render();},
    receive(message){
      if(message.phase==='stopped'){
        if(message.message&&message.message!=='ACT 推理已停止')error=message.message;
        hardware={...hardware,actRun:null};
      }
      render();
    },
    disconnected(){hardware={};error='网页连接已断开，ACT 已停止。';render();},
  };
}
