export function setupActInferencePanel(request, stopManualControls) {
  const el=id=>document.getElementById(id);
  const start=el('actInferenceStart'), stop=el('actInferenceStop'), status=el('actInferenceStatus');
  const model=el('actInferenceModel');
  let hardware={},busy=false,error='',modelSignature='';
  function render(){
    const running=!!hardware.actRun;
    const models=Array.isArray(hardware.actModels)?hardware.actModels:[];
    const signature=JSON.stringify(models);
    if(signature!==modelSignature){
      const previous=model.value;
      const escape=value=>String(value).replaceAll('&','&amp;').replaceAll('<','&lt;').replaceAll('>','&gt;').replaceAll('"','&quot;');
      model.innerHTML=models.map(item=>`<option value="${escape(item.id)}">${escape(item.label)}</option>`).join('');
      if(models.some(item=>item.id===previous))model.value=previous;
      else if(models.some(item=>item.id==='act-teleop-5000/checkpoints/005000/pretrained_model'))model.value='act-teleop-5000/checkpoints/005000/pretrained_model';
      modelSignature=signature;
    }
    model.disabled=running||busy||!models.length;
    if(!models.length)model.innerHTML='<option>未找到本地 ACT checkpoint</option>';
    start.hidden=running;
    stop.hidden=!running;
    start.disabled=busy||!models.length||!hardware.online||!hardware.connected||!hardware.owned||hardware.teleop||
      hardware.running||hardware.planning||!!hardware.stopWarning||!!hardware.deviceFaults?.length;
    stop.disabled=busy||!hardware.online||!hardware.owned;
    const clip=hardware.actRun?.clip;
    const clipNote=clip?.clips?.length?` · ${clip.clips.map(item=>`${item.joint}号限位`).join('、')}已钳位`:'';
    status.textContent=running
      ? (hardware.actRun.error||({
          loading:'正在加载本地 ACT 模型并连接双摄…',
          starting:'正在初始化 ACT 推理…',
          running:`ACT 正在推理和执行 · 队列 ${hardware.actRun.queued ?? 0} 步`,
          stopping:'正在停止 ACT…',
        }[hardware.actRun.phase]||'ACT 正在运行')+clipNote)
      : error||(hardware.connected
          ? `${models.find(item=>item.id===model.value)?.label||'本地ACT checkpoint'} · 前视与腕部图像 · 六轴动作`
          : '连接机械臂后直接运行本地 ACT 模型。');
  }
  async function run(op){
    busy=true;error='';render();
    if(op==='act_start')stopManualControls();
    try{await request(op,op==='act_start'?{model:model.value}:{});}
    catch(e){error=e.message;}
    finally{busy=false;render();}
  }
  start.addEventListener('click',()=>void run('act_start'));
  stop.addEventListener('click',()=>void run('act_stop'));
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
