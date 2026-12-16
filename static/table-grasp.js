'use strict';
(() => {
  const panel = document.getElementById('table-grasp-panel');
  const cancel = document.getElementById('table-grasp-cancel');
  const phase = document.getElementById('table-grasp-phase');
  const robot = document.getElementById('table-grasp-robot');
  const feedback = document.getElementById('table-grasp-feedback');
  const phases = {idle:'待开始',starting:'准备任务',delivery_endpoint:'核对搬运终点',preload:'加载抓取模型',
    standby:'检查部署服务',hold_pose:'保持当前姿态',
    navigation:'正在前往桌前',handoff:'已到桌前，正在切换部署姿态',connect:'正在连接机器人',inference:'正在推理抓取',
    hold:'正在停止并保持夹持',capture:'正在采集两路验收图像',qwen:'千问正在判断抓取结果',
    record_grasp_pose:'正在保存抓取姿势',carry_preparation:'正在准备搬运',
    carry_return_to_start:'双臂回到初始姿势',
    carry_lower_at_sides:'双臂下放到身体两侧',
    carry_level_head:'头部抬起平视',carry_retreat:'正在后退',
    return_to_normal:'正在切回正常步态并交接夹爪',delivery_navigation:'正常步态 · 正在前往搬运终点',
    open_grippers:'已到达终点，正在打开双夹爪',complete:'任务已结束',canceled:'任务已取消'};
  const movements = {starting:'目标已受理',pursuing:'行走中',blocked:'避障等待',navigating:'行走中',
    succeeded:'到达',finished:'完成',running:'执行中',paused:'暂停',failed:'失败',error:'失败',
    canceled:'取消',stopped:'停止',idle:'空闲'};
  const deployment = {waiting_feedback:'等待反馈',resetting:'复位中',ready:'部署就绪',holding:'保持姿态',
    running:'执行中',waiting_model:'等待模型',waiting_action:'等待策略动作',fault:'控制故障',exiting:'退出中'};
  const decisions = {skipped:'已跳过抓取与验收',success:'千问确认抓取成功',failed:'千问确认抓取失败',uncertain:'千问无法判定'};
  let latest = {}, online = false, pending = false;

  function render() {
    const state = latest;
    const showingAttempt = state.attempt && ['inference', 'hold', 'capture', 'qwen'].includes(state.stage);
    const replanning = state.stage === 'delivery_navigation' && state.delivery_retried && state.active && !state.error;
    const currentPhase = showingAttempt ? `第 ${state.attempt} 次 · ${phases[state.stage]}` :
      replanning ? '正在重试搬运导航' : phases[state.stage];
    phase.textContent = !online ? '状态连接中断' : state.error && state.stage !== 'canceled' ?
      `任务中断 · ${currentPhase || '待处理'}` : currentPhase || '待开始';
    const gaitName=state.gait?.name;
    const gait = gaitName === 'com.bxi.basic_actions/normal' ? '正常步态' :
      gaitName === 'com.bxi.model_deployment/deployment' ? '模型部署' : gaitName?.split('/').pop() || '等待反馈';
    robot.textContent = online ? [gait, deployment[state.robot?.phase],
      state.robot?.connection === 'connected' ? '机器人已连接' : null,
      state.stage === 'carry_retreat' && Number.isInteger(state.retreated_steps)
        ? `已确认落脚 ${state.retreated_steps} / ${state.retreat_steps} 步` : null,
      movements[state.nav],
      state.estop ? '导航急停' : null, state.manual ? '手柄接管' : null].filter(Boolean).join(' · ') : '等待实时数据';
    const verdict = decisions[state.decision];
    feedback.textContent = online ? [state.model_id ? `本轮模型 ${state.model_id}` : null,
      showingAttempt && state.active && verdict ? `上次验收 · ${verdict}` : verdict,
      state.error || state.unavailable || state.reason].filter(Boolean).join(' · ') : '';
    feedback.classList.toggle('table-grasp-error', Boolean(state.error || state.unavailable));
    const active = String(Boolean(state.active));
    if (panel.dataset.active !== active) {
      panel.dataset.active = active;
      renderDemoControls();
    }
    cancel.hidden = !state.active;
    cancel.disabled = !online || pending;
    panel.setAttribute('aria-busy', String(pending));
  }

  async function cancelTask() {
    pending = true; render();
    try {
      const session = await fetch('/api/session', {cache:'no-store'});
      if (!session.ok) throw Error('无法取得网页会话');
      const {token} = await session.json();
      const response = await fetch('/api/table-grasp', {method:'POST', headers:{'Content-Type':'application/json','X-CSRF-Token':token},
        body:JSON.stringify({action:'cancel'})});
      const data = await response.json();
      if (!response.ok) throw Error(data.error || '抓取请求未受理');
      latest = data;
    } catch (error) {
      latest = {...latest, error:error.message};
    } finally {pending = false; render();}
  }

  cancel.addEventListener('click', cancelTask);
  const stream = new EventSource('/api/table-grasp/stream');
  stream.onmessage = event => {latest = JSON.parse(event.data); online = true; render();};
  stream.onerror = () => {online = false; render();};
  render();
})();
