'use strict';
const demoTask = (() => {
  const phases = {idle:'待开始',starting:'正在准备演示',scanning:'正在扫描小桌',delivery_endpoint:'核对搬运终点',
    standby:'检查推理服务器',hold_pose:'保持当前姿态',
    navigation:'正在前往桌前',table_approach:'已对齐，正在接近小桌',handoff:'已到桌前，正在切换部署姿态',connect:'正在连接机器人',
    prompt:'模型正在思考',inference:'正在推理抓取',
    hold:'正在停止并保持夹持',
    carry_preparation:'正在准备搬运',
    carry_return_to_start:'双臂回到初始姿势',
    carry_retract_hands:'双手向后收回 10 厘米',
    carry_lower_and_level:'双臂下放、头部回平',carry_lower_at_sides:'双臂下放到身体两侧',
    carry_level_head:'头部抬起平视',carry_retreat:'正在后退',
    return_to_normal:'正在切回正常步态并交接夹爪',delivery_navigation:'正常步态 · 正在前往搬运终点',
    cancel_recovery:'正在终止抓取并复位',stop_gripper_control:'正在停止夹爪控制',complete:'演示完成',canceled:'演示已取消'};
  const movements = {starting:'目标已受理',pursuing:'行走中',blocked:'避障等待',navigating:'行走中',
    succeeded:'到达',finished:'完成',running:'执行中',paused:'暂停',failed:'失败',error:'失败',
    canceled:'取消',stopped:'停止',idle:'空闲'};
  let latest = {}, online = false, pending = false, error = '';
  let currentId = null;

  function update(task) {
    latest = task;
    const model = task.model;
    $('demo-model-state').textContent = model?.state === 'ready' ? '模型已就绪' :
      ['unloaded','loading'].includes(model?.state) ? '已连接' : '';
    $('demo-model-name').textContent = model?.model_name || '';
    $('demo-model-message').textContent = task.unavailable || '';
    if (task.active) currentId = task.task_id;
    renderDemoControls();
  }

  function status() {
    const task = latest;
    if (pending) return [task.active ? '正在结束演示' : '正在启动演示'];
    if (error) return ['操作失败', error, 'error'];
    if (!online) return ['正在连接演示服务'];
    if (!task.active && task.unavailable) return [task.unavailable];
    if (!task.active && (!currentId || task.task_id !== currentId)) return null;
    const phase = phases[task.stage] || '正在执行演示';
    if (task.gripper_stop_error) return ['夹爪停止未确认', task.gripper_stop_error, 'error'];
    if (task.stage === 'canceled' && task.normal_confirmed) return [phase, '已收臂并切回正常步态'];
    if (task.stage === 'canceled') return [phase, task.gripper_stopped ? '夹爪控制已停止' : ''];
    if (task.error) return ['演示中断', task.error, 'error'];
    if (task.approach_warning && ['handoff','connect','prompt'].includes(task.stage)) {
      return [phase, task.approach_warning];
    }
    if (task.stage === 'inference') {
      const count = task.wrist ? ` · ${task.wrist === 'left' ? '左夹爪' : '右夹爪'}反馈验收` : '';
      return [phase + count, task.policy_task];
    }
    if (task.stage === 'complete') return [phase, task.delivery_status === 'arrived' && task.gripper_stopped ? '已到达搬运终点，夹爪控制已停止' : '', 'ready'];
    if (task.stage === 'scanning') {
      return [phase, state.demo_head_phase || (state.demo_extending ? '正在补扫' : '正在采集点云并规划桌前目标')];
    }
    if (task.stage === 'carry_retreat' && Number.isFinite(task.retreated_m)) {
      return [phase, '已后退 '+Math.round(task.retreated_m*100)+' 厘米'];
    }
    if (task.stage === 'navigation') return [phase, '距桌沿约 1 米处对齐朝向 · ' + (movements[task.nav] || '导航中')];
    if (task.stage === 'table_approach') {
      const distance = Number.isFinite(task.edge_distance) ? ' · 距桌沿 '+Math.round(100*task.edge_distance)+' 厘米' : '';
      return [phase, (task.approach_phase || '正在准备靠桌') + distance];
    }
    if (task.stage === 'delivery_navigation') {
      return [task.delivery_retried ? '正在重试搬运导航' : phase, movements[task.nav] || ''];
    }
    return [phase];
  }

  async function submit(action) {
    pending = true;
    error = '';
    renderDemoControls();
    try {
      if (!token) token = (await request('/api/session')).token;
      const task = await request('/api/table-grasp', {
        method:'POST', headers:{'Content-Type':'application/json','X-CSRF-Token':token},
        body: JSON.stringify({action, map_id:$('demo-map').value})
      });
      currentId = task.task_id;
      latest = task;
    } catch (e) {
      error = e.message;
    } finally {
      pending = false;
      renderDemoControls();
    }
  }

  on('demo-go', () => submit('start_demo'));
  on('table-grasp-cancel', () => submit('cancel'));
  const stream = new EventSource('/api/table-grasp/stream');
  stream.onmessage = event => {
    online = true;
    update(JSON.parse(event.data));
  };
  stream.onerror = () => {
    online = false;
    $('demo-model-state').textContent = '';
    $('demo-model-name').textContent = '';
    $('demo-model-message').textContent = '正在连接演示服务';
    renderDemoControls();
  };
  return {
    status,
    reset() { currentId = null; error = ''; },
    get active() { return !!latest.active; },
    get approaching() { return latest.active && latest.stage === 'table_approach'; },
    get showPlan() { return latest.active && !['starting','scanning'].includes(latest.stage); },
    get pending() { return pending; },
    get available() { return online && !latest.unavailable; }
  };
})();
