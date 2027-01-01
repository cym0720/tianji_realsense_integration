(() => {
  const button = name => document.getElementById('btn-' + name);
  const reset = button('reset'), start = button('start');
  const status = document.getElementById('tianji-status');
  const clear = button('clear-reset');
  let clearing = false;
  const hint = document.createElement('div');
  hint.id = 'tianji-reset-hint';
  hint.setAttribute('role', 'status');
  hint.style.cssText = 'font-size:13px;line-height:1.5;padding:6px 10px;overflow-wrap:anywhere;flex:none';
  (reset.closest('.panel-header') || reset).after(hint);
  reset.setAttribute('aria-describedby', hint.id);
  const nativeStats = renderStats, nativeThreads = setThreadControlUI;
  let field, error = '', pending = false, lastUpdate = 0;
  function sync() {
    const online = App.ws?.readyState === WebSocket.OPEN && performance.now() - lastUpdate < 2500;
    const ready = online && field && App.isRunning && App.isObserveRunning;
    const busy = pending || field?.busy;
    const blocked = busy || field?.changing || clearing;
    clear.hidden = !field?.clear_id;
    clear.disabled = !ready || blocked || !field?.can_clear;
    clear.textContent = clearing ? '核对双臂停稳…' : '清除回位故障（不运动）';
    button('control').disabled = !App.isControlRunning && (!ready || blocked || !field.can_control);
    button('control').title = field?.policy_enabled ? '执行最新 F5 预测前十步，夹爪保持全开，再点停止' : '当前未开放策略发车';
    button('pause').disabled = true;
    button('observe').disabled = !online || !field || blocked || App.isControlRunning;
    button('infer').disabled = !ready || blocked || !field.can_infer;
    reset.disabled = !ready || blocked || !field.can_reset || App.isInferenceRunning || App.isControlRunning;
    const reason = !online || !field ? '正在连接 OpenRAIL…' : pending ? '正在请求回位' :
      field.reason || (clearing ? '正在复核停稳' : blocked ? '操作进行中' : !ready ? '请先启动 Observe' :
      App.isControlRunning ? '请先 Stop' : App.isInferenceRunning ? '请先停止 Infer' :
      !field.can_reset ? '等待回位许可' : '');
    const label = reset.disabled ? 'Reset' : 'Reset · 确认清场并回位';
    if (reset.textContent !== label) reset.textContent = label;
    const textHint = reason ? 'Reset 不可用：' + reason : 'Reset 可用 · 确认现场净空后点击即回位';
    if (hint.textContent !== textHint) hint.textContent = textHint;
    hint.style.color = reason ? 'var(--warning, #e6a23c)' : 'var(--success, #16a34a)';
    reset.style.backgroundColor = reset.disabled ? '' : '#14744d';
    reset.style.color = reset.disabled ? '' : 'white';
    reset.title = reason || 'RESET_KIND：核对方向、零位、全程间隙和急停；点击即执行';
    if (!App.isRunning && !busy) {
      start.textContent = 'Start Observe';
      start.disabled = button('observe').disabled;
    } else if (busy) {
      start.textContent = 'Stop';
      start.disabled = false;
    }
    const mode = field?.inference_enabled ? 'Infer 只读' : 'Infer 未开放';
    const p = field?.preview;
    const result = p && App.isInferenceRunning ? `回包 ${p.count} · ${p.request_ms} ms · 超限 ${p.limits} / 跳变 ${p.jumps} / 夹爪异常 ${p.grippers} ${App.isControlRunning ? "" : "· 不下发"}` : '';
    const w = field?.window;
    const title = field?.policy_enabled ? (App.isControlRunning ? `Control 执行中 ${w?.sent || 0}/${w?.points || '…'}` : 'Control 单块 · 双爪全开') : mode + ' · Control 关闭';
    const text = ['天机 F5 · ' + title,
      reason || 'Reset 可用 · RESET_KIND：核对方向、零位及现场净空后点击', result, field?.control_reason, field?.notice, error].filter(Boolean).join(' ｜ ');
    if (status.textContent !== text) status.textContent = text;
  }
  renderStats = data => {
    field = data.tianji;
    error = data.inference_error || '';
    lastUpdate = performance.now();
    nativeStats(data);
    if (field?.preview) document.getElementById('val-infer-count').textContent = field.preview.count + ' (预览)';
  };
  setThreadControlUI = () => { nativeThreads(); sync(); };
  start.addEventListener('click', event => {
    if (pending || field?.busy) {
      event.stopImmediatePropagation();
      apiFetch('/api/client/stop', {method:'POST'}).catch(() => {});
    } else if (!App.isRunning) {
      event.stopImmediatePropagation();
      button('observe').click();
    }
  }, true);
  button('control').addEventListener('click', async event => {
    event.stopImmediatePropagation();
    if (!event.isTrusted || button('control').disabled || !field?.policy_enabled) return;
    const intent = App.isControlRunning ? 'stop' : 'start';
    try {
      await apiFetch('/api/client/' + 'control/start', {method:'POST',
        headers:{'X-F5-Intent': intent, 'X-F5-Route':'ROUTE_ID'}});
    } catch (err) { error = err.message; }
  }, true);
  clear.addEventListener('click', async event => {
    if (!event.isTrusted || clear.disabled || !field?.clear_id) return;
    clearing = true;
    sync();
    try {
      await apiFetch('/api/client/reset-fault/clear', {
        method:'POST', headers:{'X-Reset-Fault':field.clear_id}
      });
    } catch (err) {
      error = err.message;
    } finally {
      clearing = false;
      field = null;
      sync();
    }
  });
  reset.addEventListener('click', async event => {
    event.stopImmediatePropagation();
    if (!event.isTrusted || reset.disabled || pending) return;
    pending = true;
    sync();
    try {
      await sendControl('reset', {source: 'ROUTE_ID'});
    } finally {
      pending = false;
      field = null; // wait for a new server sample before allowing another request
      sync();
    }
  }, true);
  sync();
  setInterval(sync, 500);
})();
