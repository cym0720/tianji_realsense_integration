(() => {
  const button = name => document.getElementById('btn-' + name);
  const reset = button('reset'), start = button('start');
  const status = document.getElementById('tianji-status');
  reset.textContent = 'Reset · 确认清场并回位';
  const nativeStats = renderStats, nativeThreads = setThreadControlUI;
  let field, error = '', pending = false, lastUpdate = 0;
  function sync() {
    const online = App.ws?.readyState === WebSocket.OPEN && performance.now() - lastUpdate < 2500;
    const ready = online && field && App.isRunning && App.isObserveRunning;
    const busy = pending || field?.busy;
    const blocked = busy || field?.changing;
    button('control').disabled = true;
    button('control').title = '当前未开放策略发车';
    button('pause').disabled = true;
    button('observe').disabled = !online || !field || blocked;
    button('infer').disabled = !ready || blocked || !field.can_infer;
    reset.disabled = !ready || blocked || !field.can_reset || App.isInferenceRunning || App.isControlRunning;
    const reason = !online || !field ? '正在连接 OpenRAIL…' : pending ? '正在请求回位' : field.reason;
    reset.title = reason || '仅 F5 current：核对方向、零位、全程间隙和急停；点击即执行';
    if (!App.isRunning && !busy) {
      start.textContent = 'Start Observe';
      start.disabled = button('observe').disabled;
    } else if (busy) {
      start.textContent = 'Stop';
      start.disabled = false;
    }
    const mode = field?.inference_enabled ? 'Infer 只读' : 'Infer 未开放';
    const p = field?.preview;
    const result = p && App.isInferenceRunning ? `回包 ${p.count} · ${p.request_ms} ms · 超限 ${p.limits} / 跳变 ${p.jumps} / 夹爪异常 ${p.grippers} · 不下发` : '';
    const text = ['天机 F5 · ' + mode + ' · Control 关闭',
      reason || 'Reset 可用：确认方向、零位和路径净空后点击', result, field?.notice, error].filter(Boolean).join(' ｜ ');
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
