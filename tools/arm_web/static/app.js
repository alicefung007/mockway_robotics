const $ = id => document.getElementById(id)
const icons = {
  play:'M5 3v18l15-9z',
  joy:'M9 2h7a2 2 0 0 1 2 2v16a2 2 0 0 1-2 2H9a4 4 0 0 1-4-4V6a4 4 0 0 1 4-4z M14 8a2.5 2.5 0 1 1-5 0 2.5 2.5 0 0 1 5 0 M9 16h5m-2.5-2.5v5',
  plug:'M9 3v5m6-5v5M5 8h14M7 8v5a5 5 0 0 0 10 0V8m-5 10v4',
  stop:'M7 2h10l5 5v10l-5 5H7l-5-5V7z M9 9h6v6H9z',
  box:'m12 2 9 5v10l-9 5-9-5V7z M3 7l9 5 9-5m-9 5v10M7.5 4.5l9 5',
  tag:'M3 3h9l10 10-9 9L3 12z M8 7a1 1 0 1 0 0 2 1 1 0 0 0 0-2',
  grid:'M3 3h18v18H3zM9 3v18m6-18v18M3 9h18M3 15h18',
  center:'M8 3H3v5m13-5h5v5M3 16v5h5m8 0h5v-5M16 12a4 4 0 1 1-8 0 4 4 0 0 1 8 0',
  expand:'M4 10V4h6m4 0h6v6M4 14v6h6m4 0h6v-6',
  sliders:'M3 6h4m4 0h10M3 12h11m4 0h3M3 18h6m4 0h8M7 4h4v4H7zm7 6h4v4h-4zm-5 6h4v4H9z',
  reset:'M3 4v6h6M3 10a9 9 0 1 1 2 8',
  power:'M12 2v10M7 5a9 9 0 1 0 10 0',
  info:'M22 12a10 10 0 1 1-20 0 10 10 0 0 1 20 0M12 11v5m0-9v.5',
  activity:'M2 12h5l3-9 4 18 3-9h5',
  download:'M12 3v12m-5-5 5 5 5-5M4 15v5h16v-5',
  plus:'M5 12h14M12 5v14', minus:'M5 12h14'
}
const names = ['基座旋转','肩关节','肘关节','腕关节 1','腕关节 2','末端旋转']
const client = crypto.randomUUID()
let state, draw, selected = -1, speed = 15, sequence = 0, held, dragging
let busy = false, online = false, noticeTimer, lastFault = '', resync = false
let rendered = ''

function notice(text, persistent = false) {
  clearTimeout(noticeTimer)
  $('notice').hidden = !text
  $('notice').firstElementChild.textContent = text
  if (!persistent) noticeTimer = setTimeout(() => $('notice').hidden = true, 4200)
}
$('notice').lastElementChild.onclick = () => notice('')

function select(i) {
  if (state?.pad?.active) i = state.pad.axis
  selected = i
  axes.forEach((a, n) => {
    a.row.classList.toggle('selected', i === n)
    a.telemetry.classList.toggle('selected', i === n)
  })
  if (state) draw?.(state, selected)
}

function release(send = true) {
  if (!held) return
  held.button.classList.remove('pressed')
  held = null
  if (send) post('hold')
}

const axes = names.map((name, i) => {
  const row = document.createElement('div')
  row.className = 'axis'
  row.innerHTML = `<label for="a${i}"><strong>J${i+1}</strong>${name}<em hidden>只读</em><output>—</output></label>
    <div class="track">
      <button disabled aria-label="J${i+1} 负向点动"><svg data-icon="minus"></svg></button>
      <input disabled type="range" step="any" id="a${i}" aria-label="J${i+1} 仿真角度">
      <button disabled aria-label="J${i+1} 正向点动"><svg data-icon="plus"></svg></button>
    </div>`
  $('axes').append(row)
  const input = row.querySelector('input')
  const buttons = [...row.querySelectorAll('button')]
  const telemetry = document.querySelector('tbody').insertRow()
  for (let n = 0; n < 6; n++) telemetry.insertCell()
  telemetry.cells[0].textContent = 'J' + (i+1)
  telemetry.onclick = () => select(i)
  row.onpointerdown = () => select(i)
  input.onpointerdown = () => { dragging = i }
  input.oninput = () => {
    if (state?.mode !== 'sim') return
    paintAngle(i, Number(input.value))
    post('pose', {axis:i, value:Number(input.value)})
  }
  buttons.forEach((button, j) => {
    function start() {
      if (button.disabled || held || !online) return
      select(i)
      held = {button, axis:i, value:(j ? 1 : -1) * speed}
      button.classList.add('pressed')
      pulse()
    }
    button.onpointerdown = e => {
      if (e.button !== 0 || !e.isPrimary) return
      e.preventDefault()
      button.setPointerCapture(e.pointerId)
      start()
    }
    button.oncontextmenu = e => e.preventDefault()
    button.onlostpointercapture = () => { if (held?.button === button) release() }
    button.onkeydown = e => {
      if ([' ', 'Enter'].includes(e.key)) {
        e.preventDefault()
        if (!e.repeat) start()
      }
    }
    button.onkeyup = button.onblur = () => { if (held?.button === button) release() }
  })
  return {row, telemetry, input, buttons, output:row.querySelector('output'), readonly:row.querySelector('em')}
})
for (const el of document.querySelectorAll('[data-icon]')) {
  el.setAttribute('viewBox', '0 0 24 24')
  el.innerHTML = '<path d="' + icons[el.dataset.icon] + '"/>'
}

function setSpeed(s) {
  const panel = $('speed').lastElementChild
  panel.replaceChildren()
  const sim = s.mode === 'sim'
  // A still-running older Python service only accepts slow hardware jogs.
  const presets = s.jog_speeds ?? (sim ? [5, 15, 30] : [1, 3, 5])
  speed = s.pad?.speed || presets[sim ? 1 : 0]
  for (const value of presets) {
    const button = document.createElement('button')
    button.textContent = value + '°/s'
    button.setAttribute('aria-pressed', speed === value)
    button.onclick = () => {
      if (held) return
      speed = value
      for (const b of panel.children) b.setAttribute('aria-pressed', b === button)
    }
    panel.append(button)
  }
}

function renderPad(pad, canDrive, owned) {
  $('pad').hidden = !pad || pad.issue === '仅支持 macOS'
  if (!pad) return
  const button = $('padToggle')
  $('pad').classList.toggle('ready', pad.ready)
  button.textContent = pad.active ? '退出手柄' : '启用手柄'
  button.setAttribute('aria-pressed', pad.active)
  button.disabled = busy || !canDrive || (pad.active ? !owned : !pad.ready || !!pad.keys)
  button.title = '竖握左手柄，摇杆在上。松开按键并回中后启用。'
  $('padState').textContent = !pad.ready ? pad.issue : !pad.active ? pad.keys || '已连接' :
    !owned ? '其他页面控制' : 'J' + (pad.axis + 1) + ' · ' + (pad.keys || '待命')
  for (const b of $('speed').querySelectorAll('button')) b.disabled = busy || pad.active
  if (pad.active) {
    select(pad.axis)
    $('hint').textContent = !owned ? '其他页面正在用手柄控制，可按停止。' :
      !pad.armed && pad.keys.includes('ZL') ? '请松开 ZL，摇杆回中后再按 ZL。' :
      '← → 选轴 · 按住 ZL 再上下推摇杆 · − 停止'
  }
}

function number(value, digits = 2) {
  return Math.abs(value) < .5 * 10 ** -digits ? (0).toFixed(digits) : value.toFixed(digits)
}

const phases = {aligning:'对齐起点', rewinding:'沿原路倒回', settling:'等待起点对齐',
  playing:'正向重放', resuming:'对齐续接点'}
const playing = s => !!phases[s?.motion?.phase]
let continuing = false

function clock(seconds) {
  const tenths = Math.floor(seconds * 10)
  return String(Math.floor(tenths / 600)).padStart(2,'0') + ':' +
    String(Math.floor(tenths / 10) % 60).padStart(2,'0') + '.' + tenths % 10
}

function renderMotion(s) {
  const m = s.motion
  $('motion').hidden = !m
  if (!m) return
  const sim = s.mode === 'sim', recording = m.phase === 'recording', running = playing(s)
  const other = !s.owned && (s.mode === 'active' || recording || running || s.pad?.active)
  $('motion').classList.toggle('recording', recording)
  $('motion').classList.toggle('playing', running)
  const label = recording ? '录制中 · ' + m.frames + ' 帧' : phases[m.phase] || m.message ||
    (m.ready ? '已录制' : '动作录像')
  $('motionState').textContent = (other && (recording || running) ? '其他页面 · ' : '') + label
  const hasProgress = running || m.paused === 'replay'
  $('motionTime').textContent = hasProgress ? clock(m.elapsed) + ' / ' + clock(m.duration) : clock(m.duration)
  $('motionProgress').max = recording ? m.max_seconds : m.duration || 1
  $('motionProgress').value = hasProgress ? m.elapsed : m.duration
  const partial = m.paused === 'record'
  $('resume').hidden = !m.paused
  $('resume').textContent = partial ? '继续录制' : '继续重放'
  $('resume').disabled = busy || other || s.mode !== 'active' || s.pad?.active
  $('resume').title = s.mode !== 'active' ? '请先确认使能' : s.pad?.active ? '请退出手柄' : '核对续接点后继续'
  $('record').lastElementChild.textContent = recording ? '结束录制' : partial ? '保存已录部分' : '开始录制'
  $('record').setAttribute('aria-pressed', recording)
  $('record').disabled = busy || other || running || (!partial && !recording && !m.recordable)
  $('record').title = recording || partial ? '结束并保留本次轨迹' : !m.recordable ? '请检查使能状态、关节限位和反馈' :
    '记录六轴实际角度和时间，最多 5 分钟。新录像完成后替换上一段。'
  $('replay').hidden = partial
  $('replay').lastElementChild.textContent = running ? '结束重放' : m.paused ? '从头重放' : '重放'
  $('replay').setAttribute('aria-pressed', running)
  $('replay').querySelector('svg').innerHTML = '<path d="' + (running ? 'M4 4h16v16H4z' : icons.play) + '"/>'
  $('replay').disabled = busy || other || !m.ready || recording || s.pad?.active ||
    (!sim && s.mode !== 'active')
  $('replay').title = running ? '中止重放并保持当前目标' :
    s.pad?.active ? '请先退出手柄' : !m.ready ? '请先录制一段动作' :
    s.mode === 'monitor' ? '实机重放需要先确认使能' : sim ? '从录像起点重放一次' : '查看实机起点与回程，确认后重放一次'
  if ($('replayDialog').open) renderReplayPlan(s)
}

function renderReplayPlan(s) {
  const m = s.motion
  if (!s.owned || s.mode !== 'active' || !(continuing ? m.paused : m.start)) return $('replayDialog').close()
  const slow = m.return_speed ?? s.jog_speeds[0], fast = s.jog_speeds.at(-1)
  const recording = continuing && m.paused === 'record'
  const aligned = continuing && s.angle.every((a,i) => !s.writable[i] || Math.abs(a - m.resume_pose[i]) <= m.align_deg)
  const route = continuing ? (aligned ? 'resume' : '') : m.route || ''
  const start = $('replayStart')
  if (start.value !== route) $('replayVerified').checked = false
  start.value = route
  const moving = s.speed.some((v,i) => s.writable[i] && Math.abs(v) > 5)
  start.disabled = !route || busy || moving
  const title = recording ? '继续录制' : continuing ? '继续重放' : '实机动作重放'
  $('replayTitle').textContent = title
  $('refAngle').textContent = continuing ? '续接点 °' : '起点 °'
  $('endAngle').textContent = continuing ? '偏差 °' : '终点 °'
  start.textContent = continuing ? '确认' + title : route === 'rewind' ? '确认倒回并重放' : '确认重放'
  if (continuing) {
    $('replayPlan').textContent = !aligned ? '请取消后点动对齐续接点，再点“' + title + '”。' :
      recording ? '将接在已录的 ' + clock(m.duration) + ' 后继续录制。停机和重新对齐的过程不计入录像。' :
      '将以每轴最高 ' + slow + '°/s 对齐续接点，然后从 ' + clock(m.elapsed) + ' 继续' + phases[m.resume_phase] + '。'
    $('replayLimit').textContent = '每个出力轴与续接点的偏差须在 ' + m.align_deg + '° 以内。J6 只读。'
  } else {
    $('replayPlan').textContent = !route ? '当前姿态偏离两端。请取消后手动对齐起点或终点，再点重放。' :
      route === 'rewind' ? '当前靠近终点。将沿录像轨迹以每轴最高 ' + slow + '°/s 倒回起点，再正向重放。' :
      '当前靠近起点。将以每轴最高 ' + slow + '°/s 对齐起点，再正向重放。'
    $('replayLimit').textContent = '每个出力轴须与同一端相差不超过 ' + m.align_deg + '°。录像 ' +
      clock(m.clip_duration ?? m.duration) + '，正放每轴最高 ' + fast + '°/s。J6 只读。'
  }
  if (moving) $('replayPlan').textContent = '请等关节静止后再确认。'
  $('replayWarn').textContent = (recording ? '继续录制不会自动运动。' :
    '实机会自动运动，无碰撞检测。结束重放会保持目标。') + '按 Esc 会请求失能，机械臂可能下坠。'
  const table = $('replayAngles')
  table.replaceChildren()
  s.angle.forEach((angle,i) => {
    if (!s.writable[i]) return
    const row = table.insertRow()
    row.insertCell().textContent = 'J' + (i+1)
    row.insertCell().textContent = number(angle)
    for (const pose of continuing ? [m.resume_pose] : [m.start, m.end]) {
      const cell = row.insertCell()
      cell.textContent = number(pose[i])
      cell.className = Math.abs(pose[i] - angle) <= m.align_deg ? 'aligned' : 'warn'
    }
    if (continuing) row.insertCell().textContent = number(angle - m.resume_pose[i])
  })
}

function renderJog({mode, jog, tracking_limit_deg}) {
  const info = $('jogInfo')
  info.hidden = mode === 'sim' || (!jog && mode !== 'active')
  if (info.hidden) return
  const running = jog?.status === 'running'
  info.classList.toggle('running', running)
  $('jogValues').hidden = !jog
  if (!jog) {
    $('jogState').textContent = jog === undefined ? '当前服务未提供点动诊断' : '后端尚未收到点动指令'
    $('jogInput').textContent = ''
    return
  }
  const reason = {hold:'收到保持指令', timeout:'点动超时', heartbeat:'心跳超时',
    pad_off:'退出手柄', fault:'故障中止', stop:'停止请求'}
  const label = running ? '点动中' : '上次点动快照 · ' + reason[jog.status]
  $('jogState').textContent = `J${jog.axis + 1}  ${label}`
  const source = jog.source === 'pad' ? '手柄' : '网页'
  const speed = (jog.speed > 0 ? '+' : '') + number(jog.speed, 0)
  $('jogInput').textContent = `#${jog.id} · ${source} · ${speed}°/s · ${jog.cycles} 个控制周期`
  function delta(value) {
    return '(' + (value >= .005 ? '+' : '') + number(value) + '°)'
  }
  $('jogTarget').textContent = number(jog.target) + '°'
  $('jogTargetDelta').textContent = delta(jog.target - jog.start_target)
  $('jogAngle').textContent = number(jog.angle) + '°'
  $('jogAngleDelta').textContent = delta(jog.angle - jog.start_angle)
  $('jogError').textContent = number(jog.error) + '°'
  $('jogError').classList.toggle('bad', jog.tracking_exceeded ?? (Math.abs(jog.error) > tracking_limit_deg))
}

function renderTrackingFault({mode, last_tracking_fault: fault}) {
  const panel = $('trackingFault')
  panel.hidden = !fault || mode === 'active'
  if (panel.hidden) return
  const {axis, timestamp, target, angle, error, velocity, torque, feedforward, jog} = fault
  const time = new Date(timestamp * 1000).toLocaleString('zh-CN', {hour12:false})
  const torqueTrip = fault.kind === 'torque'
  $('trackingTitle').textContent = torqueTrip ?
    `上次力矩保护 · J${axis+1} · 估算 ${number(fault.estimate, 3)} N·m · 限值 ±${fault.limit} N·m · ${time}` :
    `上次实机超差 · J${axis+1} · ${number(error)}° · ${time}`
  const same = jog?.axis === axis
  $('trackingMotion').textContent = fault.replay ? '动作重放 · ' + phases[fault.replay] : same ?
    `点动 J${axis+1} · ${number(jog.speed, 0)}°/s · ${jog.cycles} 个周期 · 目标变化 ${number(target - jog.start_target)}° · 实测变化 ${number(angle - jog.start_angle)}°` :
    `J${axis+1} 保持位置 · ${jog ? '当时点动 J' + (jog.axis + 1) : '当时无点动'}`
  const goal = fault.pending ? '拟定目标（未发送）' : '目标'
  $('trackingAngles').textContent = `${goal} ${number(target)}° · 实测 ${number(angle)}° · 误差 ${number(error)}° · 反馈速度 ${number(velocity)}°/s`
  const ff = torqueTrip ? '拟定重力前馈 ' + number(fault.proposed_feedforward) + ' N·m' :
    '上轮重力前馈 ' + (feedforward == null ? '—' : number(feedforward) + ' N·m')
  const start = same ? number(jog.start_torque) + ' → ' : ''
  $('trackingTorque').textContent = `${ff} · 反馈力矩 ${start}${number(torque)} N·m`
}

function paintAngle(i, value) {
  const {input, output} = axes[i]
  output.textContent = number(value, 1) + '°'
  input.style.setProperty('--p', 100 * (input.value - input.min) / (input.max - input.min) + '%')
}

function render(s) {
  if (state && s.at < state.at) return
  if (!online) {
    notice('')
    for (const button of $('speed').querySelectorAll('button')) button.disabled = false
  }
  online = true
  const sim = s.mode === 'sim', active = s.mode === 'active', canDrive = active && s.owned
  if (state?.epoch !== s.epoch) {
    release(false)
    dragging = null
    if (!state || state.mode !== s.mode || s.pad?.active || state.pad?.active) setSpeed(s)
    if (state) $('confirm').close()
    $('replayDialog').close()
  }
  state = s
  // Always retain the current server timestamp, even when the arm is stationary.
  const key = JSON.stringify([s.epoch, s.fault, s.fresh, s.angle, s.speed, s.torque, s.motors,
    s.owned, s.pad, s.motion, s.jog, s.tracking_limit_deg, s.last_tracking_fault, busy, dragging, !!draw])
  if (key === rendered) return
  rendered = key
  const mode = {sim:'仿真模式', monitor:'实机 · 只读', active:s.owned?'实机 · 已使能':'其他页面控制中',
    fault:s.can_recheck?'实机 · 保护停机':'连接故障'}
  $('mode').lastElementChild.textContent = mode[s.mode]
  $('mode').className = 'status' + (active ? ' real' : !s.fresh ? ' error' : '')
  $('connect').lastElementChild.textContent = sim ? '连接 SLCAN' : '断开连接'
  $('connect').title = !sim && (s.motion?.ready || s.motion?.paused) ? '断开会清除实机录像与续接进度' : ''
  const padActive = !!s.pad?.active
  const recording = s.motion?.phase === 'recording', running = playing(s)
  const locked = running || (recording && !s.owned)
  $('connect').disabled = busy || padActive || recording || running || active && !s.owned
  $('recheck').hidden = !s.can_recheck
  $('recheck').disabled = busy || !s.can_recheck
  $('enable').hidden = s.mode !== 'monitor'
  $('enable').disabled = busy || recording || !draw || !s.writable.some(Boolean) ||
    s.motors.some((m,i) => m.enabled || m.error || s.writable[i] &&
      (s.angle[i] < s.limits[i][0] || s.angle[i] > s.limits[i][1]))
  $('reset').hidden = !sim
  $('reset').disabled = busy || padActive || running || recording
  $('export').disabled = !s.fresh
  $('source').textContent = sim ? '仿真数据' : s.fresh ? s.port + ' · ' + s.bitrate/1000 + ' kbps' : '反馈已失效'
  $('torque').textContent = sim ? '重力矩' : '力矩'
  $('extra').textContent = sim ? '关节限位 °' : 'MOS / 转子 °C'
  $('hint').textContent = sim ? '按住 − / + 点动，或拖动滑杆调整仿真姿态' :
    canDrive ? '松开保持目标，Esc 请求失能。请注意 J5 线束。' :
    active ? '请在使能电机的页面操作。此处仍可请求停止。' :
    s.can_recheck ? '支撑好机械臂并排除超限原因后，点“复查反馈”。断开会清除录像。' :
    !s.fresh ? '反馈已失效，请检查实机后断开连接。' :
    '核对六轴反馈后再使能。所有电机须失能且无故障。'
  renderPad(s.pad, !locked && (sim || canDrive), s.owned)
  renderMotion(s)
  if (running) {
    for (const b of $('speed').querySelectorAll('button')) b.disabled = true
    $('hint').textContent = '结束重放会保持目标。' + (sim ? 'Esc 停止仿真。' : 'Esc 请求失能，机械臂可能下坠。')
  } else if (recording && s.mode === 'monitor') {
    $('hint').textContent = '正在只读录制六轴反馈。结束录制后，需确认使能才能重放。'
  }
  renderJog(s)
  renderTrackingFault(s)
  if (lastFault !== s.fault) {
    lastFault = s.fault
    notice(s.fault, true)
  }
  $('position').querySelectorAll('b').forEach((b, i) => {
    b.textContent = s.fresh ? number(s.transforms[6][12+i] * 1000, 1) : '—'
  })
  axes.forEach(({input, buttons, output, readonly, telemetry}, i) => {
    const [lo, hi] = s.limits[i]
    const m = s.motors[i]
    input.disabled = !sim || busy || padActive || locked
    input.min = lo
    input.max = hi
    if (!s.fresh) output.textContent = '—'
    else if (dragging !== i) {
      input.value = s.angle[i]
      paintAngle(i, s.angle[i])
    }
    readonly.hidden = s.writable[i]
    buttons.forEach((b,j) => {
      b.disabled = !(sim || canDrive) || !s.writable[i] || busy || padActive || locked
      b.classList.toggle('moving', padActive && s.pad.axis === i && s.pad.direction === (j ? 1 : -1))
    })
    const cells = telemetry.cells
    const outside = s.angle[i] < lo || s.angle[i] > hi
    cells[1].className = outside ? 'bad' : ''
    cells[1].textContent = s.fresh ? number(s.angle[i]) : '—'
    cells[2].textContent = s.fresh ? number(s.speed[i]) : '—'
    cells[3].textContent = s.fresh ? number(s.torque[i]) : '—'
    cells[4].textContent = sim ? number(lo,1) + ' ~ ' + number(hi,1) :
      s.fresh ? m.mos + ' / ' + m.rotor : '—'
    const label = !s.fresh ? '未知' : m?.error || (outside ? '越界' : sim ?
      (Math.abs(s.speed[i]) > .01 ? '运动' : '静止') : m.enabled ? '已使能' : '已失能')
    cells[5].className = m?.error || outside || !s.fresh ? 'bad' : ''
    if (cells[5].textContent !== label) cells[5].replaceChildren(document.createElement('i'), label)
  })
  $('view').classList.toggle('stale', !s.fresh)
  $('data').classList.remove('offline')
  if (s.fresh) draw?.(s, selected)
}

function send(op, args = {}, keepalive = false) {
  const body = JSON.stringify({client, op, seq:++sequence, at:state?.at, epoch:state?.epoch, ...args})
  return fetch('/api/control', {method:'POST', body, headers:{'Content-Type':'application/json'},
    keepalive, signal:AbortSignal.timeout(1500)})
}

async function post(op, args) {
  try {
    const response = await send(op, args)
    const result = await response.json()
    if (!response.ok) {
      if (op === 'recheck') notice(result.error, true)
      else if (!state?.fault && !op.endsWith('_beat') && (!['jog','hold'].includes(op) || held)) notice(result.error)
      release(false)
      resync = true
      return
    }
    render(result)
    if (op === 'recheck' && result.mode === 'monitor') notice('复查通过，当前只读。确认使能后从当前姿态保持。')
    if (op === 'stop' && !result.fault) {
      notice(result.mode === 'sim' ? '仿真点动已停止' : '已停止本页面控制，请核对电机使能状态')
    }
  } catch (err) {
    release(false)
    resync = true
    online = false
    rendered = lastFault = ''
    $('mode').className = 'status error'
    $('mode').lastElementChild.textContent = '服务离线'
    $('view').classList.add('stale')
    $('data').classList.add('offline')
    $('source').textContent = '数据已过期'
    $('replayDialog').close()
    for (const el of document.querySelectorAll('#controls button,#controls input,#connect,#export,#motion button')) el.disabled = true
    notice('无法获取最新反馈，已停止发送点动。请检查 Python 服务与实机。', true)
    console.error(err)
  }
}

function pulse() {
  if (resync) {
    resync = false
    return post('poll')
  }
  if (held) return post('jog', {axis:held.axis, value:held.value})
  if (state?.owned && document.hasFocus() && !document.hidden) {
    if (playing(state)) return post('replay_beat')
    if (state.pad?.active) return post('pad_beat')
    if (state.motion?.phase === 'recording') return post(state.mode === 'monitor' ? 'record_beat' : 'hold')
    if (state.mode === 'active') return post('hold')
  }
  return post('poll')
}

async function loop() {
  if (!busy) await pulse()
  setTimeout(loop, online ? 55 : 700)
}

async function action(op, args) {
  if (busy) return
  release(false)
  busy = true
  try { await post(op, args) }
  finally {
    busy = false
    if (state && online) render(state)
  }
}

function stop() {
  release(false)
  dragging = null
  for (const d of document.querySelectorAll('dialog[open]')) d.close()
  post('stop')
}

function leave() {
  const active = held || (state?.mode === 'active' || state?.pad?.active ||
    playing(state) || state?.motion?.phase === 'recording') && state.owned || busy
  dragging = null
  release(false)
  if (active) send('stop', {}, true).catch(() => {})
}

window.addEventListener('blur', leave)
window.addEventListener('pagehide', leave)
document.addEventListener('visibilitychange', () => { if (document.hidden) leave() })
for (const event of ['pointerup', 'pointercancel']) {
  window.addEventListener(event, () => { dragging = null; release() })
}
window.addEventListener('keydown', e => {
  if (e.key === 'Escape' && !e.repeat) {
    $('view').classList.remove('expanded')
    stop()
  }
})

$('stop').onclick = stop
$('replayStop').onclick = stop
$('recheck').onclick = () => action('recheck')
$('record').onclick = () => {
  if (held || dragging != null) return notice('请先松开点动键或滑杆')
  action(state.motion.phase === 'recording' || state.motion.paused === 'record' ? 'record_end' : 'record')
}
$('resume').onclick = () => openMotionDialog(true)
$('replay').onclick = () => openMotionDialog(false)
function openMotionDialog(resume) {
  if (playing(state)) return action('replay_end')
  if (held || dragging != null) return notice('请先松开点动键或滑杆')
  if (state.mode === 'sim') return action('replay')
  continuing = resume
  $('replayVerified').checked = false
  renderReplayPlan(state)
  $('replayDialog').showModal()
}
$('replayDialog').onsubmit = e => {
  e.preventDefault()
  if (!$('replayVerified').checked || $('replayStart').disabled) return
  $('replayDialog').close()
  action(continuing ? 'resume' : 'replay', {confirmed:true, route:$('replayStart').value})
}
$('padToggle').onclick = () => {
  if (state.pad.active) return action('pad_off')
  if (held || dragging != null) return notice('请先停止点动')
  const axis = state.writable[selected] ? selected : state.writable.indexOf(true)
  action('pad_on', {axis, value:speed})
}
$('reset').onclick = async () => {
  await action('reset')
  if (state?.mode === 'sim') {
    select(-1)
    $('center').click()
  }
}
$('connect').onclick = () => {
  if (state.mode !== 'sim') return action('disconnect')
  $('connection').showModal()
  refresh()
}
async function refresh() {
  $('open').disabled = true
  $('port').replaceChildren(new Option('正在查找串口…'))
  try {
    const list = await (await fetch('/api/ports')).json()
    $('port').replaceChildren(...list.map(p => new Option(p.port + ' · ' + p.name, p.port)))
    if (!list.length) $('port').append(new Option('未检测到 USB 串口，请连接后刷新'))
    else $('open').disabled = false
  } catch {
    $('port').replaceChildren(new Option('获取串口失败，请刷新'))
  }
}
$('refresh').onclick = refresh
$('connection').onsubmit = e => {
  e.preventDefault()
  $('connection').close()
  action('connect', {port:$('port').value, bitrate:Number($('bitrate').value)})
}
$('enable').onclick = () => {
  $('verified').checked = false
  $('device').textContent = state.port + ' · ' + state.writable.map((ok,i) => ok ? 'J'+(i+1) : '').filter(Boolean).join('、')
  if (state.tracking_limit_deg != null) {
    $('device').textContent += ` · 跟随误差上限 ${state.tracking_limit_deg}°，估算总力矩超限也会停机。`
  }
  if (state.jog_speeds) {
    $('device').textContent += ` 网页和手柄点动速度为 ${state.jog_speeds.join('、')}°/s，默认 ${state.jog_speeds[0]}°/s。`
  }
  if (state.motion?.paused) $('device').textContent += ' 录像进度已保留。使能后只保持当前姿态，需要另行确认继续。'
  $('confirm').showModal()
}
$('confirm').onsubmit = e => {
  e.preventDefault()
  $('confirm').close()
  action('enable', {confirmed:true})
}
for (const b of document.querySelectorAll('.close')) b.onclick = () => b.closest('dialog').close()
$('export').onclick = () => {
  const fields = ['mode,joint,position_deg,velocity_deg_s,' +
    (state.mode === 'sim' ? 'gravity_Nm' : 'torque_Nm') + ',mos_C,rotor_C,enabled,error']
  state.angle.forEach((a, i) => {
    const m = state.motors[i]
    fields.push([state.mode,'J'+(i+1),a,state.speed[i],state.torque[i],m?.mos,m?.rotor,m?.enabled,m?.error].join(','))
  })
  const a = document.createElement('a')
  a.href = URL.createObjectURL(new Blob([fields.join('\r\n')], {type:'text/csv'}))
  a.download = 'mockway-' + state.mode + '-' + Date.now() + '.csv'
  a.click()
  setTimeout(() => URL.revokeObjectURL(a.href), 1000)
}

loop()
import('./viewer.js').then(module => module.viewer(select)).then(update => {
  draw = update
  $('loading').hidden = true
  if (state?.fresh) draw(state, selected)
}).catch(err => {
  console.error(err)
  $('loading').textContent = '三维视图加载失败，请检查 WebGL 2 和本地 Three.js。'
})
