// Real robot and camera, for use in the lab on the robots' Wi-Fi.
//
// Shadow: the page connects to a real Niryo One's rosbridge (ws://<robot IP>:9090), the same connection the
// ROS exercise's shadow.py uses, and the 3D arm follows the real arm's joints. Nothing is sent to the robot
// except subscriptions, and one exception: if the robot needs calibrating, the page offers to start its
// calibration (only after the user says yes in a dialog, or presses Calibrate robot).
//
// Camera: a USB camera (for example the station camera plugged into a laptop) replaces the simulated camera
// for the programs and the preview. Settings the programs make (focus, exposure, white balance) are passed
// to the camera where the browser allows it.
import * as F from './followers.js?v=20261130-132418';
import * as S from './scene.js?v=20261130-132418';

const $ = id => document.getElementById(id);
const say = (msg, cls) => { const el = $('realstatus'); el.textContent = msg; el.className = cls || ''; };
// The mode, always shown at the top of the 3D view: SIMULATION, SHADOW (blue frame) or DIGITAL TWIN (red frame).
function showMode() {
  const b = $('modebadge'), v = $('view'), ip = $('realip').value.trim();
  const mode = control ? 'twin' : (ws ? 'shadow' : 'sim');
  b.className = mode; v.classList.toggle('shadowmode', mode === 'shadow'); v.classList.toggle('realctl', mode === 'twin');
  const n = F.followers.length;
  b.innerHTML = mode === 'twin' ? `<b>DIGITAL TWIN</b> · programs move the REAL robot ${ip}` + (n ? ` + ${n} other robot${n > 1 ? 's' : ''}` : '')
    : mode === 'shadow' ? `<b>SHADOW</b> · showing the real robot ${ip} · read only`
    : '<b>SIMULATION</b> · programs move the 3D robot';
}

// ---------------------------------------------------------------- shadow (rosbridge, read only)
let ws = null, lastMsg = 0, watchdog = null, hw = {}, learning = null;
const ARM_JOINTS = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'];

function subscribe(topic, type, throttle) {
  ws.send(JSON.stringify({ op: 'subscribe', id: 'sim_' + topic, topic, type, throttle_rate: throttle || 0, queue_length: 1 }));
}

function describe() {
  const parts = [];
  if (calibrating || hw.calibration_in_progress) parts.push('CALIBRATING: the real robot is moving, keep at least 30 cm away');
  else if (hw.calibration_needed) parts.push('NOT CALIBRATED: press Calibrate robot (the 3D arm will not match until the robot is calibrated)');
  if (learning !== null) parts.push(learning ? 'learning mode ON' : 'learning mode off');
  return parts.join(' · ');
}

export function startShadow() {
  const ip = $('realip').value.trim();
  if (!/^\d{1,3}(\.\d{1,3}){3}$/.test(ip)) { say('Type the robot\'s IP address, e.g. 192.168.1.102 (on the label of your platform).', 'bad'); return; }
  stopShadow(true);
  say(`Connecting to ${ip}:9090... (Chrome or Edge may ask to "connect to devices on your local network": press Allow)`);
  try {
    ws = new WebSocket(`ws://${ip}:9090`);     // started by a click, so the browser can ask for permission
  } catch (e) {
    say('The browser refused the connection: ' + e.message + '. Use Chrome or Edge (recent), or open the page with serve.py on this PC.', 'bad');
    ws = null; return;
  }
  const noAnswer = `No answer from ${ip}:9090. Check: this computer is on the robots' Wi-Fi, the robot is on, the IP is right, and "local network" access is allowed for this site (padlock icon > Site settings).`;
  const timer = setTimeout(() => {
    if (ws && ws.readyState !== WebSocket.OPEN) { stopShadow(true); say(noAnswer, 'bad'); }
  }, 6000);
  ws.onopen = () => {
    clearTimeout(timer);
    subscribe('/joint_states', 'sensor_msgs/JointState', 40);
    subscribe('/niryo_one/hardware_status', 'niryo_one_msgs/HardwareStatus', 1000);
    subscribe('/niryo_one/learning_mode', 'std_msgs/Bool', 200);
    S.setShadow(true); showMode();
    lastMsg = performance.now();
    $('shadowbtn').textContent = 'Stop shadow';
    say(`Connected to ${ip}. Waiting for the robot's joints...`, 'ok');
    watchdog = setInterval(() => {
      if (performance.now() - lastMsg > 3000) say(`Connected to ${ip}, but no joint positions for 3 s: is the robot's ROS running?`, 'bad');
    }, 1000);
  };
  ws.onmessage = ev => {
    let m; try { m = JSON.parse(ev.data); } catch (e) { return; }
    if (m.op === 'service_response' && m.values) {
      if (m.service === '/rosapi/services' && m.values.services) lastList.services = m.values.services;
      if (m.service === '/rosapi/topics' && m.values.topics) lastList.topics = m.values.topics;
    }
    onRosMessage(m);
    if (m.op !== 'publish') return;
    if (m.topic === '/joint_states') {
      const names = m.msg.name || [], pos = m.msg.position || [];
      const j = ARM_JOINTS.map((n, i) => { const k = names.indexOf(n); return k >= 0 ? pos[k] : pos[i]; });
      if (j.some(v => typeof v !== 'number' || !isFinite(v))) return;
      const st = m.msg.header && m.msg.header.stamp, stampMs = st && st.secs ? st.secs * 1000 + (st.nsecs || 0) / 1e6 : 0;
      S.shadowJoints(j, undefined, stampMs); lastJoints = j;
      lastMsg = performance.now();
      say((control ? `DIGITAL TWIN of ${ip}${F.followers.length ? ' + ' + F.followers.length + ' other' : ''} (programs move the real robot; keep 30 cm away): ` : `SHADOW of ${ip}: `) + (describe() || 'following the real arm') +
          `   [${j.map(v => v.toFixed(2)).join(', ')}]`, hw.calibration_needed || calibrating || control ? 'bad' : 'ok');
    } else if (m.topic === '/niryo_one/hardware_status') {
      hw = m.msg || {};
      $('calbtn').hidden = !hw.calibration_needed || calibrating;
      // once per connection, shortly after it starts: offer to calibrate a robot that needs it
      if (hw.calibration_needed && !calOffered && !calibrating) { calOffered = true; setTimeout(() => { if (hw.calibration_needed && ws) calibrateReal(); }, 1500); }
    } else if (m.topic === '/niryo_one/learning_mode') {
      learning = !!(m.msg && m.msg.data);
    }
  };
  ws.onerror = () => {};
  ws.onclose = () => {
    clearTimeout(timer);
    if (ws) { const was = S.robot.shadow; stopShadow(true); say(was ? `Connection to ${ip} closed: the 3D arm is the simulated robot again.` : noAnswer, 'bad'); }
  };
}

export function stopShadow(quiet) {
  stopControl(true); if ($('realctl')) $('realctl').checked = false;
  if (watchdog) { clearInterval(watchdog); watchdog = null; }
  const w = ws; ws = null;
  if (w) { try { w.onclose = null; w.close(); } catch (e) {} }
  if (S.robot.shadow) S.setShadow(false);
  hw = {}; learning = null; calOffered = false; calibrating = false; $('calbtn').hidden = true;
  $('shadowbtn').textContent = 'Start shadow'; showMode();
  if (!quiet) say('Shadow stopped. The 3D arm is the simulated robot again.');
}

// ---------------------------------------------------------------- control (real robot moves)
// Opt-in, only while the shadow is connected. The programs' robot commands (the same ones the lab PC sends to
// port 40001) are sent to the robot's ROS system through rosbridge: moves and gripper as goals of the robot's
// move action, learning mode, calibration, tool and speed as service calls, the pose from its state topic.
// Names as in niryo_one_ros; they are checked against the robot's own list before control starts.
const ACTION = '/niryo_one/commander/robot_action';
const SRV = { learning: '/niryo_one/activate_learning_mode', calibrate: '/niryo_one/calibrate_motors',
  tool: '/niryo_one/change_tool', speed: '/niryo_one/commander/set_max_velocity_scaling_factor' };
const CMD = { JOINTS: 1, POSE: 2, SHIFT: 5, TOOL: 6 };          // RobotMoveCommand.cmd_type
const TOOLCMD = { OPEN: 1, CLOSE: 2 };                         // ToolCommand.cmd_type
let control = false, reqId = 0, pending = {}, goals = {}, robotState = null, lastJoints = null, currentGoal = null;

function rb(msg) { if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(msg)); }
function callService(service, args, timeout = 10000) {
  return new Promise(res => {
    const id = 'srv' + (++reqId);
    const t = setTimeout(() => { delete pending[id]; res({ ok: false, data: `no answer from ${service}` }); }, timeout);
    pending[id] = v => { clearTimeout(t); res(v); };
    rb({ op: 'call_service', id, service, args });
  });
}
function sendGoal(cmd, timeout = 60000) {
  return new Promise(res => {
    const id = 'browser_' + Date.now() + '_' + (++reqId);
    const t = setTimeout(() => { delete goals[id]; currentGoal = null; res({ ok: false, data: 'the robot did not finish the move in time' }); }, timeout);
    goals[id] = v => { clearTimeout(t); currentGoal = null; res(v); };
    currentGoal = id;
    rb({ op: 'publish', topic: ACTION + '/goal', msg: { goal_id: { id, stamp: { secs: 0, nsecs: 0 } }, goal: { cmd } } });
  });
}
let stoppedAt = 0;
export function stopRealMotion() {
  if (!control) return;
  stoppedAt = performance.now();         // moves asked for in the next 2 s (while the program stops) are refused
  rb({ op: 'publish', topic: ACTION + '/cancel', msg: { id: '', stamp: { secs: 0, nsecs: 0 } } });   // empty id = cancel every goal
  F.cancelFollowers();
  say('STOP sent: the real robot' + (F.followers.length ? 's cancel their moves.' : ' cancels its move.'), 'bad');
}
function onRosMessage(m) {
  if (m.op === 'service_response' && pending[m.id]) {
    const f = pending[m.id]; delete pending[m.id];
    const v = m.values || {}, bad = m.result === false || (typeof v.status === 'number' && (v.status < 0 || v.status >= 400));
    const good = !bad;
    f(good ? { ok: true, data: v.message || null } : { ok: false, data: v.message || 'refused by the robot' });
  } else if (m.op === 'publish' && m.topic === ACTION + '/result') {
    const id = m.msg.status && m.msg.status.goal_id && m.msg.status.goal_id.id, f = goals[id];
    if (!f) return; delete goals[id];
    const st = m.msg.status.status, r = m.msg.result || {};
    if (st === 3) f({ ok: true, data: null });
    else f({ ok: false, data: r.message || m.msg.status.text || (st === 2 || st === 8 ? 'move cancelled' : 'move refused by the robot') });
  } else if (m.op === 'publish' && m.topic === '/niryo_one/robot_state') {
    robotState = m.msg;
  }
}

async function realCommand(cmd, a) {
  // followers:<cmd> -> the other robots only; master:<cmd> -> the shadow robot only; shared commands -> all of them
  if (cmd === 'followers:list') return { ok: true, data: F.followers.map(r => r.ip) };
  if (cmd.startsWith('followers:')) {
    if (!F.followers.length) return { ok: false, data: 'no other robots: tick them under "Also move" (Real robot and camera) before the digital twin' };
    const bad = await F.toFollowers(cmd.slice(10), a);
    return bad.length ? { ok: false, data: bad.join('; ') } : { ok: true, data: null };
  }
  if (cmd.startsWith('master:')) return masterCommand(cmd.slice(7), a);
  if (F.followers.length && F.SHARED.has(cmd)) {
    const [r, bad] = await Promise.all([masterCommand(cmd, a), F.toFollowers(cmd, a)]);
    if (bad.length) say('Other robots: ' + bad.join('; '), 'bad');
    return r;
  }
  return masterCommand(cmd, a);
}
async function masterCommand(cmd, a) {
  if (performance.now() - stoppedAt < 2000 && /move|gripper|shift|calibrate/.test(cmd)) return { ok: false, data: 'stopped' };
  switch (cmd) {
    case 'connect': return { ok: true, data: 'the REAL robot ' + $('realip').value.trim() + ' (digital twin)' +
      (F.followers.length ? ' + other robots ' + F.followers.map(r => r.ip).join(', ') : '') };   // already connected (the shadow)
    case 'quit': return { ok: true, data: null };
    case 'calibrate': {
      if (!hw.calibration_needed) return { ok: true, data: null };     // as the real server: only when needed
      const r = await callService(SRV.calibrate, { value: Math.round(a[0]) || 1 });
      if (!r.ok) return r;
      const t0 = performance.now();
      while (performance.now() - t0 < 120000) {
        await new Promise(z => setTimeout(z, 500));
        if (!hw.calibration_in_progress && !hw.calibration_needed && performance.now() - t0 > 3000) return { ok: true, data: null };
      }
      return { ok: false, data: 'calibration did not finish' };
    }
    case 'change_tool': return callService(SRV.tool, { value: Math.round(a[0]) });
    case 'set_arm_max_velocity': return callService(SRV.speed, { value: Math.round(a[0]) });
    case 'set_learning_mode': return callService(SRV.learning, { value: a[0] ? 1 : 0 });
    case 'get_learning_mode': return { ok: true, data: !!learning };
    case 'open_gripper': case 'close_gripper':
      return sendGoal({ cmd_type: CMD.TOOL, tool_cmd: { tool_id: Math.round(a[0]), cmd_type: cmd === 'open_gripper' ? TOOLCMD.OPEN : TOOLCMD.CLOSE,
        gripper_open_speed: Math.round(a[1] || 500), gripper_close_speed: Math.round(a[1] || 500) } });
    case 'move_joints': return sendGoal({ cmd_type: CMD.JOINTS, joints: a.slice(0, 6).map(Number) });
    case 'move_pose': return sendGoal({ cmd_type: CMD.POSE, position: { x: a[0], y: a[1], z: a[2] }, rpy: { roll: a[3], pitch: a[4], yaw: a[5] } });
    case 'shift_pose': return sendGoal({ cmd_type: CMD.SHIFT, shift: { axis_number: Math.round(a[0]), value: a[1] } });
    case 'get_joints': return lastJoints ? { ok: true, data: lastJoints.slice() } : { ok: false, data: 'no joint positions from the robot' };
    case 'get_pose': {
      const s = robotState;
      if (!s) return { ok: false, data: 'no pose from the robot' };
      return { ok: true, data: [s.position.x, s.position.y, s.position.z, s.rpy.roll, s.rpy.pitch, s.rpy.yaw] };
    }
  }
  return { ok: false, data: 'command not available on the real robot from the browser: ' + cmd };
}

// ---------------------------------------------------------------- calibration (asks first)
let calOffered = false, calibrating = false;
export async function calibrateReal() {
  if (!ws || ws.readyState !== WebSocket.OPEN || calibrating) return;
  const ip = $('realip').value.trim();
  if (!confirm(`The robot at ${ip} is NOT calibrated.\n\nCalibrate it now? The REAL robot moves: axes 1, 2 and 3 go to their limits and back ` +
    `(about 30 s), then it goes to its resting position.\n- Clear the space around the arm and keep at least 30 cm away.\n` +
    `- Close any other program connected to this robot (PyCharm, Niryo Studio).\n- The power switch is the emergency stop.\n\n` +
    `Cancel = not now (press Calibrate robot later).`)) { say(`SHADOW of ${ip}: ${describe()}`, 'bad'); return; }
  calibrating = true; $('calbtn').hidden = true;
  say(`CALIBRATING ${ip}: the real robot is moving. Keep at least 30 cm away.`, 'bad');
  const r = await callService(SRV.calibrate, { value: 1 }, 15000);      // 1 = automatic calibration
  if (!r.ok) { calibrating = false; $('calbtn').hidden = !hw.calibration_needed; say(`Calibration not started: ${r.data}. Ask the technician.`, 'bad'); return; }
  const t0 = performance.now();
  while (ws && performance.now() - t0 < 120000) {
    await new Promise(z => setTimeout(z, 500));
    if (!hw.calibration_in_progress && !hw.calibration_needed && performance.now() - t0 > 3000) break;
  }
  calibrating = false;
  if (!ws) return;
  if (hw.calibration_needed) { $('calbtn').hidden = false; say(`Calibration of ${ip} did not finish: check the robot (LED, power) and try again, or ask the technician.`, 'bad'); }
  else say(`${ip} calibrated: the 3D arm now follows the real arm.`, 'ok');
}

async function startControl() {
  if (!ws || ws.readyState !== WebSocket.OPEN || !S.robot.shadow) { say('Start the shadow first (Robot IP, Start shadow).', 'bad'); return false; }
  if (hw.calibration_needed) { say('The robot is NOT calibrated: press Calibrate robot first.', 'bad'); return false; }
  // the robot's own list of services and topics: everything control needs must be there
  lastList = { services: [], topics: [] };
  await callService('/rosapi/services', {}, 4000); await callService('/rosapi/topics', {}, 4000);
  const listed = lastList.services.length > 0;
  const missing = !listed ? [] : Object.values(SRV).filter(n => !lastList.services.includes(n))
    .concat([ACTION + '/goal', ACTION + '/result'].filter(n => !lastList.topics.includes(n)));
  if (missing.length) { say('Control is not possible: the robot does not have ' + missing.join(', ') + '. Send this message to the technician.', 'bad'); return false; }
  // the other robots ("Also move")
  const master = $('realip').value.trim(), others = alsoMove().filter(ip => ip !== master);
  let left = [];
  if (others.length) {
    say(`Connecting to the other robots: ${others.join(', ')}...`);
    const { connected, unreachable } = await F.connectFollowers(others);
    left = unreachable.map(ip => `${ip} (no answer)`);
    for (const r of connected.filter(r => !r.hw)) { left.push(`${r.ip} (no status)`); F.dropFollower(r); }
    const uncal = F.followers.filter(r => r.hw.calibration_needed);
    if (uncal.length) {
      if (confirm(`These robots are NOT calibrated: ${uncal.map(r => r.ip).join(', ')}.\n\nCalibrate them now? They move: axes 1, 2 and 3 ` +
          `to their limits and back (about 30 s).\n- Clear the space around them and keep at least 30 cm away.\n\nCancel = leave them out.`)) {
        say(`CALIBRATING ${uncal.map(r => r.ip).join(', ')}: keep at least 30 cm away.`, 'bad');
        const res = await Promise.all(uncal.map(r => r.calibrateWait()));
        uncal.forEach((r, i) => { if (!res[i].ok) { left.push(`${r.ip} (calibration: ${res[i].data})`); F.dropFollower(r); } });
      } else uncal.forEach(r => { left.push(`${r.ip} (not calibrated)`); F.dropFollower(r); });
    }
  }
  const names = [master].concat(F.followers.map(r => r.ip));
  if (!confirm(`DIGITAL TWIN: control the REAL robot${names.length > 1 ? 's' : ''} ${names.join(', ')}?\n\nThe programs you run on this page will move ${names.length > 1 ? 'them' : 'it'}.\n` +
    (left.length ? `Left out: ${left.join(', ')}.\n` : '') +
    (listed ? '' : '(The robot did not list its commands, so they could not be checked first.)\n') + `- Keep at least 30 cm away from the robot.\n- Close any other program connected to this robot (PyCharm, Niryo Studio).\n- Stop on this page cancels the robot's move; the power switch is the emergency stop.`)) { F.closeFollowers(); return false; }
  rb({ op: 'advertise', topic: ACTION + '/goal', type: 'niryo_one_msgs/RobotMoveActionGoal' });
  rb({ op: 'advertise', topic: ACTION + '/cancel', type: 'actionlib_msgs/GoalID' });
  subscribe(ACTION + '/result', 'niryo_one_msgs/RobotMoveActionResult', 0);
  subscribe('/niryo_one/robot_state', 'niryo_one_msgs/RobotState', 100);
  control = true; S.setRealControl(realCommand); showMode();
  say(`DIGITAL TWIN of ${names.join(', ')}: the programs on this page move the real robot${names.length > 1 ? 's' : ''}. Keep at least 30 cm away. Stop = cancel the move.` +
      (left.length ? ` Left out: ${left.join(', ')}.` : ''), 'bad');
  return true;
}
function stopControl(quiet) {
  if (!control) return;
  stopRealMotion(); control = false; F.closeFollowers(); S.setRealControl(null); showMode();
  for (const f of Object.values(goals)) f({ ok: false, data: 'control stopped' }); goals = {};
  if (!quiet) say('Digital twin stopped: the programs use the simulated robot again (the shadow still shows the real arm).');
}
let lastList = { services: [], topics: [] };

// ---------------------------------------------------------------- USB camera
let stream = null, video = null, canvas = null, ctx = null;
const caps = () => { try { return stream.getVideoTracks()[0].getCapabilities(); } catch (e) { return {}; } };
const track = () => stream && stream.getVideoTracks()[0];

export async function listCameras() {
  const sel = $('camsel');
  try {
    const devs = (await navigator.mediaDevices.enumerateDevices()).filter(d => d.kind === 'videoinput');
    const keep = sel.value;
    sel.innerHTML = '<option value="sim">Simulated station camera</option>' +
      devs.map((d, i) => `<option value="${d.deviceId}">${d.label || 'USB camera ' + (i + 1)}</option>`).join('');
    if ([...sel.options].some(o => o.value === keep)) sel.value = keep;
  } catch (e) { /* no camera access */ }
}

export async function useCamera(id) {
  stopCamera();
  if (id === 'sim') { say('Simulated station camera.'); return; }
  try {
    stream = await navigator.mediaDevices.getUserMedia({ video: {
      deviceId: id === 'any' ? undefined : { exact: id }, width: { ideal: 1280 }, height: { ideal: 720 } }, audio: false });
  } catch (e) {
    say('Camera not available: ' + e.message + ' (allow the camera for this site).', 'bad'); $('camsel').value = 'sim'; return;
  }
  video = document.createElement('video');
  video.muted = true; video.playsInline = true; video.srcObject = stream;
  await video.play().catch(() => {});
  canvas = document.createElement('canvas'); ctx = canvas.getContext('2d', { willReadFrequently: true });
  S.setExternalCamera(realFrame);
  const s = track().getSettings();
  say(`USB camera in use: ${track().label || 'camera'} (${s.width} x ${s.height}). The programs and the preview now use it.`, 'ok');
  listCameras();
}

export function stopCamera() {
  S.setExternalCamera(null);
  if (stream) stream.getTracks().forEach(t => t.stop());
  stream = null; video = null;
}

// Frames in the same layout as the simulated camera's (RGBA, bottom row first).
function realFrame(w, h) {
  if (!video || video.readyState < 2) return null;
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  ctx.save(); ctx.translate(0, h); ctx.scale(1, -1); ctx.drawImage(video, 0, 0, w, h); ctx.restore();
  return new Uint8Array(ctx.getImageData(0, 0, w, h).data.buffer);
}

export function cameraIsReal() { return !!stream; }

// Settings from the programs (cv2 property numbers, as in OpenCV).
const P = { AUTO_EXPOSURE: 21, EXPOSURE: 15, AUTO_WB: 44, WB_TEMPERATURE: 45, AUTOFOCUS: 39, FOCUS: 28, BRIGHTNESS: 10, CONTRAST: 11, SATURATION: 12 };
const scale = (v, lo, hi, range) => range ? range.min + (range.max - range.min) * Math.min(1, Math.max(0, (v - lo) / (hi - lo))) : undefined;

export async function cameraSet(prop, value) {
  const t = track(); if (!t) return { ok: false, applied: false };
  const c = caps(), adv = {};
  if (prop === P.AUTOFOCUS && c.focusMode) adv.focusMode = value >= 0.5 ? 'continuous' : 'manual';
  if (prop === P.FOCUS && c.focusDistance) { adv.focusMode = 'manual'; adv.focusDistance = scale(value, 0, 255, c.focusDistance); }
  if (prop === P.AUTO_EXPOSURE && c.exposureMode) adv.exposureMode = (value >= 2 || value === 0.75) ? 'continuous' : 'manual';
  if (prop === P.EXPOSURE && c.exposureTime) {
    adv.exposureMode = 'manual';
    // OpenCV on Windows uses log2(seconds) (e.g. -6); elsewhere a time in 100 us units.
    const t100us = value <= 0 ? Math.pow(2, value) * 10000 : value;
    adv.exposureTime = Math.min(c.exposureTime.max, Math.max(c.exposureTime.min, t100us));
  }
  if (prop === P.AUTO_WB && c.whiteBalanceMode) adv.whiteBalanceMode = value >= 0.5 ? 'continuous' : 'manual';
  if (prop === P.WB_TEMPERATURE && c.colorTemperature) {
    adv.whiteBalanceMode = 'manual';
    adv.colorTemperature = Math.min(c.colorTemperature.max, Math.max(c.colorTemperature.min, value));
  }
  if (prop === P.BRIGHTNESS && c.brightness) adv.brightness = scale(value, 0, 255, c.brightness);
  if (prop === P.CONTRAST && c.contrast) adv.contrast = scale(value, 0, 255, c.contrast);
  if (prop === P.SATURATION && c.saturation) adv.saturation = scale(value, 0, 255, c.saturation);
  if (!Object.keys(adv).length) return { ok: true, applied: false };
  try { await t.applyConstraints({ advanced: [adv] }); return { ok: true, applied: true }; }
  catch (e) { return { ok: true, applied: false, error: String(e) }; }
}

export function cameraGet(prop) {
  const t = track(); if (!t) return { value: null };
  const s = t.getSettings();
  if (prop === P.WB_TEMPERATURE && s.colorTemperature) return { value: s.colorTemperature };
  if (prop === P.FOCUS && s.focusDistance !== undefined && caps().focusDistance) {
    const r = caps().focusDistance; return { value: 255 * (s.focusDistance - r.min) / ((r.max - r.min) || 1) };
  }
  return { value: null };
}

// ---------------------------------------------------------------- page controls
// "Also move": lab robots ticked, plus any IPs typed, remembered in this browser
function alsoMove() {
  const ticked = [...document.querySelectorAll('#alsomove input[type=checkbox]:checked')].map(c => c.value);
  const typed = ($('alsoips').value.match(/\d{1,3}(\.\d{1,3}){3}/g) || []);
  return [...new Set(ticked.concat(typed))];
}
function saveAlso() { try { localStorage.setItem('sim_also', JSON.stringify({ ticked: [...document.querySelectorAll('#alsomove input[type=checkbox]:checked')].map(c => c.value), typed: $('alsoips').value })); } catch (e) {} }
function initAlso() {
  let saved = { ticked: [], typed: '' }; try { saved = JSON.parse(localStorage.getItem('sim_also') || 'null') || saved; } catch (e) {}
  const box = $('alsoboxes');
  for (const ip of F.LAB_ROBOTS) {
    const l = document.createElement('label'); l.title = 'Also move ' + ip + ' in DIGITAL TWIN mode';
    l.innerHTML = `<input type="checkbox" value="${ip}"${saved.ticked.includes(ip) ? ' checked' : ''}> ${ip.split('.').pop()}`;
    box.appendChild(l);
  }
  $('alsoips').value = saved.typed || '';
  box.onchange = saveAlso; $('alsoips').onchange = saveAlso;
}

export function initReal() {
  initAlso();
  $('shadowbtn').onclick = () => (S.robot.shadow || ws) ? stopShadow() : startShadow();
  $('calbtn').onclick = () => calibrateReal();
  $('realctl').onchange = async () => {
    if ($('realctl').checked) { if (!(await startControl())) $('realctl').checked = false; }
    else stopControl();
  };
  $('camsel').onchange = () => useCamera($('camsel').value);
  $('camsel').onfocus = () => listCameras();
  $('camfind').onclick = async () => {
    // Labels and device ids are only shown after the camera has been allowed once.
    try { const s = await navigator.mediaDevices.getUserMedia({ video: true }); s.getTracks().forEach(t => t.stop()); } catch (e) {
      say('Camera not allowed: ' + e.message, 'bad'); return;
    }
    await listCameras();
    if (!stream) say('Cameras found: choose one in the Camera list.');
  };
  try { const saved = localStorage.getItem('sim_real_ip'); if (saved) $('realip').value = saved; } catch (e) {}
  $('realip').onchange = () => { try { localStorage.setItem('sim_real_ip', $('realip').value.trim()); } catch (e) {} };
  listCameras();
}
