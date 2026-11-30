// Other robots for the digital twin: "Also move" under Real robot and camera.
//
// Each robot has its own rosbridge connection (ws://<IP>:9090), as the shadow robot does. While the digital
// twin is on, the program's moves, gripper, learning mode, tool, speed and calibration go to the shadow robot
// AND to these robots at the same time; every robot finishes before the program goes on, so they stay in step
// (as the lab program's threads do). Reading the robot (get_joints, get_pose) always reads the shadow robot.
// "followers:<command>" sends a command to these robots only (Follow Mode: the shadow robot is moved by hand
// and the others copy it).

const ACTION = '/niryo_one/commander/robot_action';
const SRV = { learning: '/niryo_one/activate_learning_mode', calibrate: '/niryo_one/calibrate_motors',
  tool: '/niryo_one/change_tool', speed: '/niryo_one/commander/set_max_velocity_scaling_factor' };
const CMD = { JOINTS: 1, POSE: 2, SHIFT: 5, TOOL: 6 };
const TOOLCMD = { OPEN: 1, CLOSE: 2 };
export const LAB_ROBOTS = ['192.168.1.102', '192.168.1.103', '192.168.1.104', '192.168.1.105', '192.168.1.106', '192.168.1.109'];
const wait = ms => new Promise(r => setTimeout(r, ms));

class Robot {
  constructor(ip) { this.ip = ip; this.ws = null; this.hw = null; this.pending = {}; this.goals = {}; this.n = 0; this.stoppedAt = 0; }

  open(timeout = 6000) {
    return new Promise(done => {
      let ws;
      try { ws = new WebSocket(`ws://${this.ip}:9090`); } catch (e) { done(false); return; }
      const t = setTimeout(() => { try { ws.close(); } catch (e) {} done(false); }, timeout);
      ws.onopen = () => {
        clearTimeout(t); this.ws = ws;
        this.rb({ op: 'subscribe', id: 'f_hw', topic: '/niryo_one/hardware_status', type: 'niryo_one_msgs/HardwareStatus', throttle_rate: 500, queue_length: 1 });
        this.rb({ op: 'advertise', topic: ACTION + '/goal', type: 'niryo_one_msgs/RobotMoveActionGoal' });
        this.rb({ op: 'advertise', topic: ACTION + '/cancel', type: 'actionlib_msgs/GoalID' });
        this.rb({ op: 'subscribe', id: 'f_res', topic: ACTION + '/result', type: 'niryo_one_msgs/RobotMoveActionResult', queue_length: 0 });
        done(true);
      };
      ws.onerror = () => {};
      ws.onclose = () => {
        clearTimeout(t); this.ws = null;
        for (const f of Object.values(this.pending)) f({ ok: false, data: 'connection closed' });
        for (const f of Object.values(this.goals)) f({ ok: false, data: 'connection closed' });
        this.pending = {}; this.goals = {}; done(false);
      };
      ws.onmessage = ev => { let m; try { m = JSON.parse(ev.data); } catch (e) { return; } this.onMessage(m); };
    });
  }
  close() { const w = this.ws; this.ws = null; if (w) { try { w.close(); } catch (e) {} } }
  rb(msg) { if (this.ws && this.ws.readyState === WebSocket.OPEN) this.ws.send(JSON.stringify(msg)); }

  onMessage(m) {
    if (m.op === 'service_response' && this.pending[m.id]) {
      const f = this.pending[m.id]; delete this.pending[m.id];
      const v = m.values || {}, bad = m.result === false || (typeof v.status === 'number' && (v.status < 0 || v.status >= 400));
      f(bad ? { ok: false, data: v.message || 'refused by the robot' } : { ok: true, data: v.message || null });
    } else if (m.op === 'publish' && m.topic === '/niryo_one/hardware_status') {
      this.hw = m.msg || {};
    } else if (m.op === 'publish' && m.topic === ACTION + '/result') {
      const id = m.msg.status && m.msg.status.goal_id && m.msg.status.goal_id.id, f = this.goals[id];
      if (!f) return; delete this.goals[id];
      const st = m.msg.status.status, r = m.msg.result || {};
      f(st === 3 ? { ok: true, data: null } :
        { ok: false, data: r.message || m.msg.status.text || (st === 2 || st === 8 ? 'move cancelled' : 'move refused by the robot') });
    }
  }
  call(service, args, timeout = 10000) {
    return new Promise(res => {
      if (!this.ws) { res({ ok: false, data: 'not connected' }); return; }
      const id = 'fsrv' + (++this.n);
      const t = setTimeout(() => { delete this.pending[id]; res({ ok: false, data: `no answer from ${service}` }); }, timeout);
      this.pending[id] = v => { clearTimeout(t); res(v); };
      this.rb({ op: 'call_service', id, service, args });
    });
  }
  goal(cmd, timeout = 60000) {
    return new Promise(res => {
      if (!this.ws) { res({ ok: false, data: 'not connected' }); return; }
      const id = 'browserf_' + Date.now() + '_' + (++this.n);
      const t = setTimeout(() => { delete this.goals[id]; res({ ok: false, data: 'did not finish the move in time' }); }, timeout);
      this.goals[id] = v => { clearTimeout(t); res(v); };
      this.rb({ op: 'publish', topic: ACTION + '/goal', msg: { goal_id: { id, stamp: { secs: 0, nsecs: 0 } }, goal: { cmd } } });
    });
  }
  cancel() { this.stoppedAt = performance.now(); this.rb({ op: 'publish', topic: ACTION + '/cancel', msg: { id: '', stamp: { secs: 0, nsecs: 0 } } }); }

  async calibrateWait() {
    // The robot may answer the calibration request only when it has finished (about 30 s), so the answer is not
    // waited for: the robot's own status (calibrating, then calibrated) decides. Up to 2 minutes.
    if (!this.hw || !this.hw.calibration_needed) return { ok: true, data: null };
    let answer = null;
    this.call(SRV.calibrate, { value: 1 }, 120000).then(r => { answer = r; });
    const t0 = performance.now();
    while (this.ws && performance.now() - t0 < 120000) {
      await wait(500);
      if (answer && !answer.ok && !(this.hw && this.hw.calibration_in_progress) && answer.data !== 'not connected') return answer;
      if (this.hw && !this.hw.calibration_in_progress && !this.hw.calibration_needed && performance.now() - t0 > 2000) return { ok: true, data: null };
    }
    return { ok: false, data: this.ws ? 'calibration did not finish in 2 minutes' : 'connection closed' };
  }

  async command(cmd, a) {
    if (performance.now() - this.stoppedAt < 2000 && /move|gripper|shift|calibrate/.test(cmd)) return { ok: false, data: 'stopped' };
    switch (cmd) {
      case 'calibrate': return this.calibrateWait();
      case 'change_tool': return this.call(SRV.tool, { value: Math.round(a[0]) });
      case 'set_arm_max_velocity': return this.call(SRV.speed, { value: Math.round(a[0]) });
      case 'set_learning_mode': return this.call(SRV.learning, { value: a[0] ? 1 : 0 });
      case 'open_gripper': case 'close_gripper':
        return this.goal({ cmd_type: CMD.TOOL, tool_cmd: { tool_id: Math.round(a[0]), cmd_type: cmd === 'open_gripper' ? TOOLCMD.OPEN : TOOLCMD.CLOSE,
          gripper_open_speed: Math.round(a[1] || 500), gripper_close_speed: Math.round(a[1] || 500) } });
      case 'move_joints': return this.goal({ cmd_type: CMD.JOINTS, joints: a.slice(0, 6).map(Number) });
      case 'move_pose': return this.goal({ cmd_type: CMD.POSE, position: { x: a[0], y: a[1], z: a[2] }, rpy: { roll: a[3], pitch: a[4], yaw: a[5] } });
      case 'shift_pose': return this.goal({ cmd_type: CMD.SHIFT, shift: { axis_number: Math.round(a[0]), value: a[1] } });
    }
    return { ok: true, data: null };      // reading commands and others: the shadow robot answers them
  }
}

// Commands every robot carries out (the others only go to the shadow robot).
export const SHARED = new Set(['calibrate', 'change_tool', 'set_arm_max_velocity', 'set_learning_mode', 'open_gripper',
  'close_gripper', 'move_joints', 'move_pose', 'shift_pose']);

export let followers = [];

// Connect to each IP. Returns { connected: [Robot], unreachable: [ip] } after the robots have reported their status.
export async function connectFollowers(ips) {
  closeFollowers();
  const robots = ips.map(ip => new Robot(ip));
  const ok = await Promise.all(robots.map(r => r.open()));
  const connected = robots.filter((r, i) => ok[i]), unreachable = robots.filter((r, i) => !ok[i]).map(r => r.ip);
  const t0 = performance.now();
  while (connected.some(r => !r.hw) && performance.now() - t0 < 3000) await wait(100);
  followers = connected;
  return { connected, unreachable };
}
// Connect more robots, keeping those already connected.
export async function addFollowers(ips) {
  const have = new Set(followers.map(r => r.ip)), robots = ips.filter(ip => !have.has(ip)).map(ip => new Robot(ip));
  const ok = await Promise.all(robots.map(r => r.open()));
  const connected = robots.filter((r, i) => ok[i]), unreachable = robots.filter((r, i) => !ok[i]).map(r => r.ip);
  const t0 = performance.now();
  while (connected.some(r => !r.hw) && performance.now() - t0 < 3000) await wait(100);
  followers = followers.concat(connected);
  return { connected, unreachable };
}
export function removeFollowers(keepIps) { for (const r of followers.filter(r => !keepIps.includes(r.ip))) dropFollower(r); }
export function dropFollower(r) { r.close(); followers = followers.filter(x => x !== r); }
export function closeFollowers() { for (const r of followers) r.close(); followers = []; }
export function cancelFollowers() { for (const r of followers) r.cancel(); }

// Send one command to every follower at the same time; returns the failures as "IP: reason" strings.
export async function toFollowers(cmd, a) {
  const res = await Promise.all(followers.map(r => r.command(cmd, a)));
  return res.map((r, i) => r.ok ? null : `${followers[i].ip}: ${r.data}`).filter(Boolean);
}
