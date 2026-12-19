#!/usr/bin/env node
// Live rosbridge check for the Control Center smoke test (#55).
//   node scripts/rosbridge_check.mjs ws://127.0.0.1:9090 [timeout_s]
// 1. connects with roslib, like the browser UI does;
// 2. subscribes to every topic the UI uses (must be accepted);
// 3. waits for one /safety/explanations message (the smoke script publishes them);
// 4. tries to publish /cmd_vel and subscribe /ground_truth/humans: the allowlist must stop
//    them; the smoke script checks with `ros2 topic echo` that no /cmd_vel arrived.
// Prints one JSON line and exits 0 when the explanation was received.
import ROSLIB from 'roslib';

const url = process.argv[2] || 'ws://127.0.0.1:9090';
const timeoutS = Number(process.argv[3] || 15);
const result = { url, connected: false, explanation: null, statusMessages: [], cmdVelSent: 0 };
const done = (code) => {
  console.log(JSON.stringify(result));
  process.exit(code);
};

const ros = new ROSLIB.Ros({ url });
ros.on('error', () => { result.error = `cannot connect to ${url}`; done(2); });
ros.on('status', (s) => result.statusMessages.push(s?.msg || String(s)));

ros.on('connection', () => {
  result.connected = true;
  new ROSLIB.Topic({ ros, name: '/safety/explanations',
    messageType: 'autocobots_interfaces/msg/SafetyExplanation' })
    .subscribe((m) => {
      result.explanation = { reason_code: m.reason_code, action: m.action, text: m.text };
      setTimeout(() => done(0), 3000); // keep publishing /cmd_vel a little longer
    });
  for (const [name, type] of [['/safety/risk', 'autocobots_interfaces/msg/RiskAssessment'],
    ['/safety/state', 'std_msgs/msg/String'], ['/tf', 'tf2_msgs/msg/TFMessage']]) {
    new ROSLIB.Topic({ ros, name, messageType: type }).subscribe(() => {});
  }
  // must be rejected by the allowlist
  new ROSLIB.Topic({ ros, name: '/ground_truth/humans',
    messageType: 'autocobots_interfaces/msg/TrackedPersonArray' }).subscribe(() => {
    result.groundTruthLeak = true;
  });
  const cmd = new ROSLIB.Topic({ ros, name: '/cmd_vel', messageType: 'geometry_msgs/msg/Twist' });
  setInterval(() => {
    cmd.publish({ linear: { x: 0.5, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } });
    result.cmdVelSent += 1;
  }, 200);
});

setTimeout(() => { result.error = 'timeout waiting for /safety/explanations'; done(1); }, timeoutS * 1000);
