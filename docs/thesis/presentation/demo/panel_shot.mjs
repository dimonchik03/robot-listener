// Screenshot of the robot's web panel (http://localhost:8080) with headless Chrome over the DevTools protocol.
//
//   node panel_shot.mjs <out.png> <profile-dir> [text to wait for]
//
// Waits until the panel is connected and, when given, until the text (for example the state «Їду до цілі»)
// is on the page. A throw-away profile directory keeps it away from the user's own browser profile.
import { spawn } from 'node:child_process';
import { writeFileSync } from 'node:fs';

const [out, profile, waitText = ''] = process.argv.slice(2);
const port = 9333;
const chrome = spawn('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',
  ['--headless=new', `--remote-debugging-port=${port}`, `--user-data-dir=${profile}`, '--no-first-run',
   '--hide-scrollbars', 'about:blank'], { stdio: 'ignore' });
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));
let targets;
for (let i = 0; i < 60 && !targets; i++) {
  try { targets = await (await fetch(`http://127.0.0.1:${port}/json`)).json(); } catch { await sleep(250); }
}
const ws = new WebSocket(targets.find(t => t.type === 'page').webSocketDebuggerUrl);
await new Promise(resolve => ws.addEventListener('open', resolve));
let id = 0;
const pending = new Map();
ws.addEventListener('message', event => {
  const message = JSON.parse(event.data);
  if (message.id && pending.has(message.id)) { pending.get(message.id)(message.result); pending.delete(message.id); }
});
const send = (method, params = {}) => new Promise(resolve => {
  pending.set(++id, resolve);
  ws.send(JSON.stringify({ id, method, params }));
});
await send('Emulation.setDeviceMetricsOverride', { width: 1040, height: 760, deviceScaleFactor: 2, mobile: false });
await send('Page.navigate', { url: 'http://localhost:8080/' });
const deadline = Date.now() + 45000;
let seen = false;
while (Date.now() < deadline && !seen) {
  const reply = await send('Runtime.evaluate', { expression: 'document.body ? document.body.innerText : ""', returnByValue: true });
  const text = (reply.result && reply.result.value) || '';
  seen = text.includes('Робот на зв') && (!waitText || text.includes(waitText));
  if (!seen) await sleep(200);
}
await sleep(300);
const shot = await send('Page.captureScreenshot', { format: 'png' });
writeFileSync(out, Buffer.from(shot.data, 'base64'));
console.log(seen ? 'captured' : 'captured after timeout', out);
ws.close();
chrome.kill();
