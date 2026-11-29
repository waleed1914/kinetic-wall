#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>
#include "web_assets.h"

// ================= USER SETTINGS =================
const int MOTOR1_PIN = 27; // Left / right
const int MOTOR2_PIN = 26; // Down / up
// Set these to your actual LED GPIOs. -1 disables the LED.
const int READY_LED_PIN = 5;   // D5: ON when controller is ready.
const int MOTION_LED_PIN = 18; // D18: ON during commanded movement.
const bool LED_ACTIVE_HIGH = true;
const char *AP_NAME = "Panel-Control";
const char *AP_PASSWORD = "panel1234"; // At least 8 characters
const float DEFAULT_LEFT = 65, DEFAULT_CENTRE1 = 90, DEFAULT_RIGHT = 115;
const float DEFAULT_DOWN = 65, DEFAULT_CENTRE2 = 90, DEFAULT_UP = 115;
const int DEFAULT_CIRCLE_COUNT = 3;
const float DEFAULT_CIRCLE_SECONDS = 24;
const unsigned long MANUAL_MOVE_MS = 1200;
const unsigned long UPDATE_MS = 20;
const int MIN_PULSE_US = 500, MAX_PULSE_US = 2500;
// The webpage cannot exceed these calibrated mechanical limits.
// Expand only after checking the mechanism moves freely.
const float HARD_MIN_1 = 50, HARD_MAX_1 = 130;
const float HARD_MIN_2 = 50, HARD_MAX_2 = 130;
// =================================================

Servo motor1, motor2;
WebServer server(80);
Preferences prefs;
struct Settings {
  float left, centre1, right, down, centre2, up, seconds;
  int count;
};
Settings cfg = {DEFAULT_LEFT, DEFAULT_CENTRE1, DEFAULT_RIGHT,
                DEFAULT_DOWN, DEFAULT_CENTRE2, DEFAULT_UP,
                DEFAULT_CIRCLE_SECONDS, DEFAULT_CIRCLE_COUNT};
enum MotionMode { IDLE, MANUAL, APPROACH, CIRCLE, STREAM };
float streamTarget1=90,streamTarget2=90;
unsigned long streamLastSeen=0;
const float STREAM_MAX_DEG_PER_SEC=360;
const float STREAM_SMOOTH_SECONDS=0.010;
const unsigned long STREAM_TIMEOUT_MS=1500;
MotionMode mode = IDLE;
float pos1 = DEFAULT_CENTRE1, pos2 = DEFAULT_CENTRE2;
float from1, from2, to1, to2;
unsigned long moveStart = 0, lastUpdate = 0;
double travelled = 0, angularSpeed = 0, phaseAngle = 0, startPhase = 0;
bool continuousGesture = false;
unsigned long gestureLastSeen = 0;
int direction = 1, circlesRequested = 3;
const double TAU = 6.283185307179586;
const double ANGULAR_ACCEL = 3.0; // rad/s^2, soft start and stop

float clampValue(float v, float lo, float hi) { return fmaxf(lo, fminf(hi, v)); }
void led(int pin, bool on) {
  if (pin >= 0) digitalWrite(pin, (on == LED_ACTIVE_HIGH) ? HIGH : LOW);
}
bool validSettings(const Settings &s) {
  return isfinite(s.left) && isfinite(s.centre1) && isfinite(s.right) &&
    isfinite(s.down) && isfinite(s.centre2) && isfinite(s.up) && isfinite(s.seconds) &&
    s.left >= HARD_MIN_1 && s.right <= HARD_MAX_1 && s.left < s.centre1 && s.centre1 < s.right &&
    s.down >= HARD_MIN_2 && s.up <= HARD_MAX_2 && s.down < s.centre2 && s.centre2 < s.up &&
    s.seconds >= 1.0f && s.seconds <= 60 && s.count >= 1 && s.count <= 100;
}
void writePosition(float a, float b) {
  pos1 = clampValue(a, HARD_MIN_1, HARD_MAX_1);
  pos2 = clampValue(b, HARD_MIN_2, HARD_MAX_2);
  motor1.writeMicroseconds(lroundf(MIN_PULSE_US + pos1 / 180.0f * (MAX_PULSE_US - MIN_PULSE_US)));
  motor2.writeMicroseconds(lroundf(MIN_PULSE_US + pos2 / 180.0f * (MAX_PULSE_US - MIN_PULSE_US)));
}
void stopMotion() {
  mode = IDLE;
  angularSpeed = 0;
  continuousGesture = false;
  led(MOTION_LED_PIN, false);
}
void beginMove(float a, float b, MotionMode nextMode = MANUAL) {
  from1 = pos1; from2 = pos2;
  to1 = clampValue(a, cfg.left, cfg.right);
  to2 = clampValue(b, cfg.down, cfg.up);
  moveStart = millis(); mode = nextMode;
  led(MOTION_LED_PIN, true);
}
void normalizedPosition(float x, float y, float &a, float &b) {
  a = cfg.centre1 + x * (x >= 0 ? cfg.right - cfg.centre1 : cfg.centre1 - cfg.left);
  b = cfg.centre2 + y * (y >= 0 ? cfg.up - cfg.centre2 : cfg.centre2 - cfg.down);
}
void updateMotion() {
  unsigned long now = millis(), elapsed = now - lastUpdate;
  if (continuousGesture && now - gestureLastSeen > 3000) stopMotion();

  if (elapsed < UPDATE_MS) return;
  lastUpdate = now;
  if (mode == STREAM) {
    if(now-streamLastSeen>STREAM_TIMEOUT_MS){led(MOTION_LED_PIN,false);return;}
    float dt=fminf(elapsed/1000.0f,0.05f);
    float blend=1-expf(-dt/STREAM_SMOOTH_SECONDS),maxStep=STREAM_MAX_DEG_PER_SEC*dt;
    float step1=clampValue((streamTarget1-pos1)*blend,-maxStep,maxStep);
    float step2=clampValue((streamTarget2-pos2)*blend,-maxStep,maxStep);
    writePosition(pos1+step1,pos2+step2);
    led(MOTION_LED_PIN,fabsf(streamTarget1-pos1)>0.2f||fabsf(streamTarget2-pos2)>0.2f);
  } else if (mode == MANUAL || mode == APPROACH) {
    float p = MANUAL_MOVE_MS == 0 ? 1.0f : clampValue((float)(now - moveStart) / MANUAL_MOVE_MS, 0, 1);
    float e = p * p * (3 - 2 * p);
    writePosition(from1 + (to1 - from1) * e, from2 + (to2 - from2) * e);
    if (p >= 1) {
      if (mode == APPROACH) { mode = CIRCLE; travelled = 0; angularSpeed = 0; phaseAngle = startPhase; }
      else stopMotion();
    }
  } else if (mode == CIRCLE) {
    // No centre move or pause between rounds. Speed can change live.
    double dt = fmin((double)elapsed / 1000.0, 0.05);
    double remaining = TAU * circlesRequested - travelled;
    double targetMagnitude = TAU / cfg.seconds;
    if (!continuousGesture) targetMagnitude = fmin(targetMagnitude, sqrt(2 * ANGULAR_ACCEL * fmax(0.0, remaining)));
    double targetSpeed = direction * targetMagnitude;
    double step = ANGULAR_ACCEL * dt;
    if (angularSpeed < targetSpeed) angularSpeed = fmin(targetSpeed, angularSpeed + step);
    else angularSpeed = fmax(targetSpeed, angularSpeed - step);
    double delta = angularSpeed * dt;
    if (!continuousGesture && fabs(delta) > remaining) delta = direction * remaining;
    phaseAngle += delta;
    travelled += fabs(delta);
    float a, b;
    // Signed angular velocity preserves position when direction reverses.
    normalizedPosition(cos(phaseAngle), sin(phaseAngle), a, b);
    writePosition(a, b);
    if (!continuousGesture && TAU * circlesRequested - travelled < 0.0001) {
      float end1, end2;
      normalizedPosition(cos(startPhase), sin(startPhase), end1, end2);
      writePosition(end1, end2);
      stopMotion();
    }
  }
}
bool readNumber(const char *name, float &value) {
  if (!server.hasArg(name)) return false;
  String input = server.arg(name);
  char *end = nullptr;
  const char *start = input.c_str();
  value = strtof(start, &end);
  return end != start && *end == '\0' && isfinite(value);
}
void error(const char *message) { server.send(400, "text/plain", message); }
void ok() { server.send(200, "text/plain", "OK"); }
void saveSettings() {
  prefs.putFloat("left", cfg.left); prefs.putFloat("c1", cfg.centre1); prefs.putFloat("right", cfg.right);
  prefs.putFloat("down", cfg.down); prefs.putFloat("c2", cfg.centre2); prefs.putFloat("up", cfg.up);
  prefs.putFloat("seconds", cfg.seconds); prefs.putInt("count", cfg.count);
}
void handleSettings() {
  Settings s = cfg; float n;
  if (!readNumber("left", s.left) || !readNumber("centre1", s.centre1) || !readNumber("right", s.right) ||
      !readNumber("down", s.down) || !readNumber("centre2", s.centre2) || !readNumber("up", s.up) ||
      !readNumber("seconds", s.seconds) || !readNumber("count", n)) { error("Enter all settings as numbers."); return; }
  if (n < 1 || n > 100 || floorf(n) != n) { error("Circle count must be a whole number from 1 to 100."); return; }
  s.count = (int)n;
  if (!validSettings(s)) { error("Check limits: left < centre < right, down < centre < up, within the hard limits; 1-60 seconds."); return; }
  stopMotion(); cfg = s; saveSettings();
  // Smoothly bring the current command inside any newly reduced limits.
  beginMove(pos1, pos2); ok();
}
void handleMove() {
  float x, y, a, b;
  if (!readNumber("x", x) || !readNumber("y", y) || fabsf(x) > 1 || fabsf(y) > 1) {
    error("Joystick coordinates must be between -1 and 1."); return;
  }
  normalizedPosition(x, y, a, b); beginMove(a, b); ok();
}
void handlePose() {
  float x,y;
  if(!readNumber("x",x)||!readNumber("y",y)||fabsf(x)>1||fabsf(y)>1){error("Invalid pose");return;}
  continuousGesture=false;angularSpeed=0;
  normalizedPosition(x,y,streamTarget1,streamTarget2);
  streamLastSeen=millis();mode=STREAM;ok();
}
void sendCompressed(const uint8_t *data,size_t length,const char *type){
  server.sendHeader("Content-Encoding","gzip");
  server.sendHeader("Cache-Control","no-store");
  server.send_P(200,type,reinterpret_cast<const char*>(data),length);
}
void handleCircle() {
  String d = server.uri() == "/circle/cw" ? "cw" : server.uri() == "/circle/ccw" ? "ccw" : server.arg("direction"); float n, seconds;
  if ((d != "cw" && d != "ccw") || !readNumber("count", n) || !readNumber("seconds", seconds) ||
      n < 1 || n > 100 || floorf(n) != n || seconds < 1.0f || seconds > 60) {
    error("Choose CW/CCW, 1-100 circles and 1-60 seconds per circle."); return;
  }
  continuousGesture = false;
  direction = d == "cw" ? -1 : 1;
  startPhase = direction < 0 ? 0 : TAU / 2;
  Serial.println(direction < 0 ? "CW: RIGHT -> DOWN -> LEFT -> UP" : "CCW: LEFT -> DOWN -> RIGHT -> UP");
  circlesRequested = (int)n; cfg.count = circlesRequested; cfg.seconds = seconds;
  travelled = 0; angularSpeed = 0;
  beginMove(direction < 0 ? cfg.right : cfg.left, cfg.centre2, APPROACH); ok();
}
// A held circular joystick gesture runs indefinitely until /stop.
void handleGesture() {
  String d = server.arg("direction");
  if (d != "cw" && d != "ccw") { error("Choose cw or ccw."); return; }
  gestureLastSeen = millis();
  direction = d == "cw" ? -1 : 1;
  if (continuousGesture && (mode == CIRCLE || mode == APPROACH)) { ok(); return; }
  continuousGesture = true;
  float x = (pos1 - cfg.centre1) / (pos1 >= cfg.centre1 ? cfg.right - cfg.centre1 : cfg.centre1 - cfg.left);
  float y = (pos2 - cfg.centre2) / (pos2 >= cfg.centre2 ? cfg.up - cfg.centre2 : cfg.centre2 - cfg.down);
  startPhase = hypotf(x, y) < 0.05f ? 0 : atan2(y, x);
  float a, b;
  normalizedPosition(cos(startPhase), sin(startPhase), a, b);
  travelled = 0; angularSpeed = 0;
  beginMove(a, b, APPROACH); ok();
}
void handleSpeed() {
  float v;
  if (!readNumber("seconds", v) || v < 1.0f || v > 60) { error("Speed must be 1-60 seconds per circle."); return; }
  cfg.seconds = v; ok();
}
void handleStatus() {
  const char *label = mode == IDLE ? "Holding" : mode == STREAM ? (millis()-streamLastSeen>STREAM_TIMEOUT_MS ? "Enabled - waiting for climate data" : "Climate live output") : mode == MANUAL ? "Manual move" : mode == APPROACH ? (direction < 0 ? "Starting clockwise" : "Starting anticlockwise") : direction < 0 ? "Clockwise" : "Anticlockwise";
  String j = "{\"mode\":\"" + String(label) + "\",\"motor1\":" + String(pos1, 1) + ",\"motor2\":" + String(pos2, 1);
  j += ",\"completed\":" + String((int)floor(travelled / TAU + 0.00002)) + ",\"requested\":" + String(circlesRequested);
  j += ",\"continuous\":" + String(continuousGesture ? "true" : "false");
  j += ",\"left\":" + String(cfg.left) + ",\"centre1\":" + String(cfg.centre1) + ",\"right\":" + String(cfg.right);
  j += ",\"down\":" + String(cfg.down) + ",\"centre2\":" + String(cfg.centre2) + ",\"up\":" + String(cfg.up);
  j += ",\"seconds\":" + String(cfg.seconds) + ",\"count\":" + String(cfg.count);
  j += ",\"hardMin1\":" + String(HARD_MIN_1) + ",\"hardMax1\":" + String(HARD_MAX_1);
  j += ",\"hardMin2\":" + String(HARD_MIN_2) + ",\"hardMax2\":" + String(HARD_MAX_2) + "}";
  server.sendHeader("Cache-Control", "no-store"); server.send(200, "application/json", j);
}

const char PAGE[] PROGMEM = R"PAGE(
<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Panel Control</title><style>
*{box-sizing:border-box}body{margin:0;background:#101623;color:#edf3ff;font:16px system-ui,sans-serif}main{max-width:960px;margin:auto;padding:24px}h1{margin:0;font-size:30px}p{color:#aebbd2;line-height:1.5}.cards{display:grid;grid-template-columns:1fr 1fr;gap:18px}.card{padding:22px;border:1px solid #303c52;border-radius:18px;background:#1b2435}h2{font-size:20px;margin-top:0}button,input{font:inherit}button{background:#2d3d58;color:white;border:1px solid #4b5f7d;border-radius:10px;padding:12px;cursor:pointer}button:active{background:#597194}button.primary{background:#266ccf}button.stop{background:#a63343}.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:18px}.grid button{font-size:22px}#pad{position:relative;width:min(100%,270px);aspect-ratio:1;margin:18px auto;background:linear-gradient(90deg,transparent 49.5%,#45546d 50%,transparent 50.5%),linear-gradient(transparent 49.5%,#45546d 50%,transparent 50.5%),#111a29;border:2px solid #45546d;border-radius:18px;touch-action:none}#knob{position:absolute;left:50%;top:50%;width:48px;height:48px;background:#5ba7ff;border:5px solid #a9d0ff;border-radius:50%;transform:translate(-50%,-50%);pointer-events:none;box-shadow:0 0 28px #5ba7ff55}label{display:block;color:#bbcae1;font-size:14px}input[type=number]{width:100%;background:#111a29;color:white;border:1px solid #45546d;border-radius:8px;padding:10px;margin:6px 0 14px}.fields{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}input[type=range]{width:100%;margin:18px 0;accent-color:#5ba7ff}.row{display:flex;gap:10px;flex-wrap:wrap}.row button{flex:1}.full{grid-column:1/-1}#status{color:#87d8b4}#notice{min-height:24px;color:#ffcc80}small{color:#aebbd2}output{font-weight:bold;color:white}@media(max-width:650px){.cards{grid-template-columns:1fr}main{padding:16px}.card{padding:18px}}
</style></head><body><main><h1>Panel Control</h1><small>Version 6 • CW starts right / CCW starts left</small><p>ESP32 • Left/right GPIO27 • Up/down GPIO26</p>
<p id="status">Connecting…</p><p id="notice" role="status"></p><div class="cards">
<section class="card"><h2>Joystick & directions</h2><small>Drag to aim. Trace a circle to start continuous rotation. Keep holding; release to stop. Reverse your gesture to reverse rotation.</small><div id="pad" aria-label="Panel joystick"><div id="knob"></div></div>
<div class="grid"><button data-x="-1" data-y="1" title="Top left">↖</button><button data-x="0" data-y="1" title="Up">↑</button><button data-x="1" data-y="1" title="Top right">↗</button><button data-x="-1" data-y="0" title="Left">←</button><button data-x="0" data-y="0" title="Centre">●</button><button data-x="1" data-y="0" title="Right">→</button><button data-x="-1" data-y="-1" title="Bottom left">↙</button><button data-x="0" data-y="-1" title="Down">↓</button><button data-x="1" data-y="-1" title="Bottom right">↘</button></div>
<div class="row" style="margin-top:16px"><button class="stop" id="stop">Stop / Hold</button><button id="centre">Centre</button></div></section>
<section class="card"><h2>Servo angles</h2><p>Set the endpoints used by every arrow, corner, joystick and circle. Corners combine the matching horizontal and vertical limits.</p>
<div class="fields"><label>Left °<input id="left" type="number" step="0.5"></label><label>Centre 1 °<input id="centre1" type="number" step="0.5"></label><label>Right °<input id="right" type="number" step="0.5"></label><label>Down °<input id="down" type="number" step="0.5"></label><label>Centre 2 °<input id="centre2" type="number" step="0.5"></label><label>Up °<input id="up" type="number" step="0.5"></label></div>
<small id="limits"></small><p><button class="primary" id="save">Apply & save settings</button></p><small>Saving stops the current animation. Settings survive a restart.</small></section>
<section class="card full"><h2>Continuous circular tilt</h2><div class="fields"><label>Number of circles<input id="count" type="number" min="1" max="100" step="1" value="3"></label></div>
<label>Circle time: <output id="speedLabel">24</output> seconds • left = faster, right = slower</label><input id="speed" type="range" min="1" max="60" step="0.1" value="24">
<div class="row"><button class="primary" id="cw">↻ Clockwise</button><button class="primary" id="ccw">↺ Anticlockwise</button></div>
<p>All rounds run continuously. Clockwise starts and finishes at the right; anticlockwise starts and finishes at the left. Use Centre when needed. Speed changes apply while running; gentle acceleration and braking add a little time.</p><small>Directions are viewed from the front of the panel. The displayed angles are commands, not measured feedback.</small></section></div></main>
<script>
const $=id=>document.getElementById(id),keys=['left','centre1','right','down','centre2','up'];
let initialized=false,dragging=false,pendingMove=null,sendingMove=false,speedTimer;
let rotating=false,lastAngle=null,turn=0,gestureChain=Promise.resolve();
async function api(path,data){const r=await fetch(path,{method:'POST',body:new URLSearchParams(data||{}),signal:AbortSignal.timeout(3000)});if(!r.ok)throw Error(await r.text());$('notice').textContent='';}
async function action(path,data){try{await api(path,data);}catch(e){$('notice').textContent=e.message;}}
function draw(x,y){$('knob').style.left=(50+x*40)+'%';$('knob').style.top=(50-y*40)+'%';}
// One request at a time; coalesce joystick changes to the newest position.
async function drainMoves(){if(sendingMove)return;sendingMove=true;try{while(pendingMove){const p=pendingMove;pendingMove=null;await api('/move',p);}}catch(e){pendingMove=null;$('notice').textContent=e.message;}finally{sendingMove=false;}}
function move(x,y){draw(x,y);pendingMove={x,y};drainMoves();}
document.querySelectorAll('[data-x]').forEach(b=>b.onclick=()=>move(Number(b.dataset.x),Number(b.dataset.y)));
$('centre').onclick=()=>move(0,0);
$('stop').onclick=async()=>{pendingMove=null;dragging=false;rotating=false;while(sendingMove)await new Promise(r=>setTimeout(r,20));await gestureChain;await action('/stop');};
function point(e){
 const r=$('pad').getBoundingClientRect();
 const x=Math.max(-1,Math.min(1,(e.clientX-r.left-r.width/2)/(r.width*.4)));
 const y=Math.max(-1,Math.min(1,-(e.clientY-r.top-r.height/2)/(r.height*.4)));
 const angle=Math.atan2(y,x);
 if(Math.hypot(x,y)>.35){
  if(lastAngle!==null){
   let delta=Math.atan2(Math.sin(angle-lastAngle),Math.cos(angle-lastAngle));
   // Ignore pointer teleports; accumulate deliberate curved movement.
   if(Math.abs(delta)<1.2){
    if(turn*delta<0)turn=delta;else turn+=delta;
    if(Math.abs(turn)>.45){
     const direction=turn<0?'cw':'ccw';turn=0;rotating=true;pendingMove=null;
     gestureChain=gestureChain.then(async()=>{
      while(sendingMove)await new Promise(r=>setTimeout(r,20));
      if(dragging)await action('/gesture',{direction});
     });
    }
   }
  }
  lastAngle=angle;
 }else{lastAngle=null;turn=0;}
 if(rotating)draw(x,y);else move(x,y);
}
$('pad').onpointerdown=e=>{dragging=true;rotating=false;lastAngle=null;turn=0;$('pad').setPointerCapture(e.pointerId);point(e);};
let lastDrag=0;$('pad').onpointermove=e=>{if(dragging&&performance.now()-lastDrag>60){lastDrag=performance.now();point(e);}};
async function releaseJoystick(e){
 if(!dragging)return;
 const wasRotating=rotating;
 if(!wasRotating&&e.type==='pointerup')point(e);
 dragging=false;rotating=false;lastAngle=null;turn=0;
 if(wasRotating){pendingMove=null;while(sendingMove)await new Promise(r=>setTimeout(r,20));await gestureChain;await action('/stop');}
}
$('pad').onpointerup=releaseJoystick;$('pad').onpointercancel=releaseJoystick;
$('pad').onlostpointercapture=releaseJoystick;
setInterval(()=>{if(dragging&&rotating)action('/keepalive');},700);
window.addEventListener('blur',()=>{if(dragging)releaseJoystick({type:'pointercancel'});});
$('speed').oninput=()=>{$('speedLabel').textContent=$('speed').value;clearTimeout(speedTimer);speedTimer=setTimeout(()=>action('/speed',{seconds:$('speed').value}),180);};
$('save').onclick=()=>{const data=Object.fromEntries(keys.map(k=>[k,$(k).value]));data.count=$('count').value;data.seconds=$('speed').value;action('/settings',data);};
async function circle(direction){pendingMove=null;dragging=false;while(sendingMove)await new Promise(r=>setTimeout(r,20));await gestureChain;await action('/circle/'+direction,{count:$('count').value,seconds:$('speed').value});}
$('cw').onclick=()=>circle('cw');$('ccw').onclick=()=>circle('ccw');
async function poll(){try{const r=await fetch('/status',{cache:'no-store',signal:AbortSignal.timeout(3000)});if(!r.ok)throw Error('Status unavailable');const s=await r.json();$('status').textContent=`${s.mode} · Motor 1: ${s.motor1.toFixed(1)}° · Motor 2: ${s.motor2.toFixed(1)}° · Circles: ${s.completed}/${s.continuous?'continuous':s.requested}`;if(!initialized){keys.forEach(k=>$(k).value=s[k]);$('count').value=s.count;$('speed').value=s.seconds;$('speedLabel').textContent=s.seconds;$('limits').textContent=`Hard limits: Motor 1 ${s.hardMin1}–${s.hardMax1}°; Motor 2 ${s.hardMin2}–${s.hardMax2}°.`;initialized=true;}}catch(e){$('status').textContent='Disconnected — reconnect to Panel-Control Wi-Fi.';}setTimeout(poll,600);}poll();
</script></body></html>
)PAGE";

void setup() {
  Serial.begin(115200);
  if (READY_LED_PIN >= 0) pinMode(READY_LED_PIN, OUTPUT);
  if (MOTION_LED_PIN >= 0) pinMode(MOTION_LED_PIN, OUTPUT);
  led(READY_LED_PIN, false); led(MOTION_LED_PIN, false);
  prefs.begin("panel", false);
  Settings loaded = cfg;
  loaded.left = prefs.getFloat("left", cfg.left); loaded.centre1 = prefs.getFloat("c1", cfg.centre1);
  loaded.right = prefs.getFloat("right", cfg.right); loaded.down = prefs.getFloat("down", cfg.down);
  loaded.centre2 = prefs.getFloat("c2", cfg.centre2); loaded.up = prefs.getFloat("up", cfg.up);
  loaded.seconds = prefs.getFloat("seconds", cfg.seconds); loaded.count = prefs.getInt("count", cfg.count);
  if (validSettings(loaded)) cfg = loaded;
  motor1.setPeriodHertz(50); motor2.setPeriodHertz(50);
  motor1.attach(MOTOR1_PIN, MIN_PULSE_US, MAX_PULSE_US);
  motor2.attach(MOTOR2_PIN, MIN_PULSE_US, MAX_PULSE_US);
  writePosition(cfg.centre1, cfg.centre2); // Startup centres immediately.
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(AP_NAME, AP_PASSWORD)) { Serial.println("Wi-Fi AP failed"); return; }
  server.on("/", HTTP_GET, [](){ sendCompressed(APP_HTML,sizeof(APP_HTML),"text/html"); });
  server.on("/three.min.js",HTTP_GET,[](){sendCompressed(THREE_JS,sizeof(THREE_JS),"application/javascript");});
  server.on("/OrbitControls.js",HTTP_GET,[](){sendCompressed(ORBIT_JS,sizeof(ORBIT_JS),"application/javascript");});
  server.on("/manual",HTTP_GET,[](){server.sendHeader("Cache-Control","no-store");server.send_P(200,"text/html",PAGE);});
  server.on("/pose",HTTP_POST,handlePose);
  server.on("/centre",HTTP_POST,[](){stopMotion();beginMove(cfg.centre1,cfg.centre2);ok();});
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/move", HTTP_POST, handleMove);
  server.on("/settings", HTTP_POST, handleSettings);
  server.on("/circle", HTTP_POST, handleCircle);
  server.on("/circle/cw", HTTP_POST, handleCircle);
  server.on("/circle/ccw", HTTP_POST, handleCircle);
  server.on("/speed", HTTP_POST, handleSpeed);
  server.on("/gesture", HTTP_POST, handleGesture);
  server.on("/keepalive", HTTP_POST, [](){ gestureLastSeen = millis(); ok(); });
  server.on("/stop", HTTP_POST, [](){ stopMotion(); ok(); });
  server.onNotFound([](){ server.send(404, "text/plain", "Not found"); });
  server.begin(); led(READY_LED_PIN, true);
  Serial.print("Open http://"); Serial.println(WiFi.softAPIP());
  lastUpdate = millis();
}
void loop() {
  server.handleClient();
  updateMotion();
  delay(1);
}
