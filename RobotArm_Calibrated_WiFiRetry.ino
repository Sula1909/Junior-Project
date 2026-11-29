/*
  RobotArm_AbsoluteTargets.ino
  ESP32 + four DRV8825 drivers + AccelStepper

  IMPORTANT: This is OPEN-LOOP step counting, not position feedback.
  At every power-on, physically place:
    - Bridge at 90 degrees (supported safely)
    - Base disk at 0 degrees (straight ahead)
  The ESP32 then ASSUMES those positions. It cannot detect missed steps,
  belt slip, manual movement, or an incorrect starting position.

  Bridge software range: 90..170 degrees (estimated)
  Base disk software range: -90..+90 degrees (estimated)
  Base gear ratio estimate: 470-tooth gear / 20-tooth motor pulley = 23.5
  Bridge and wrist gear ratio estimate: 110 / 20 = 5.5
  Full step: DRV8825 MODE0/1/2 disconnected or LOW.

  Software STOP is a controlled deceleration, NOT an emergency stop.
  Keep a physical power cutoff accessible and support the arm against gravity.
  Disconnect laptop USB before connecting external 12V power, as in your setup.

  Wi-Fi AP: RobotArm-Demo / RobotArm2026 / http://192.168.4.1
  Library: AccelStepper
*/

#include <WiFi.h>
#include <WebServer.h>
#include <AccelStepper.h>
#include <math.h>

// ----------------- WIFI -----------------
const char AP_NAME[] = "RobotArm-Demo";
const char AP_PASSWORD[] = "RobotArm2026";

// ----------------- ORIGINAL PINS -----------------
constexpr uint8_t DIR_BL = 32, STEP_BL = 33;
constexpr uint8_t DIR_BR = 27, STEP_BR = 14;
constexpr uint8_t DIR_UP = 25, STEP_UP = 26;
constexpr uint8_t DIR_RE = 19, STEP_RE = 18;

// ----------------- MOTOR / GEAR CONFIGURATION -----------------
constexpr float MOTOR_FULL_STEPS = 200.0f;
constexpr int MICROSTEPS = 1;  // DRV8825 MODE pins LOW = full-step
constexpr float GEAR_BRIDGE = 110.0f / 20.0f;
constexpr float GEAR_WRIST  = 110.0f / 20.0f;
constexpr float GEAR_BASE   = 470.0f / 20.0f; // ESTIMATE: please verify tooth counts

// Empirical calibration based on the measured motion:
// Bridge: old calculated movement was about 20% too large.
// Base Disk: old calculated movement was about 2x too large.
// These factors should be rechecked with measured test movements.
constexpr float BRIDGE_MOTION_FACTOR = 1.20f;
constexpr float BASE_MOTION_FACTOR   = 2.00f;

// ----------------- ABSOLUTE POSITION RANGES -----------------
// Bridge must physically be at 90 degrees at startup.
constexpr float BRIDGE_BOOT_DEG = 90.0f;
constexpr float BRIDGE_MIN_DEG  = 90.0f;
constexpr float BRIDGE_MAX_DEG  = 170.0f;

// Base disk must physically face straight ahead at startup (0 degrees).
constexpr float BASE_BOOT_DEG = 0.0f;
constexpr float BASE_MIN_DEG  = -90.0f;
constexpr float BASE_MAX_DEG  = 90.0f;

// Motion settings retained from the tested version.
constexpr float MAX_SPEED = 50.0f; // driver pulses per second
constexpr float ACCEL = 180.0f;    // driver pulses per second squared
constexpr float MAX_WRIST_CLICK_DEG = 10.0f;

AccelStepper bridgeL(AccelStepper::DRIVER, STEP_BL, DIR_BL);
AccelStepper bridgeR(AccelStepper::DRIVER, STEP_BR, DIR_BR);
AccelStepper wrist(AccelStepper::DRIVER, STEP_UP, DIR_UP);
AccelStepper rotation(AccelStepper::DRIVER, STEP_RE, DIR_RE);
WebServer server(80);

unsigned long lastApRetryMs = 0;
constexpr unsigned long AP_RETRY_INTERVAL_MS = 5000;

bool startAccessPoint() {
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);

  WiFi.softAPdisconnect(true);
  delay(150);

  WiFi.softAPConfig(
      IPAddress(192, 168, 4, 1),
      IPAddress(192, 168, 4, 1),
      IPAddress(255, 255, 255, 0));

  for (int attempt = 1; attempt <= 5; ++attempt) {
    Serial.printf("Starting Wi-Fi AP (attempt %d/5)...\\n", attempt);

    if (WiFi.softAP(AP_NAME, AP_PASSWORD)) {
      delay(100);
      IPAddress ip = WiFi.softAPIP();

      if (ip[0] != 0) {
        Serial.print("Wi-Fi AP ready. IP: ");
        Serial.println(ip);
        return true;
      }
    }

    Serial.println("Wi-Fi AP start failed; retrying...");
    WiFi.softAPdisconnect(true);
    delay(700);
  }

  Serial.println("ERROR: Wi-Fi AP did not start after 5 attempts.");
  return false;
}

float stepsPerDegree(float gear) {
  return MOTOR_FULL_STEPS * MICROSTEPS * gear / 360.0f;
}

float bridgeStepsPerDegree() {
  return stepsPerDegree(GEAR_BRIDGE) / BRIDGE_MOTION_FACTOR;
}

float baseStepsPerDegree() {
  return stepsPerDegree(GEAR_BASE) / BASE_MOTION_FACTOR;
}

long bridgeMinSteps() { return 0; }
long bridgeMaxSteps() {
  return (long)floorf((BRIDGE_MAX_DEG - BRIDGE_BOOT_DEG) *
                      bridgeStepsPerDegree() + 0.00001f);
}
long baseMinSteps() {
  return (long)ceilf(BASE_MIN_DEG * baseStepsPerDegree() - 0.00001f);
}
long baseMaxSteps() {
  return (long)floorf(BASE_MAX_DEG * baseStepsPerDegree() + 0.00001f);
}

bool axisMoving(AccelStepper &motor) {
  return motor.distanceToGo() != 0 || fabsf(motor.speed()) > 0.001f;
}
bool bridgeMoving() {
  return axisMoving(bridgeL) || axisMoving(bridgeR);
}
bool anyMoving() {
  return bridgeMoving() || axisMoving(wrist) || axisMoving(rotation);
}

float bridgeTargetDeg = BRIDGE_BOOT_DEG;
bool bridgeWasStopped = false;

float estimatedBridgeDeg() {
  return BRIDGE_BOOT_DEG + bridgeL.currentPosition() / bridgeStepsPerDegree();
}
float estimatedBaseDeg() {
  return BASE_BOOT_DEG + rotation.currentPosition() / baseStepsPerDegree();
}

void controlledStopBridge() {
  bridgeL.stop();
  bridgeR.stop();
  bridgeWasStopped = true;
}
void stopAll() {
  controlledStopBridge();
  wrist.stop();
  rotation.stop();
}
void sendError(int code, const String &why) {
  server.send(code, "text/plain; charset=utf-8", why);
}

const char PAGE[] PROGMEM = R"HTML(
<!doctype html><html lang="en"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot Arm - Absolute Position Test</title>
<style>
*{box-sizing:border-box}body{margin:0 auto;padding:16px;max-width:620px;
font-family:Arial,sans-serif;background:#1b1e2c;color:#f3f4f9}
h1{font-size:24px}.card{background:#303447;padding:16px;border-radius:12px;margin:13px 0}
h2{margin:0 0 12px;font-size:18px}button{padding:11px 14px;border:0;
font-size:15px;font-weight:bold;border-radius:8px;color:#14171f;cursor:pointer;margin:4px 2px}
.go{background:#a6e3a1}.stop{background:#f49eb2}.stopall{background:#ffb075;width:100%}
input{font-size:17px;padding:8px;width:105px;border-radius:6px;border:none}
small,.muted{color:#d3d5e7;line-height:1.5}.warning{color:#ffd08c;line-height:1.5}
pre{white-space:pre-wrap;line-height:1.65}#result{min-height:20px;color:#ffe0a4}
</style></head><body>
<h1>Robot Arm Controller</h1>
<p class="warning"><b>Open-loop position estimates only.</b><br>
On every power-up, manually place Bridge at 90 degrees and Base Disk straight ahead (0 degrees).
Bridge range: 90 to 170 degrees. Base range: -90 to +90 degrees.
These are software limits, not physical limit switches. STOP is not an emergency stop.</p>
<div class="card"><h2>Bridge — absolute target</h2>
<label>Target angle: <input id="bridgeTarget" type="number" value="90" min="90" max="170" step="1"> °</label><br>
<button class="go" onclick="setTarget('BRIDGE','bridgeTarget')">Move Bridge to angle</button>
<button class="stop" onclick="stopMotor('BRIDGE')">Stop Bridge</button>
<p class="muted">Enter any target from 90° to 170°. Example: 120, then 150, then 90.</p>
</div>
<div class="card"><h2>Base Disk — absolute target</h2>
<label>Target angle: <input id="baseTarget" type="number" value="0" min="-90" max="90" step="1"> °</label><br>
<button class="go" onclick="setTarget('BASE_DISK','baseTarget')">Move Base Disk to angle</button>
<button class="stop" onclick="stopMotor('BASE_DISK')">Stop Base Disk</button>
<p class="muted">0° = straight ahead; -90° = left; +90° = right (assuming positive motor direction turns right).</p>
</div>
<div class="card"><h2>Wrist — relative movement (unchanged)</h2>
<label>Move by: <input id="wristDeg" type="number" value="5" min="0.5" max="10" step="0.5"> °</label>
<button class="go" onclick="moveWrist(1)">Forward</button>
<button class="go" onclick="moveWrist(-1)">Backward</button>
<button class="stop" onclick="stopMotor('UP')">Stop Wrist</button>
</div>
<div class="card"><button class="stopall" onclick="stopMotor('ALL')">STOP ALL (controlled deceleration)</button></div>
<div class="card"><h2>Status</h2><pre id="status">Connecting...</pre><p id="result"></p></div>
<script>
async function send(path,data){
 try{
  const response=await fetch(path,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams(data),cache:'no-store'});
  const msg=await response.text();document.getElementById('result').textContent=msg;
  await updateStatus();if(!response.ok)alert(msg);
 }catch(err){document.getElementById('result').textContent='Wi-Fi connection error';}
}
function setTarget(axis,inputId){
 const angle=Number(document.getElementById(inputId).value);
 if(!Number.isFinite(angle)){alert('Enter a valid angle');return;}
 send('/target',{axis:axis,angle:String(angle)});
}
function moveWrist(sign){
 const deg=Number(document.getElementById('wristDeg').value);
 if(!Number.isFinite(deg)||deg<0.5||deg>10){alert('Wrist movement must be 0.5 - 10 degrees');return;}
 send('/wrist',{sign:String(sign),deg:String(deg)});
}
function stopMotor(axis){send('/stop',{axis:axis});}
async function updateStatus(){
 try{
  const response=await fetch('/status',{cache:'no-store'});if(!response.ok)throw Error();
  const s=await response.json();
  document.getElementById('status').textContent=
   'Moving: '+(s.moving?'YES':'NO')+'\n'+
   'Bridge estimated position: '+s.bridge_deg.toFixed(2)+'°\n'+
   'Bridge target: '+s.bridge_target_deg.toFixed(2)+'°\n'+
   'Bridge step count: '+s.bridge_steps+' / '+s.bridge_max_steps+'\n'+
   'Base Disk estimated position: '+s.base_deg.toFixed(2)+'°\n'+
   'Base Disk step count: '+s.base_steps+' (limits '+s.base_min_steps+' .. '+s.base_max_steps+')\n'+
   'Wrist relative position: '+s.wrist_deg.toFixed(2)+'°';
 }catch(e){document.getElementById('status').textContent='ESP32 disconnected';}
}
setInterval(updateStatus,1000);updateStatus();
</script></body></html>
)HTML";

void handleTarget() {
  if (!server.hasArg("axis") || !server.hasArg("angle")) {
    sendError(400, "Missing axis or angle"); return;
  }
  if (anyMoving()) {
    sendError(409, "Wait until the previous movement has finished"); return;
  }
  const String axis = server.arg("axis");
  const float angle = server.arg("angle").toFloat();
  if (!isfinite(angle)) { sendError(400, "Invalid angle"); return; }

  if (axis == "BRIDGE") {
    if (angle < BRIDGE_MIN_DEG || angle > BRIDGE_MAX_DEG) {
      sendError(409, "Bridge limit: target must be between 90 and 170 degrees"); return;
    }
    long target = lroundf((angle - BRIDGE_BOOT_DEG) * bridgeStepsPerDegree());
    if (target < bridgeMinSteps()) target = bridgeMinSteps();
    if (target > bridgeMaxSteps()) target = bridgeMaxSteps();
    bridgeL.moveTo(target);
    bridgeR.moveTo(target);
    bridgeTargetDeg = angle;
    bridgeWasStopped = false;
  } else if (axis == "BASE_DISK") {
    if (angle < BASE_MIN_DEG || angle > BASE_MAX_DEG) {
      sendError(409, "Base Disk limit: target must be between -90 and +90 degrees"); return;
    }
    long target = lroundf((angle - BASE_BOOT_DEG) * baseStepsPerDegree());
    if (target < baseMinSteps()) target = baseMinSteps();
    if (target > baseMaxSteps()) target = baseMaxSteps();
    rotation.moveTo(target);
  } else {
    sendError(400, "Unknown axis"); return;
  }
  server.send(200, "text/plain", "Absolute target accepted");
}

void handleWrist() {
  if (!server.hasArg("sign") || !server.hasArg("deg")) {
    sendError(400, "Missing wrist arguments"); return;
  }
  if (anyMoving()) { sendError(409, "Wait until the previous movement has finished"); return; }
  const int sign = server.arg("sign").toInt();
  const float deg = server.arg("deg").toFloat();
  if ((sign != 1 && sign != -1) || !isfinite(deg) ||
      deg < 0.5f || deg > MAX_WRIST_CLICK_DEG) {
    sendError(400, "Wrist movement must be 0.5..10 degrees"); return;
  }
  long delta = lroundf(sign * deg * stepsPerDegree(GEAR_WRIST));
  if (delta == 0) { sendError(409, "Movement is less than one motor step"); return; }
  wrist.move(delta);
  server.send(200, "text/plain", "Wrist movement accepted");
}

void handleStop() {
  if (!server.hasArg("axis")) { sendError(400, "Missing axis"); return; }
  const String axis = server.arg("axis");
  if (axis == "ALL") stopAll();
  else if (axis == "BRIDGE") controlledStopBridge();
  else if (axis == "BASE_DISK") rotation.stop();
  else if (axis == "UP") wrist.stop();
  else { sendError(400, "Unknown axis"); return; }
  server.send(200, "text/plain", "Controlled deceleration requested — not an emergency stop");
}

void handleStatus() {
  String json = "{";
  json += "\"moving\":"; json += anyMoving() ? "true" : "false";
  json += ",\"bridge_deg\":"; json += String(estimatedBridgeDeg(), 2);
  json += ",\"bridge_target_deg\":"; json += String(bridgeTargetDeg, 2);
  json += ",\"bridge_steps\":"; json += String(bridgeL.currentPosition());
  json += ",\"bridge_max_steps\":"; json += String(bridgeMaxSteps());
  json += ",\"base_deg\":"; json += String(estimatedBaseDeg(), 2);
  json += ",\"base_steps\":"; json += String(rotation.currentPosition());
  json += ",\"base_min_steps\":"; json += String(baseMinSteps());
  json += ",\"base_max_steps\":"; json += String(baseMaxSteps());
  json += ",\"wrist_deg\":";
  json += String(wrist.currentPosition() / stepsPerDegree(GEAR_WRIST), 2);
  json += "}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void setup() {
  Serial.begin(115200);

  // Preserve the original physical direction settings.
  // Bridge Forward: BL DIR LOW, BR DIR HIGH. Wrist Forward: DIR LOW.
  // Base positive direction preserves the original RE Forward direction (DIR HIGH).
  bridgeL.setPinsInverted(true, false, false);
  bridgeR.setPinsInverted(false, false, false);
  wrist.setPinsInverted(true, false, false);
  rotation.setPinsInverted(false, false, false);

  AccelStepper *all[] = {&bridgeL, &bridgeR, &wrist, &rotation};
  for (auto motor : all) {
    motor->setMaxSpeed(MAX_SPEED);
    motor->setAcceleration(ACCEL);
    motor->setMinPulseWidth(4);
    motor->setCurrentPosition(0);
  }

  bool apOk = startAccessPoint();
  if (apOk) {
    Serial.println("Connect to RobotArm-Demo, then open http://192.168.4.1");
  } else {
    Serial.println("Web server is running, but Wi-Fi AP is not currently available.");
  }
  Serial.print("Bridge max steps from 90 deg: "); Serial.println(bridgeMaxSteps());
  Serial.print("Base step limits: "); Serial.print(baseMinSteps());
  Serial.print(" .. "); Serial.println(baseMaxSteps());

  server.on("/", HTTP_GET, []() { server.send(200, "text/html; charset=utf-8", PAGE); });
  server.on("/target", HTTP_POST, handleTarget);
  server.on("/wrist", HTTP_POST, handleWrist);
  server.on("/stop", HTTP_POST, handleStop);
  server.on("/status", HTTP_GET, handleStatus);
  server.begin();
}

void loop() {
  server.handleClient();

  // If AP startup failed during power-up, periodically retry it.
  // A valid AP IP is 192.168.4.1; 0.0.0.0 means it is not ready.
  if (WiFi.getMode() != WIFI_AP || WiFi.softAPIP()[0] == 0) {
    if (millis() - lastApRetryMs >= AP_RETRY_INTERVAL_MS) {
      lastApRetryMs = millis();
      Serial.println("Wi-Fi AP unavailable; attempting restart...");
      startAccessPoint();
    }
  }

  // After a controlled Bridge stop, make the attained step count the new
  // reference target so the next absolute command starts from the stopped point.
  if (bridgeWasStopped && !bridgeMoving()) {
    bridgeTargetDeg = estimatedBridgeDeg();
    bridgeWasStopped = false;
  }

  // Bridge software step fences. They do NOT measure the real mechanical angle.
  const long bTop = bridgeMaxSteps();
  if ((bridgeL.currentPosition() >= bTop && bridgeL.speed() > 0) ||
      (bridgeL.currentPosition() <= bridgeMinSteps() && bridgeL.speed() < 0)) {
    bridgeL.setCurrentPosition(bridgeL.currentPosition());
  } else bridgeL.run();

  if ((bridgeR.currentPosition() >= bTop && bridgeR.speed() > 0) ||
      (bridgeR.currentPosition() <= bridgeMinSteps() && bridgeR.speed() < 0)) {
    bridgeR.setCurrentPosition(bridgeR.currentPosition());
  } else bridgeR.run();

  // Base Disk software step fences: estimated -90..+90 degree range.
  if ((rotation.currentPosition() >= baseMaxSteps() && rotation.speed() > 0) ||
      (rotation.currentPosition() <= baseMinSteps() && rotation.speed() < 0)) {
    rotation.setCurrentPosition(rotation.currentPosition());
  } else rotation.run();

  wrist.run();
}
