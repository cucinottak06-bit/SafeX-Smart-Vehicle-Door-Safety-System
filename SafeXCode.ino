#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>

void resetRC();
void closeDoors();
void requestOpen();
float readDistance(int trig, int echo);
void sampleSensors();
float smoothDistance(float previous, float current);
void cancelOpening(const char *reason, bool fault);
int openingAngle(float cm);
void openSelectedDoor(int side, float cm);
void setup();
void loop();


// SafeX parking-only prototype. Remove motor driver and DC motor power.
// Physical RC circuit enabled. Test its charge/discharge before using the doors.
const bool USE_PHYSICAL_RC = true;
// Leave false for USB-only demonstration. Disconnect both servo connectors.
// Enable only after connecting an intact, regulated servo supply with common ground.
const bool ENABLE_PHYSICAL_SERVOS = true;
const int RC_OUT = 21, RC_IN = 34; // If resistor is still on GPIO13, set RC_OUT to 13.
const int RC_RESET_MV = 200, RC_READY_MV = 1300;
const unsigned long RC_LIMIT = 12000, DEMO_DELAY = 500, DOOR_SETTLE = 650;
const int LEFT_SERVO = 18, RIGHT_SERVO = 19;
const int L_TRIG = 23, L_ECHO = 22, R_TRIG = 17, R_ECHO = 16;
const int LEFT_CLOSED = 85; // Re-index horn at CLOSE; fine-tune with door detached.
const int RIGHT_CLOSED = 100;
const int LEFT_DIRECTION = -1;
const int RIGHT_DIRECTION = 1; // Reversed from previous version.
// Prototype calibration: servo offsets, not measured physical door angles.
const int SMALL_ANGLE = 25, MEDIUM_ANGLE = 40, FULL_ANGLE = 60;
const float MEDIUM_CLEARANCE = 8.0, FULL_CLEARANCE = 10.0;
const float MIN_CLEARANCE = 5.0;
const unsigned long PING_GAP = 100; // Alternate sensors; 200 ms per sensor.
const unsigned long SCAN_LIMIT = 8000; // Total retry window for finding valid clearance.
const char *openingStatus = "Doors closed - press OPEN";
WebServer server(80);
Servo leftServo, rightServo;
float distanceL = -1, distanceR = -1;
float displayL = -1, displayR = -1;
float historyL[3] = {-1, -1, -1}, historyR[3] = {-1, -1, -1};
float filteredL = -1, filteredR = -1;
unsigned long lastValidL = 0, lastValidR = 0;

// Rolling median of up to three valid readings. No consecutive-clear gate.
float filterReading(float *history, float current) {
  if (current < 0) return -1;
  history[2] = history[1]; history[1] = history[0]; history[0] = current;
  float a[3]; int n = 0;
  for (int i = 0; i < 3; ++i) if (history[i] >= 0) a[n++] = history[i];
  for (int i = 0; i < n; ++i) for (int j = i+1; j < n; ++j) {
    if (a[j] < a[i]) { float t = a[i]; a[i] = a[j]; a[j] = t; }
  }
  return a[(n-1)/2];
}
unsigned long sampledL = 0, sampledR = 0, lastPing = 0;
unsigned long requestedAt = 0, closedAt = 0, rcSampleAt = 0, chargeAt = 0;
bool pingLeft = true, leftOpen = false, rightOpen = false;
bool autoPending = false, rcCharging = false, rcFault = false;
int rcMv = 0;
int leftAngle = 0, rightAngle = 0;
int selectedSide = 0; // -1 left, +1 right, 0 none

void resetRC() {
  if (USE_PHYSICAL_RC) digitalWrite(RC_OUT, LOW);
  rcCharging = false;
  selectedSide = 0;
  rcFault = false;
}
void closeDoors() {
  if (leftOpen || rightOpen) closedAt = millis();
  if (ENABLE_PHYSICAL_SERVOS) {
    leftServo.write(LEFT_CLOSED);
    rightServo.write(RIGHT_CLOSED);
  }
  leftOpen = rightOpen = false;
  leftAngle = rightAngle = 0;
}
void requestOpen() {
  if (autoPending) return;
  closeDoors();
  resetRC();
  requestedAt = millis();
  openingStatus = "Checking clearance";
  autoPending = true;
}
float readDistance(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long us = pulseIn(echo, HIGH, 18000);
  if (us == 0) return -1; // No echo: unknown, NOT safe clearance.
  float cm = us * 0.0343f / 2.0f;
  return (cm >= 2 && cm <= 300) ? cm : -1;
}

// Smooth increases; show closer objects immediately.
// Missing echoes never authorize opening; dashboard briefly holds last value marked *.
float smoothDistance(float previous, float current) {
  if (current < 0) return -1;
  if (previous < 0 || current <= previous) return current;
  return previous + 0.25f * (current - previous);
}
void sampleSensors() {
  if (millis() - lastPing < PING_GAP) return;
  lastPing = millis();
  if (pingLeft) {
    distanceL = readDistance(L_TRIG, L_ECHO); sampledL = millis();
    if (distanceL >= 0) {
      lastValidL = sampledL;
      filteredL = filterReading(historyL, distanceL);
      displayL = smoothDistance(displayL, min(distanceL, filteredL));
    } else { filteredL = -1; if (millis()-lastValidL >= 450) displayL = -1; }
  } else {
    distanceR = readDistance(R_TRIG, R_ECHO); sampledR = millis();
    if (distanceR >= 0) {
      lastValidR = sampledR;
      filteredR = filterReading(historyR, distanceR);
      displayR = smoothDistance(displayR, min(distanceR, filteredR));
    } else { filteredR = -1; if (millis()-lastValidR >= 450) displayR = -1; }
  }
  pingLeft = !pingLeft;
}
void cancelOpening(const char *reason, bool fault) {
  autoPending = false;
  resetRC();
  rcFault = fault;
  openingStatus = reason;
}

// Convert clearance to a calibrated servo opening offset.
int openingAngle(float cm) {
  if (cm < MIN_CLEARANCE) return 0;
  if (cm < MEDIUM_CLEARANCE) return SMALL_ANGLE;
  if (cm < FULL_CLEARANCE) return MEDIUM_ANGLE;
  return FULL_ANGLE;
}

void openSelectedDoor(int side, float cm) {
  int angle = openingAngle(cm);
  if (angle == 0) return;
  if (side == -1) {
    if (ENABLE_PHYSICAL_SERVOS) {
      rightServo.write(RIGHT_CLOSED);
      leftServo.write(constrain(LEFT_CLOSED + LEFT_DIRECTION * angle, 0, 180));
    }
    leftAngle = angle; rightAngle = 0;
    leftOpen = true; rightOpen = false;
  } else if (side == 1) {
    if (ENABLE_PHYSICAL_SERVOS) {
      leftServo.write(LEFT_CLOSED);
      rightServo.write(constrain(RIGHT_CLOSED + RIGHT_DIRECTION * angle, 0, 180));
    }
    rightAngle = angle; leftAngle = 0;
    rightOpen = true; leftOpen = false;
  }
}

const char PAGE[] PROGMEM =
"\n"
"<!DOCTYPE html><html><head><meta charset=\"UTF-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>SafeX</title><style>\n"
"*{box-sizing:border-box}body{margin:0;background:#100d10;color:#f3f5f8;font:16px system-ui;overscroll-behavior:none}main{max-width:680px;margin:auto;padding:20px}h1{margin:0;font-size:32px;letter-spacing:-1px}small{color:#99a6b5}.row{display:flex;justify-content:space-between;align-items:center;gap:12px}.panel{background:#1c171b;border:1px solid #3a2c32;border-radius:20px;padding:16px;margin-top:16px}.dist{flex:1;text-align:center}.dist b{display:block;font-size:26px;margin:8px 0}.drive{display:grid;grid-template-columns:minmax(96px,0.85fr) minmax(120px,1.3fr);gap:16px;align-items:center}.pedals{display:grid;gap:12px}button{color:white;border:1px solid #475361;background:#29333f;border-radius:14px;min-height:52px;font:700 14px system-ui;touch-action:none;user-select:none;-webkit-user-select:none;cursor:pointer}button:active,.pressed{background:#53657a!important;transform:scale(.97)}.pedal{display:flex;flex-direction:column;align-items:center;justify-content:center;min-height:96px;gap:3px}.pedal svg{width:36px;height:36px}.forward{background:#87202a;border-color:#b52d37}.reverse{background:#343d4b}.park{display:block;width:100%;background:#ad303b;border-color:#d4515e;margin-top:20px;font-size:17px}.resume{background:#87202a;width:100%;margin-top:16px}.wheel{max-width:250px;width:100%;aspect-ratio:1;margin:auto;touch-action:none;user-select:none;-webkit-user-select:none}.wheel svg{display:block;width:100%;height:100%;pointer-events:none}.hint{text-align:center;color:#9ea9b8;font-size:12px;margin-top:10px}.hidden{display:none!important}.vehicle{width:114px;height:200px;border:3px solid #b3bfcc;border-radius:32px;position:relative;margin:26px auto;background:#485363}.glass{position:absolute;left:14px;right:14px;top:23px;height:38px;border-radius:15px 15px 6px 6px;background:#161e27}.glass.back{top:auto;bottom:23px;height:30px}.door{position:absolute;width:16px;height:75px;top:67px;background:#a4b2c0;border:1px solid #e0e8ef;transition:transform .3s}.door.left{left:-9px;transform-origin:top right}.door.right{right:-9px;transform-origin:top left}.door.left.open{transform:rotate(60deg);background:#ff454b}.door.right.open{transform:rotate(-60deg);background:#ff454b}.safe{color:#ff454b}.blocked{color:#ff8d97}.status{text-align:center;min-height:24px;margin-top:12px;color:#c7d2df}.eyebrow{font-size:11px;letter-spacing:2px;color:#98a8b8}.retry{width:100%;margin-top:12px}#online{font-size:12px}\n"
"\n"
".cluster{background:#0d0507;border:1px solid #642129;border-radius:12px;padding:18px 12px 14px;color:#ff4148;box-shadow:inset 0 0 30px #25090c;font-family:ui-monospace,Consolas,monospace;position:relative;overflow:hidden}\n"
".cluster:after{content:'';position:absolute;inset:0;pointer-events:none;background:repeating-linear-gradient(0deg,transparent 0 3px,#0002 3px 4px)}\n"
".clusterTop{display:flex;justify-content:space-between;font-size:11px;letter-spacing:2px;border-bottom:1px solid #632027;padding-bottom:10px}\n"
".clusterGrid{display:grid;grid-template-columns:1fr 1.25fr 1fr;gap:3px;align-items:center;text-align:center;margin:16px 0}\n"
".clusterCar{overflow:visible;display:block;width:100%;height:auto;color:#ff343d;filter:drop-shadow(0 0 5px #d91e3244)}\n"
".clusterValue{font-size:clamp(17px,5vw,30px);font-weight:700;white-space:nowrap}.clusterLabel{font-size:10px;letter-spacing:1px;margin-bottom:7px}.clusterUnit{font-size:11px}.cluster .status{font:700 16px ui-monospace,Consolas,monospace;color:#ff454b;min-height:38px;text-transform:uppercase;line-height:1.35;margin:4px 0 0}.cluster .hint{color:#e46b70;font-family:inherit}.rearDoor{transition:transform .35s ease;transform-box:view-box}.rearDoor.left{transform-origin:92px 330px}.rearDoor.right{transform-origin:338px 330px}.rearDoor.left.open{transform:rotate(var(--angle,0deg))}.rearDoor.right.open{transform:rotate(var(--angle,0deg))}\n"
"#startup{position:fixed;inset:0;background:#0b0406;z-index:10;display:flex;flex-direction:column;align-items:center;justify-content:center;color:#ff3b43;text-align:center;transition:opacity .45s ease;overflow:hidden}#startup .clusterCar{width:min(38vw,160px);animation:ignite .8s ease both}#startup h1{font:italic 800 46px system-ui;letter-spacing:-2px;margin:18px 0 4px}#startup .bootText{font:12px ui-monospace,monospace;letter-spacing:3px}#startup .bootLine{width:140px;height:2px;background:#401016;margin-top:22px;overflow:hidden}#startup .bootLine:after{content:'';display:block;height:100%;background:#ff4148;animation:boot 1.5s linear both;transform-origin:left}#startup.fade{opacity:0;pointer-events:none}@keyframes ignite{from{opacity:0;transform:scale(.92)}to{opacity:1;transform:scale(1)}}@keyframes boot{from{transform:scaleX(0)}to{transform:scaleX(1)}}\n"
".safe{color:#77d7aa}.blocked{color:#ff777d}\n"
".doorActions{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-top:16px}\n"
".doorActions button{width:100%;margin:0}\n"
".doorActions .openAction{background:#87202a;border-color:#b52d37}\n"
".doorActions .closeAction{background:#343039;border-color:#51414a}\n"
".doorActions button:disabled{opacity:.45;cursor:default}\n"
"</style></head><body><div id=\"startup\" aria-label=\"SafeX startup\"><svg class=\"clusterCar\" viewBox=\"0 0 425 565\" role=\"img\" aria-label=\"Top view car dashboard icon\"><g fill=\"currentColor\">\n"
"<path d=\"M96 174 L79 178 L68 188 L68 195 L96 195 Z M334 174 L351 178 L362 188 L362 195 L334 195 Z\"/>\n"
"<path d=\"M96 174 L96 91 Q96 59 119 46 L153 32 L177 25 L253 25 L277 32 L311 46 Q334 59 334 91 L334 174 L338 199 L338 330 L287 330 L287 404 L338 446 L338 494 Q338 525 307 539 Q215 551 123 539 Q92 525 92 494 L92 446 L143 404 L143 330 L92 330 L92 199 Z\"/>\n"
"<path d=\"M131 56 L140 51 L138 103 L131 108 L131 157 L123 157 L123 104 L131 100 Z M299 56 L290 51 L292 103 L299 108 L299 157 L307 157 L307 104 L299 100 Z\" fill=\"#110507\"/>\n"
"<path d=\"M124 171 Q154 156 174 157 L254 157 Q276 157 306 171 L292 207 L278 226 L262 231 L246 225 L184 225 L167 231 L151 226 L137 207 Z\" fill=\"#110507\"/>\n"
"<path d=\"M119 226 L142 250 L142 324 L119 324 Z M311 226 L288 250 L288 324 L311 324 Z\" fill=\"#110507\"/>\n"
"<path d=\"M138 442 L158 414 L180 400 L250 400 L272 414 L292 442 L277 455 L253 465 L177 465 L153 455 Z\" fill=\"#110507\"/>\n"
"<path d=\"M124 460 L131 467 L131 521 L123 521 Z M306 460 L299 467 L299 521 L307 521 Z\" fill=\"#110507\"/>\n"
"<g class=\"rearDoor left\"><path d=\"M92 330 H143 V404 L92 446Z\"/><path d=\"M119 337 H137 V381 L119 412Z\" fill=\"#110507\"/></g>\n"
"<g class=\"rearDoor right\"><path d=\"M338 330 H287 V404 L338 446Z\"/><path d=\"M311 337 H293 V381 L311 412Z\" fill=\"#110507\"/></g>\n"
"</g></svg><h1>SafeX</h1><div class=\"bootText\">SMART EXIT SYSTEM</div><div class=\"bootLine\"></div></div><main><div class=\"row\"><div><div class=\"eyebrow\">SMART EXIT SYSTEM</div><h1>Safe<span style=\"color:#ff454b\">X</span></h1></div><small id=\"online\">Connecting...</small></div>\n"
"<div class=\"panel row\"><div class=\"dist\">LEFT<b id=\"dl\">--</b><small id=\"sl\">Unknown</small></div><div class=\"dist\">RIGHT<b id=\"dr\">--</b><small id=\"sr\">Unknown</small></div></div>\n"
"<div class=\"panel\" id=\"parkPanel\"><div class=\"cluster\"><div class=\"clusterTop\"><span>SAFE EXIT</span><span>P</span></div><div class=\"clusterGrid\"><div><div class=\"clusterLabel\">LEFT</div><div class=\"clusterValue\" id=\"parkL\">--</div><div class=\"clusterUnit\">cm</div></div><svg class=\"clusterCar\" viewBox=\"0 0 425 565\" role=\"img\" aria-label=\"Top view car dashboard icon\"><g fill=\"currentColor\">\n"
"<path d=\"M96 174 L79 178 L68 188 L68 195 L96 195 Z M334 174 L351 178 L362 188 L362 195 L334 195 Z\"/>\n"
"<path d=\"M96 174 L96 91 Q96 59 119 46 L153 32 L177 25 L253 25 L277 32 L311 46 Q334 59 334 91 L334 174 L338 199 L338 330 L287 330 L287 404 L338 446 L338 494 Q338 525 307 539 Q215 551 123 539 Q92 525 92 494 L92 446 L143 404 L143 330 L92 330 L92 199 Z\"/>\n"
"<path d=\"M131 56 L140 51 L138 103 L131 108 L131 157 L123 157 L123 104 L131 100 Z M299 56 L290 51 L292 103 L299 108 L299 157 L307 157 L307 104 L299 100 Z\" fill=\"#110507\"/>\n"
"<path d=\"M124 171 Q154 156 174 157 L254 157 Q276 157 306 171 L292 207 L278 226 L262 231 L246 225 L184 225 L167 231 L151 226 L137 207 Z\" fill=\"#110507\"/>\n"
"<path d=\"M119 226 L142 250 L142 324 L119 324 Z M311 226 L288 250 L288 324 L311 324 Z\" fill=\"#110507\"/>\n"
"<path d=\"M138 442 L158 414 L180 400 L250 400 L272 414 L292 442 L277 455 L253 465 L177 465 L153 455 Z\" fill=\"#110507\"/>\n"
"<path d=\"M124 460 L131 467 L131 521 L123 521 Z M306 460 L299 467 L299 521 L307 521 Z\" fill=\"#110507\"/>\n"
"<g class=\"rearDoor left\" id=\"leftDoor\"><path d=\"M92 330 H143 V404 L92 446Z\"/><path d=\"M119 337 H137 V381 L119 412Z\" fill=\"#110507\"/></g>\n"
"<g class=\"rearDoor right\" id=\"rightDoor\"><path d=\"M338 330 H287 V404 L338 446Z\"/><path d=\"M311 337 H293 V381 L311 412Z\" fill=\"#110507\"/></g>\n"
"</g></svg><div><div class=\"clusterLabel\">RIGHT</div><div class=\"clusterValue\" id=\"parkR\">--</div><div class=\"clusterUnit\">cm</div></div></div><div class=\"status\" id=\"exitStatus\">Doors closed - press OPEN</div><div class=\"hint\" id=\"rcStatus\">Delay mode: connecting...</div></div><div class=\"hint\">Automatically selects the clearer side. Below 5 cm: closed; 5 to under 8 cm: 25&deg;; 8 to under 10 cm: 40&deg;; 10+ cm: 60&deg;.</div><div class=\"doorActions\"><button class=\"openAction\" id=\"retry\">OPEN</button><button class=\"closeAction\" id=\"closeDoor\">CLOSE</button></div></div><div class=\"hint\" id=\"message\">Position the car, then press OPEN.</div></main><script>\n"
"const $=id=>document.getElementById(id);\n"
"let busy=false, pending='', online=false;\n"
"function updateDistance(side,v){$('d'+side).textContent=v<0?'--':v.toFixed(1)+' cm';let el=$('s'+side);el.textContent=v<0?'Unknown':v>=5?'Clear':'Blocked';el.className=v<0?'':v>=5?'safe':'blocked';}\n"
"async function send(){if(busy)return;busy=true;try{\n"
"  if(pending){let path=pending;pending='';let r=await fetch(path,{method:'POST',cache:'no-store'});if(!r.ok)throw Error('command');}\n"
"  let r=await fetch('/state',{cache:'no-store'});if(!r.ok)throw Error('state');let j=await r.json();\n"
"  online=true;$('online').textContent=j.servosEnabled?'Connected':'USB demo - servos disabled';$('online').style.color='#ff454b';\n"
"  updateDistance('l',j.left);updateDistance('r',j.right);if(!j.leftValid){$('sl').textContent='Echo missing';$('sl').className='';}if(!j.rightValid){$('sr').textContent='Echo missing';$('sr').className='';}\n"
"  $('parkL').textContent=j.left<0?'--':j.left.toFixed(1)+(j.leftValid?'':'*');$('parkR').textContent=j.right<0?'--':j.right.toFixed(1)+(j.rightValid?'':'*');\n"
"  $('leftDoor').style.setProperty('--angle',j.leftAngle+'deg');$('rightDoor').style.setProperty('--angle',(-j.rightAngle)+'deg');\n"
"  $('leftDoor').classList.toggle('open',j.leftOpen);$('rightDoor').classList.toggle('open',j.rightOpen);\n"
"  $('rcStatus').textContent=j.physical?'RC capacitor: '+(j.rcMv/1000).toFixed(2)+' V':'Demo mode: 0.5 s software delay (RC bypassed)';\n"
"  $('exitStatus').textContent=j.leftOpen?'LEFT REAR EXIT - '+j.leftAngle+'°'+(j.servosEnabled?'':' (PREVIEW)'):j.rightOpen?'RIGHT REAR EXIT - '+j.rightAngle+'°'+(j.servosEnabled?'':' (PREVIEW)'):j.status;\n"
"  $('retry').disabled=j.pending||!online;$('closeDoor').disabled=!online;\n"
"  $('message').textContent=j.pending?'Checking clearance and RC delay...':'Position the car, then press OPEN.';\n"
"}catch(e){online=false;pending='';$('online').textContent='Disconnected';$('retry').disabled=true;$('closeDoor').disabled=true;$('message').textContent='Reconnect to SafeX Wi-Fi.';}finally{busy=false;}}\n"
"$('retry').onclick=()=>{if(online){pending='/open';$('retry').disabled=true;send();}};\n"
"$('closeDoor').onclick=()=>{if(online){pending='/close';send();}};\n"
"$('retry').disabled=true;$('closeDoor').disabled=true;\n"
"setInterval(send,150);send();\n"
"setTimeout(()=>{$('startup').classList.add('fade');setTimeout(()=>{$('startup').classList.add('hidden');},450);},1700);\n"
"</script></body></html>\n";


void setup() {
  Serial.begin(115200);
  // Keep these GPIOs low as an extra precaution; motors must be disconnected.
  const int oldMotorPins[] = {25, 26, 32, 33};
  for (int pin : oldMotorPins) { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }
  if (USE_PHYSICAL_RC) {
    pinMode(RC_OUT, OUTPUT); resetRC();
    pinMode(RC_IN, INPUT); analogReadResolution(12);
    analogSetPinAttenuation(RC_IN, ADC_11db);
  } else { pinMode(21, INPUT); pinMode(13, INPUT); pinMode(34, INPUT); }
  pinMode(L_TRIG, OUTPUT); pinMode(R_TRIG, OUTPUT);
  digitalWrite(L_TRIG, LOW); digitalWrite(R_TRIG, LOW);
  pinMode(L_ECHO, INPUT); pinMode(R_ECHO, INPUT);
  if (ENABLE_PHYSICAL_SERVOS) {
    leftServo.setPeriodHertz(50); rightServo.setPeriodHertz(50);
    leftServo.attach(LEFT_SERVO); rightServo.attach(RIGHT_SERVO);
  } else {
    pinMode(LEFT_SERVO, INPUT); pinMode(RIGHT_SERVO, INPUT);
  }
  closeDoors(); closedAt = millis();
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP("SafeX", "SafeX123")) return;
  server.on("/", [](){server.send_P(200,"text/html; charset=UTF-8",PAGE);});
  server.on("/open", HTTP_POST, [](){requestOpen(); server.send(200,"text/plain","OK");});
  server.on("/close", HTTP_POST, [](){autoPending=false; resetRC(); closeDoors(); openingStatus="Doors closed - press OPEN"; server.send(200,"text/plain","OK");});
  server.on("/state", [](){
    String j = "{\"left\":" + String(millis()-sampledL < 400 ? displayL : -1,1) + ",\"right\":" + String(millis()-sampledR < 400 ? displayR : -1,1);
    j += ",\"leftValid\":"; j += (distanceL >= 0 && millis()-sampledL < 400) ? "true" : "false";
    j += ",\"rightValid\":"; j += (distanceR >= 0 && millis()-sampledR < 400) ? "true" : "false";
    j += ",\"leftOpen\":"; j += leftOpen ? "true" : "false";
    j += ",\"rightOpen\":"; j += rightOpen ? "true" : "false";
    j += ",\"leftAngle\":" + String(leftAngle);
    j += ",\"rightAngle\":" + String(rightAngle);
    j += ",\"pending\":"; j += autoPending ? "true" : "false";
    j += ",\"physical\":"; j += USE_PHYSICAL_RC ? "true" : "false";
    j += ",\"servosEnabled\":"; j += ENABLE_PHYSICAL_SERVOS ? "true" : "false";
    j += ",\"rcMv\":"; j += String(rcMv);
    j += ",\"rcFault\":"; j += rcFault ? "true" : "false";
    j += ",\"rcCharging\":"; j += rcCharging ? "true" : "false";
    j += ",\"status\":\"" + String(openingStatus) + "\"}";
    server.send(200,"application/json",j);
  });
  server.begin();
}

void loop() {
  server.handleClient();
  sampleSensors();
  if (USE_PHYSICAL_RC && millis()-rcSampleAt >= 50) {
    rcSampleAt = millis(); rcMv = analogReadMilliVolts(RC_IN);
  }
  if (!autoPending) return;

  bool validL = distanceL >= 0 && millis()-sampledL < 400;
  bool validR = distanceR >= 0 && millis()-sampledR < 400;
  float stableL = validL ? min(distanceL, filteredL) : -1;
  float stableR = validR ? min(distanceR, filteredR) : -1;

  if (!rcCharging) {
    if (millis()-requestedAt >= SCAN_LIMIT && !(USE_PHYSICAL_RC && rcMv > RC_RESET_MV)) {
      cancelOpening("No stable clearance - press OPEN to retry", false);
      return;
    }
    if (USE_PHYSICAL_RC && rcMv > RC_RESET_MV) {
      openingStatus = "Resetting capacitor...";
      if (millis()-requestedAt > RC_LIMIT) cancelOpening("RC reset fault - doors closed", true);
      return;
    }
    bool freshAfterOpen = millis()-sampledL < millis()-requestedAt &&
                          millis()-sampledR < millis()-requestedAt;
    if (!validL || !validR || !freshAfterOpen || (stableL < MIN_CLEARANCE && stableR < MIN_CLEARANCE)) {
      openingStatus = "Checking clearance...";
      if (millis()-requestedAt > SCAN_LIMIT) {
        cancelOpening(!validL || !validR ? "Sensor reading missing - press OPEN to retry" :
                      "No clear side - press OPEN to retry", false);
      }
      return;
    }
    if (millis()-closedAt < DOOR_SETTLE || millis()-requestedAt < 100) return;
    selectedSide = stableL >= stableR ? -1 : 1;
    rcCharging = true;
    chargeAt = millis();
    if (USE_PHYSICAL_RC) digitalWrite(RC_OUT, HIGH);
    openingStatus = USE_PHYSICAL_RC ? "RC capacitor charging..." : "Demo delay...";
    return;
  }

  // Do not allow a new or missing obstacle reading to authorize motion.
  float selectedClearance = selectedSide == -1 ? stableL : stableR;
  bool selectedValid = selectedSide == -1 ? validL : validR;
  if (!selectedValid || selectedClearance < MIN_CLEARANCE) {
    // Never open with missing or blocked clearance. Discharge and retry.
    bool missing = !selectedValid;
    resetRC();
    if (millis()-requestedAt >= SCAN_LIMIT) {
      cancelOpening(missing ? "Selected sensor missing - press OPEN to retry" :
                              "Clearance lost - press OPEN to retry", false);
    } else {
      openingStatus = missing ? "Sensor interrupted - retrying..." :
                                "Obstacle detected - rescanning...";
    }
    return;
  }
  if (millis()-chargeAt > RC_LIMIT) {
    cancelOpening("RC delay fault - doors closed", true);
    return;
  }
  bool ready = USE_PHYSICAL_RC ? (millis()-chargeAt >= 50 && rcMv >= RC_READY_MV) :
                                  millis()-chargeAt >= DEMO_DELAY;
  // The chosen side must have a fresh valid reading during charging.
  // An unknown reading on the opposite side cannot authorize its own door.
  unsigned long selectedSample = selectedSide == -1 ? sampledL : sampledR;
  bool checkedDuringCharge = selectedValid && millis()-selectedSample < millis()-chargeAt;
  if (ready && checkedDuringCharge) {
    openSelectedDoor(selectedSide, selectedClearance);
    autoPending = false;
    resetRC();
    openingStatus = ENABLE_PHYSICAL_SERVOS ? "Door opening commanded" : "Door opening preview - servos disabled";
  }
}
