#include <Arduino.h>
#include <ArduinoOTA.h>
#include <GupWifi.h>
#include <WiFi.h>
#include <math.h>


////////////////////////////////////////
//      TFT (librairie Nkawu/TFT_22_ILI9225)
////////////////////////////////////////
#include <TFT_22_ILI9225.h> // Force PlatformIO à inclure le chemin dans le build
#include "GupESPTFT.h"

#include "SPI.h"

/////////////////////////////////////////////////
// paramters define for TFT

// --- CONFIGURATION DES PINS (CÔTÉ DROIT LOLIN32 LITE) ---
#define TFT_CLK 18 // Pin native (VSPI)
#define TFT_SDI 23 // Pin native (VSPI)
#define TFT_RS 19
#define TFT_RST 17
#define TFT_CS 5 // Pin CS native (VSPI)

// Création de l'instance de l'écran
// TFT_22_ILI9225 tft(TFT_RST, TFT_RS, TFT_CS, TFT_SDI, TFT_CLK,150);

TFTGup mylcd = TFTGup(TFT_RST, TFT_RS, TFT_CS, TFT_SDI, TFT_CLK, 200);

//////////////////////////////////////////////////
// config pour Mesure voltmetre

#define PinCapteur 35

int ValMaxAnalogRead = 4095;
float ValMaxVoltmetre = 32;
AxesGup MonAxe(mylcd, 0, 0, HautScreen, LargScreen - 16);
int indiceLecture = 0;

//////////////////////////////////////////////////
// config pour bouton

#include <GupButton.h>

#define PinBoutonSS 33
#define PinBoutonMoins 25

Bouton BoutonStartStop(PinBoutonSS);
Bouton BoutonMoins(PinBoutonMoins);

////////////////////////////////////////
// Config de la LED en utilisant jled
#include <jled.h>


// déclare la led
auto led_record = JLed(26).MaxBrightness(58).On().Forever();

// declare le timer entre deux mesures
#include <Guptime.h>
Guptimer timer_measure;
Guptimer timer_display;

// Flag pour effacer le dernier enreg quand un nouveau record commence
bool Flag_efface_record_qd_enreg;

// configuration du capteur INA219
#include <Wire.h>
#include <Adafruit_INA219.h>

// Création de l'instance
Adafruit_INA219 Sensor_ina219;
// init des variables de lecture
// float shuntvoltage = 0;
float busvoltage = 0;
float current_mA = 0;
// float loadvoltage = 0;
float power_mW = 0;

enum class RuntimeMode
{
    Wait,
    Record,
    Cursor
};

RuntimeMode runtimeMode = RuntimeMode::Wait;
int cursorIndex = -1;
bool webAddressVisible = false;

// La configuration Wi-Fi est conservée en EEPROM par GupWiFi.
GupWiFi wifiManager;
constexpr char OtaHostname[] = "gup-voltmetre";

const char WebScopePage[] PROGMEM = R"rawliteral(
<!doctype html>
<html lang="fr">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <meta name="theme-color" content="#101923">
  <title>Voltmètre Gup</title>
  <style>
    :root{color-scheme:dark;--bg:#101923;--panel:#192633;--line:#2b3a49;--text:#edf4fa;--muted:#a8bac8;--blue:#68b9ff;--green:#71e0a1;--orange:#ffca70}
    *{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:16px system-ui,-apple-system,sans-serif}
    main{width:min(100% - 24px,900px);margin:24px auto 40px}h1{font-size:1.45rem;margin:0 0 4px}.subtitle{color:var(--muted);margin:0 0 18px}
    .panel{background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:16px;margin:12px 0}
    .top{display:flex;align-items:center;justify-content:space-between;gap:12px}.badge{border-radius:999px;padding:6px 12px;background:#334454;font-weight:700;font-size:.86rem}
    .badge.record{background:#633e22;color:#ffe0ad}.badge.cursor{background:#214b3a;color:#b4ffcf}
    .readings{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px;margin-top:14px}.reading{padding:12px;border:1px solid var(--line);border-radius:10px}.label{display:block;color:var(--muted);font-size:.82rem}.value{font-size:1.45rem;font-variant-numeric:tabular-nums}
    .chart-wrap{height:340px;width:100%;touch-action:manipulation}canvas{width:100%;height:100%;display:block;touch-action:manipulation;cursor:crosshair}
    .cursor-value{color:var(--green);min-height:1.5em;margin-top:8px;font-variant-numeric:tabular-nums}
    .controls{display:flex;flex-wrap:wrap;gap:9px}.controls button{border:0;border-radius:9px;padding:11px 15px;font:inherit;font-weight:650;background:#2b4357;color:var(--text);cursor:pointer}.controls button.primary{background:#1766a1}.controls button.danger{background:#793e39}.controls button:disabled{opacity:.45;cursor:not-allowed}
    .hint{color:var(--muted);font-size:.86rem;margin:12px 0 0}.error{color:#ff9b91;min-height:1.25em;font-size:.9rem}.success{color:var(--green);min-height:1.25em;font-size:.9rem}
    @media(max-width:520px){main{margin-top:16px}.panel{padding:12px}.chart-wrap{height:290px}.value{font-size:1.25rem}.controls button{flex:1 1 calc(50% - 9px)}}
  </style>
</head>
<body>
<main>
  <h1>Voltmètre Gup</h1>
  <p class="subtitle">Mesures et commandes de l’appareil</p>
  <section class="panel">
    <div class="top"><strong>État de l’appareil</strong><span id="mode" class="badge">Connexion…</span></div>
    <div class="readings">
      <div class="reading"><span class="label">Tension</span><span id="voltage" class="value">— V</span></div>
      <div class="reading"><span class="label">Courant</span><span id="current" class="value">— mA</span></div>
    </div>
  </section>
  <section class="panel">
    <div class="top"><strong>Scope — tension en fonction du temps</strong><span id="count" class="label">0 point</span></div>
    <div class="chart-wrap"><canvas id="plot" aria-label="Tracé de la tension en fonction du temps"></canvas></div>
    <div id="cursor-value" class="cursor-value"></div>
    <p class="hint">En mode curseur, touchez le tracé pour sélectionner un point.</p>
  </section>
  <section class="panel">
    <div class="controls">
      <button type="button" id="start" class="primary" onclick="sendCommand('record_start')">Démarrer l’enregistrement</button>
      <button type="button" id="stop" class="danger" onclick="sendCommand('record_stop')">Arrêter l’enregistrement</button>
      <button type="button" id="enter" onclick="sendCommand('cursor_enter')">Mode curseur</button>
      <button type="button" id="exit" onclick="sendCommand('cursor_exit')">Quitter le curseur</button>
      <button type="button" id="previous" onclick="sendCommand('cursor_step',{delta:-1})">◀ Précédent</button>
      <button type="button" id="next" onclick="sendCommand('cursor_step',{delta:1})">Suivant ▶</button>
      <button type="button" id="reset" class="danger" onclick="resetTrace()">Effacer le tracé</button>
    </div>
    <p id="error" class="error" role="status"></p>
  </section>
</main>
<script>
const $=id=>document.getElementById(id), canvas=$('plot'), ctx=canvas.getContext('2d');
let state=null, points=[], chart=null, busy=false, commandMessage='';
const labels={wait:'ATTENTE',record:'ENREGISTREMENT',cursor:'CURSEUR'};
function showMessage(message,success=false){const el=$('error');el.textContent=message||'';el.className=success?'success':'error';}
async function sendCommand(action,extra={}){
  commandMessage='';showMessage('Envoi de la commande…',true);
  const query=new URLSearchParams();query.set('action',action);
  Object.keys(extra).forEach(key=>query.set(key,extra[key]));
  try{const response=await fetch('/api/command?'+query.toString(),{method:'POST',cache:'no-store'});
    if(!response.ok){const result=await response.json();throw new Error(result.error||('Commande refusée ('+response.status+')'));}
    commandMessage='Commande acceptée';showMessage(commandMessage,true);
    await refresh();
  }catch(error){commandMessage=error.message||'Appareil inaccessible';showMessage(commandMessage);}
}
async function resetTrace(){if(confirm('Effacer tous les points enregistrés ?'))await sendCommand('reset');}
async function refresh(){
  if(busy)return;busy=true;
  try{const response=await fetch('/api/state',{cache:'no-store'});if(!response.ok)throw new Error('Lecture impossible');
    state=await response.json();points=state.points||[];render();if(!commandMessage)showMessage('',true);
  }catch(error){if(!commandMessage)showMessage('Connexion à l’appareil interrompue');}
  finally{busy=false;}
}
function render(){
  if(!state)return;
  $('mode').textContent=labels[state.mode]||state.mode;
  $('mode').className='badge '+(state.mode==='record'?'record':state.mode==='cursor'?'cursor':'');
  $('voltage').textContent=Number(state.voltage).toFixed(2)+' V';
  $('current').textContent=Number(state.current_mA).toFixed(1)+' mA';
  $('count').textContent=points.length+' point'+(points.length>1?'s':'');
  const mode=state.mode,hasPoints=points.length>0;
  $('start').hidden=mode!=='wait';$('stop').hidden=mode!=='record';
  $('enter').hidden=mode==='cursor';$('enter').disabled=!hasPoints;
  $('exit').hidden=mode!=='cursor';$('previous').hidden=mode!=='cursor';$('next').hidden=mode!=='cursor';
  $('reset').disabled=mode==='record'||!hasPoints;
  const index=state.cursor_index;
  $('cursor-value').textContent=mode==='cursor'&&index!==null&&points[index]?
    'Point '+(index+1)+' — '+Number(points[index][0]).toFixed(2)+' s, '+Number(points[index][1]).toFixed(2)+' V':'';
  drawChart();
}
function getChart(){
  const rect=canvas.getBoundingClientRect(),dpr=window.devicePixelRatio||1;
  const width=Math.max(1,rect.width),height=Math.max(1,rect.height);
  if(canvas.width!==Math.round(width*dpr)||canvas.height!==Math.round(height*dpr)){
    canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);
  }
  ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);
  const area={left:48,right:width-14,top:14,bottom:height-32};
  let xs=points.map(p=>Number(p[0])),ys=points.map(p=>Number(p[1]));
  let xmin=xs.length?Math.min(...xs):0,xmax=xs.length?Math.max(...xs):1;
  let ymin=ys.length?Math.min(...ys):0,ymax=ys.length?Math.max(...ys):1;
  if(xmax===xmin){xmin-=.5;xmax+=.5;}if(ymax===ymin){ymin-=Math.max(.05,Math.abs(ymin)*.03);ymax+=Math.max(.05,Math.abs(ymax)*.03);}
  const xmap=x=>area.left+(x-xmin)/(xmax-xmin)*(area.right-area.left);
  const ymap=y=>area.bottom-(y-ymin)/(ymax-ymin)*(area.bottom-area.top);
  ctx.strokeStyle='#344656';ctx.lineWidth=1;ctx.fillStyle='#a8bac8';ctx.font='12px system-ui';
  for(let i=0;i<5;i++){const y=area.top+i*(area.bottom-area.top)/4;ctx.beginPath();ctx.moveTo(area.left,y);ctx.lineTo(area.right,y);ctx.stroke();ctx.fillText((ymax-i*(ymax-ymin)/4).toFixed(2),2,y+4);}
  ctx.beginPath();ctx.moveTo(area.left,area.top);ctx.lineTo(area.left,area.bottom);ctx.lineTo(area.right,area.bottom);ctx.stroke();
  ctx.fillText(xmin.toFixed(2)+' s',area.left,area.bottom+20);const xmaxText=xmax.toFixed(2)+' s';ctx.fillText(xmaxText,Math.max(area.left,area.right-ctx.measureText(xmaxText).width),area.bottom+20);
  if(points.length){
    ctx.strokeStyle='#68b9ff';ctx.lineWidth=2;ctx.beginPath();
    points.forEach((point,i)=>{const x=xmap(Number(point[0])),y=ymap(Number(point[1]));if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);});ctx.stroke();
    points.forEach((point,i)=>{ctx.fillStyle=state.mode==='cursor'&&i===state.cursor_index?'#71e0a1':'#68b9ff';ctx.beginPath();ctx.arc(xmap(Number(point[0])),ymap(Number(point[1])),state.mode==='cursor'&&i===state.cursor_index?5:2,0,Math.PI*2);ctx.fill();});
    chart={area,xmap,ymap};
  }else{
    chart=null;ctx.fillStyle='#a8bac8';ctx.textAlign='center';ctx.fillText('Aucune mesure enregistrée',width/2,(area.top+area.bottom)/2);ctx.textAlign='start';
  }
}
function drawChart(){getChart();}
canvas.addEventListener('pointerup',event=>{
  if(!state||state.mode!=='cursor'||!chart||!points.length)return;
  const rect=canvas.getBoundingClientRect(),x=event.clientX-rect.left,y=event.clientY-rect.top;
  let best=0,bestDistance=Infinity;
  points.forEach((point,i)=>{const dx=chart.xmap(Number(point[0]))-x,dy=chart.ymap(Number(point[1]))-y,d=dx*dx+dy*dy;if(d<bestDistance){bestDistance=d;best=i;}});
  sendCommand('cursor_set',{index:best});
});
window.addEventListener('resize',()=>{if(state)drawChart();});
refresh();setInterval(refresh,500);
</script>
</body>
</html>
)rawliteral";

String modeName()
{
    switch (runtimeMode)
    {
    case RuntimeMode::Record:
        return "record";
    case RuntimeMode::Cursor:
        return "cursor";
    default:
        return "wait";
    }
}

void setStatusLine(const char *status)
{
    mylcd.setFont(Terminal6x8);
    mylcd.drawText(0, LargScreen - 8, String(status) + "                ", COLOR_GREENYELLOW);
}

void drawWebAccessInfo()
{
    const int y = LargScreen - 16;
    mylcd.fillRectangle(0, y, HautScreen, LargScreen, COLOR_BLACK);
    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal6x8);
    mylcd.drawText(0, y, String("http://") + WiFi.localIP().toString(), COLOR_LIGHTCYAN);
}

void drawWaitMeasurement()
{
    const int y = LargScreen - 16;
    mylcd.fillRectangle(0, y, HautScreen, LargScreen, COLOR_BLACK);
    mylcd.setBackgroundColor(COLOR_WHITE);
    mylcd.setFont(Terminal11x16);
    mylcd.drawText(0, y, String(busvoltage) + " V " + String(current_mA) + " mA ", COLOR_NAVY);
    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal6x8);
}

void refreshScope()
{
    if (MonAxe.NbVal1 > 0)
    {
        MonAxe.RefreshAllLines();
    }
    else
    {
        MonAxe.ClearAll();
    }
}

void clearTrace()
{
    if (runtimeMode == RuntimeMode::Cursor && cursorIndex >= 0 && cursorIndex < MonAxe.NbVal1)
    {
        MonAxe.drawCursor(cursorIndex, COLOR_BLACK);
    }
    runtimeMode = RuntimeMode::Wait;
    cursorIndex = -1;
    BoutonMoins.FlagLongPressRafale = false;
    MonAxe.NbVal1 = 0;
    indiceLecture = 0;
    Flag_efface_record_qd_enreg = false;
    refreshScope();
    timer_measure.Init(200);
    setStatusLine("Wait for Press");
}

bool startRecording()
{
    if (runtimeMode != RuntimeMode::Wait)
    {
        return false;
    }

    if (Flag_efface_record_qd_enreg)
    {
        MonAxe.NbVal1 = 0;
        indiceLecture = 0;
        refreshScope();
        Flag_efface_record_qd_enreg = false;
    }

    runtimeMode = RuntimeMode::Record;
    mylcd.fillRectangle(0, LargScreen - 16, HautScreen, LargScreen, COLOR_BLACK);
    setStatusLine("Record");
    Serial.println("Mode RECORD");
    timer_measure.Init(100);
    mylcd.setBackgroundColor(COLOR_BLACK);
    led_record.Reset();
    return true;
}

bool stopRecording()
{
    if (runtimeMode != RuntimeMode::Record)
    {
        return false;
    }

    runtimeMode = RuntimeMode::Wait;
    refreshScope();
    led_record.Stop();
    Flag_efface_record_qd_enreg = true;
    timer_measure.Init(200);
    setStatusLine("Wait for Press");
    Serial.println("Mode WAIT");
    return true;
}

bool enterCursorMode()
{
    if (runtimeMode == RuntimeMode::Record)
    {
        stopRecording();
    }
    if (runtimeMode != RuntimeMode::Wait || MonAxe.NbVal1 <= 0)
    {
        return false;
    }

    runtimeMode = RuntimeMode::Cursor;
    cursorIndex = MonAxe.NbVal1 - 1;
    BoutonMoins.FlagLongPressRafale = true;
    refreshScope();
    MonAxe.drawCursor(cursorIndex, COLOR_LIGHTGREEN);
    setStatusLine("CURSOR");
    Serial.println("Mode CURSOR");
    return true;
}

bool exitCursorMode()
{
    if (runtimeMode != RuntimeMode::Cursor)
    {
        return false;
    }

    if (cursorIndex >= 0 && cursorIndex < MonAxe.NbVal1)
    {
        MonAxe.drawCursor(cursorIndex, COLOR_BLACK);
    }
    runtimeMode = RuntimeMode::Wait;
    cursorIndex = -1;
    BoutonMoins.FlagLongPressRafale = false;
    refreshScope();
    setStatusLine("Wait for Press");
    Serial.println("Mode Back WAIT");
    return true;
}

bool setCursor(int newIndex)
{
    if (runtimeMode != RuntimeMode::Cursor || MonAxe.NbVal1 <= 0)
    {
        return false;
    }

    newIndex = constrain(newIndex, 0, MonAxe.NbVal1 - 1);
    if (newIndex == cursorIndex)
    {
        return true;
    }
    if (cursorIndex >= 0 && cursorIndex < MonAxe.NbVal1)
    {
        MonAxe.drawCursor(cursorIndex, COLOR_BLACK);
    }
    MonAxe.drawLine1(COLOR_LIGHTBLUE);
    cursorIndex = newIndex;
    MonAxe.drawCursor(cursorIndex, COLOR_LIGHTGREEN);
    return true;
}

String jsonNumber(float value, unsigned int decimals)
{
    return isfinite(value) ? String(value, decimals) : String("null");
}

void sendState()
{
    String json;
    json.reserve(256 + MonAxe.NbVal1 * 32);
    json = "{\"mode\":\"" + modeName() + "\",\"voltage\":" + jsonNumber(busvoltage, 3) +
           ",\"current_mA\":" + jsonNumber(current_mA, 2) + ",\"cursor_index\":";
    json += runtimeMode == RuntimeMode::Cursor ? String(cursorIndex) : String("null");
    json += ",\"points\":[";
    for (int i = 0; i < MonAxe.NbVal1; ++i)
    {
        if (i > 0)
        {
            json += ',';
        }
        const float timeSeconds = float(MonAxe.Line1[i][0]) * pow(10.0f, MonAxe.ExposantX);
        const float voltage = float(MonAxe.Line1[i][1]) * pow(10.0f, MonAxe.ExposantY1);
        json += '[';
        json += jsonNumber(timeSeconds, 2);
        json += ',';
        json += jsonNumber(voltage, 3);
        json += ']';
    }
    json += "]}";
    wifiManager.server.sendHeader("Cache-Control", "no-store");
    wifiManager.server.send(200, "application/json", json);
}

void sendCommandError(int statusCode, const char *message)
{
    wifiManager.server.send(statusCode, "application/json", String("{\"error\":\"") + message + "\"}");
}

void handleWebCommand()
{
    const String action = wifiManager.server.arg("action");
    Serial.printf("Web command request: %s\n", action.c_str());
    bool accepted = false;

    if (action == "record_start")
    {
        accepted = startRecording();
    }
    else if (action == "record_stop")
    {
        accepted = stopRecording();
    }
    else if (action == "cursor_enter")
    {
        accepted = enterCursorMode();
    }
    else if (action == "cursor_exit")
    {
        accepted = exitCursorMode();
    }
    else if (action == "cursor_set")
    {
        if (!wifiManager.server.hasArg("index"))
        {
            sendCommandError(400, "index manquant");
            return;
        }
        const int index = wifiManager.server.arg("index").toInt();
        if (index < 0 || index >= MonAxe.NbVal1)
        {
            sendCommandError(400, "index hors limites");
            return;
        }
        accepted = setCursor(index);
    }
    else if (action == "cursor_step")
    {
        const int delta = wifiManager.server.arg("delta").toInt();
        if (delta != -1 && delta != 1)
        {
            sendCommandError(400, "delta doit valoir -1 ou 1");
            return;
        }
        accepted = setCursor(cursorIndex + delta);
    }
    else if (action == "reset")
    {
        if (runtimeMode == RuntimeMode::Record)
        {
            sendCommandError(409, "arrêtez l’enregistrement avant d’effacer le tracé");
            return;
        }
        clearTrace();
        accepted = true;
    }
    else
    {
        sendCommandError(400, "commande inconnue");
        return;
    }

    if (!accepted)
    {
        sendCommandError(409, "commande indisponible dans cet état");
        return;
    }
    wifiManager.server.send(200, "application/json", "{\"ok\":true}");
}

void startWebServer()
{
    wifiManager.server.on("/", HTTP_GET, []()
                          {
                              wifiManager.server.sendHeader("Cache-Control", "no-store");
                              wifiManager.server.send_P(200, "text/html; charset=utf-8", WebScopePage);
                          });
    wifiManager.server.on("/api/state", HTTP_GET, sendState);
    wifiManager.server.on("/api/command", HTTP_POST, handleWebCommand);
    wifiManager.server.onNotFound([]()
                                  { wifiManager.server.send(404, "application/json", "{\"error\":\"not found\"}"); });
    wifiManager.server.begin();
    Serial.printf("Web scope ready: http://%s/ (or http://%s.local/)\n",
                  WiFi.localIP().toString().c_str(), OtaHostname);
}

void drawWifiStatus(const String &status)
{
    mylcd.setFont(Terminal6x8);
    mylcd.fillRectangle(0, LargScreen - 8, HautScreen, LargScreen, COLOR_BLACK);
    mylcd.drawText(0, LargScreen - 8, status, COLOR_GREENYELLOW);
}

void drawWifiConfigScreen()
{
    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal6x8);
    mylcd.fillRectangle(0, 0, HautScreen, LargScreen, COLOR_BLACK);
    mylcd.drawText(0, 0, "Mode Wifi config.", COLOR_GREENYELLOW);
    mylcd.drawText(0, 24, String("Reseau: ") + wifiManager.NomServeur, COLOR_WHITE);
    mylcd.drawText(0, 40, String("Code: ") + wifiManager.MotDePasseServeur, COLOR_WHITE);
    mylcd.drawText(0, 64, "Navigateur:", COLOR_LIGHTCYAN);
    mylcd.drawText(0, 80, "http://192.168.4.1", COLOR_LIGHTCYAN);
    mylcd.drawText(0, 112, "Saisir le WiFi local.", COLOR_WHITE);
    mylcd.drawText(0, 136, "Redemarrage auto", COLOR_GREENYELLOW);
    mylcd.drawText(0, 152, "apres validation.", COLOR_GREENYELLOW);
}

void initOTA(bool forceWifiConfig)
{
    drawWifiStatus("WiFi: lecture configuration");
    wifiManager.Init(0);

    if (forceWifiConfig)
    {
        Serial.println("Wi-Fi configuration requested by PinBoutonSS");
        drawWifiConfigScreen();
        wifiManager.setupWiFi(); // Le portail redémarre l'ESP32 après sauvegarde.
    }

    drawWifiStatus("WiFi: connexion en cours");
    if (!wifiManager.TryConnection())
    {
        Serial.println("Wi-Fi unavailable; opening Gup-Config portal");
        drawWifiConfigScreen();
        wifiManager.setupWiFi(); // Le portail redémarre l'ESP32 après sauvegarde.
    }

    WiFi.setAutoReconnect(true);
    ArduinoOTA.setHostname(OtaHostname);

#ifdef OTA_PASSWORD
    ArduinoOTA.setPassword(OTA_PASSWORD);
#endif

    ArduinoOTA.onStart([]()
                       { Serial.println("OTA update started"); });
    ArduinoOTA.onEnd([]()
                     { Serial.println("OTA update finished"); });
    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total)
                          { Serial.printf("OTA: %u%%\r", (progress * 100) / total); });
    ArduinoOTA.onError([](ota_error_t error)
                       { Serial.printf("OTA error: %u\n", error); });

    ArduinoOTA.begin();
    Serial.printf("OTA ready: %s.local (%s)\n", OtaHostname, WiFi.localIP().toString().c_str());
    drawWifiStatus(String("WiFi OK IP ") + WiFi.localIP().toString());
    delay(1000);
}

inline void handleOTA()
{
    ArduinoOTA.handle();
}

void setup()
{
    pinMode(PinBoutonSS, INPUT_PULLUP);
    const bool forceWifiConfig = digitalRead(PinBoutonSS) == LOW;

    Serial.begin(115200);
    delay(500);
    Serial.println("--- GUP SYSTEM READY ---");

    //--- init LCD ---

    mylcd.begin();
    mylcd.setOrientation(3);
    mylcd.setFont(Terminal6x8); // height 8
    mylcd.println("LCD OK");

    MonAxe.DefineY1MinMax(0, ValMaxVoltmetre);
    MonAxe.FlagautoScaleY = 0;
    MonAxe.FlagLinetype1 = 1;
    MonAxe.InitAxes();

    led_record.Stop();

    // parametres de frequences
    // entre deux mesures
    timer_measure.Init(100);
    // entre deux affichages
    timer_display.Init(1000);

    // Démarre le réseau avant le reste pour garder l'OTA disponible en cas
    // d'erreur d'initialisation d'un périphérique.
    initOTA(forceWifiConfig);

    // Configuration INA219; le serveur web ne dépend pas du moniteur série.
    mylcd.println("Initialisation du INA219...");

    // Initialisation du capteur (adresse par défaut 0x40)
    if (!Sensor_ina219.begin())
    {
        mylcd.println("Erreur: INA219 introuvable");
        while (1)
        {
            handleOTA();
            delay(10);
        }
    }
    // Reset complet du capteur
    Wire.beginTransmission(0x40);
    Wire.write(0x00); // Registre de configuration
    Wire.write(0x80); // Bit de Reset
    Wire.write(0x00);
    Wire.endTransmission();

    delay(100);
    Sensor_ina219.setCalibration_32V_2A(); // Re-calibrer proprement

    // OPTIONNEL : Calibration
    // Par défaut, la bibliothèque configure le capteur pour 32V et 2A.
    // Pour plus de précision sur de petits courants (ex: < 400mA), on peut utiliser :
    // ina219.setCalibration_16V_400mA();

    mylcd.drawText(0, LargScreen - 8, "Mode WAIT         ");
    Serial.println("Mode WAIT");
    startWebServer();
}

void loop()
{
    handleOTA();
    wifiManager.server.handleClient();

    BoutonStartStop.Surveille();
    BoutonMoins.Surveille();
    if (BoutonStartStop.EventBouton())
    {
        if (BoutonStartStop.LongPress)
        {
            if (runtimeMode == RuntimeMode::Cursor)
            {
                exitCursorMode();
            }
            else
            {
                enterCursorMode();
            }
        }
        else if (runtimeMode == RuntimeMode::Cursor)
        {
            setCursor(cursorIndex + 1);
        }
        else if (runtimeMode == RuntimeMode::Record)
        {
            stopRecording();
        }
        else
        {
            startRecording();
        }
    }

    if (BoutonMoins.EventBouton())
    {
        if (runtimeMode == RuntimeMode::Cursor)
        {
            setCursor(cursorIndex - 1);
        }
        else if (runtimeMode == RuntimeMode::Wait && BoutonMoins.LongPress)
        {
            Serial.println("Reset");
            clearTrace();
        }
    }

    const bool shouldShowWebAddress = runtimeMode == RuntimeMode::Wait && BoutonMoins.PositionBouton;
    if (shouldShowWebAddress != webAddressVisible)
    {
        webAddressVisible = shouldShowWebAddress;
        if (webAddressVisible)
        {
            drawWebAccessInfo();
        }
        else if (runtimeMode == RuntimeMode::Wait)
        {
            drawWaitMeasurement();
        }
    }

    if (runtimeMode == RuntimeMode::Record)
    {
        if (timer_measure.Check() && !BoutonStartStop.PositionBouton)
        {
            timer_measure.Reset();
            indiceLecture++;
            const float currentTime = millis() / 1000.0f;
            busvoltage = Sensor_ina219.getBusVoltage_V();
            current_mA = Sensor_ina219.getCurrent_mA();
            MonAxe.AddPlot1(currentTime, busvoltage);

            if (MonAxe.NbVal1 > 1)
            {
                const float previousTime = float(MonAxe.Line1[MonAxe.NbVal1 - 2][0]) * pow(10.0f, MonAxe.ExposantX);
                Serial.printf("time %.2f | last time %.2f | delta time %.2f | Value %.2f\n",
                              currentTime, previousTime, currentTime - previousTime, busvoltage);
            }
            else
            {
                Serial.printf("time %.2f | Value %.2f\n", currentTime, busvoltage);
            }
        }

        if (timer_display.Check())
        {
            timer_display.Reset();
            refreshScope();
            Serial.println("Refresh Display");
        }
    }
    else if (runtimeMode == RuntimeMode::Wait && timer_measure.Check())
    {
        timer_measure.Reset();
        busvoltage = Sensor_ina219.getBusVoltage_V();
        current_mA = Sensor_ina219.getCurrent_mA();
        if (!webAddressVisible)
        {
            drawWaitMeasurement();
        }
    }

    led_record.Update();
}
