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
unsigned long recordStartMillis = 0;
bool autoScaleYEnabled = false;
float fixedYMin = 0.0f;
float fixedYMax = 32.0f;
int samplingRateHz = 10;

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
    *{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:16px/1.45 system-ui,-apple-system,sans-serif}
    button,input{font:inherit}button{color:inherit}
    main{display:grid;grid-template-columns:minmax(230px,.82fr) minmax(440px,1.72fr) minmax(235px,.88fr);grid-template-rows:minmax(0,1fr) auto;grid-template-areas:"settings scope state" "settings cursor actions";gap:14px;width:min(calc(100% - 36px),1600px);min-height:min(760px,calc(100vh - 40px));margin:20px auto;align-items:stretch}
    .panel{min-width:0;padding:18px;border:1px solid var(--line);border-radius:18px;background:var(--panel);box-shadow:0 12px 28px rgb(0 0 0 / 12%)}
    #settings{grid-area:settings;display:flex;flex-direction:column;gap:20px}#scope{grid-area:scope;display:flex;flex-direction:column}#state{grid-area:state}#cursor-controls{grid-area:cursor}#actions{grid-area:actions}
    .panel-heading{display:flex;align-items:center;justify-content:space-between;gap:12px;margin:0 0 16px}h1,h2,p{margin-top:0}h1,h2{margin-bottom:0;font-size:1.2rem;line-height:1.2}h1{font-size:1.3rem}.eyebrow,.muted{color:var(--muted)}.eyebrow{margin:5px 0 0;font-size:.84rem}
    .badge{flex:0 0 auto;padding:6px 10px;border:1px solid #536374;border-radius:999px;background:#334454;font-size:.76rem;font-weight:750;letter-spacing:.055em}.badge.record{border-color:#a46535;background:#633e22;color:#ffe0ad}.badge.cursor{border-color:#3e8b68;background:#214b3a;color:#b4ffcf}
    .setting-group{display:grid;gap:12px}.setting-label{display:flex;align-items:baseline;justify-content:space-between;gap:12px;font-weight:650}output{color:var(--blue);font-variant-numeric:tabular-nums}
    input[type=range]{width:100%;margin:2px 0 0;accent-color:var(--blue)}fieldset{display:grid;gap:9px;margin:0;padding:13px;border:1px solid var(--line);border-radius:12px}legend{padding:0 5px;color:var(--muted);font-size:.88rem}fieldset label{display:flex;align-items:center;gap:8px;cursor:pointer}fieldset input{accent-color:var(--blue)}
    .hint{margin:8px 0 0;color:var(--muted);font-size:.83rem}#settings .hint{margin:auto 0 0}
    .button{min-height:46px;padding:10px 14px;border:1px solid #425467;border-radius:11px;background:#2b4357;color:var(--text);font-weight:700;cursor:pointer;transition:filter .14s ease,transform .14s ease}.button:hover:not(:disabled){filter:brightness(1.14)}.button:active:not(:disabled){transform:translateY(1px)}.button:focus-visible,input:focus-visible{outline:3px solid var(--blue);outline-offset:2px}.button:disabled{cursor:not-allowed;opacity:.42}.button.primary{border-color:#328257;background:#246744}.button.danger{border-color:#834650;background:#653741}.button.cursor-enter{border-color:#745bc0;background:#52399b}.button.cursor-exit{border-color:#a45361;background:#843f4d}.button.repeat{touch-action:none;user-select:none;-webkit-user-select:none}
    .chart-wrap{flex:1 1 auto;min-height:340px;height:clamp(340px,58vh,620px);overflow:hidden;border:1px solid #293b4a;border-radius:13px;background:#121d27;touch-action:manipulation}canvas{display:block;width:100%;height:100%;touch-action:manipulation;cursor:crosshair}
    .scope-meta{color:var(--muted);font-size:.84rem;font-variant-numeric:tabular-nums}.cursor-value{display:flex;align-items:center;height:40px;margin:8px 2px 0;color:#b4ffcf;font-size:1rem;font-weight:750;font-variant-numeric:tabular-nums}
    .cursor-controls{display:flex;align-items:center;gap:10px}.cursor-controls .button:first-child{flex:1.2 1 200px}.cursor-controls .repeat{flex:1 1 145px}
    .readings{display:grid;gap:0;margin:0}.reading{display:flex;align-items:baseline;justify-content:space-between;gap:12px;padding:12px 0;border-bottom:1px solid var(--line)}.reading:last-child{padding-bottom:2px;border-bottom:0}.reading .label{color:var(--muted)}.reading .value{margin:0;font-size:clamp(1.05rem,1.4vw,1.35rem);font-weight:750;font-variant-numeric:tabular-nums;white-space:nowrap}
    .action-buttons{display:flex;gap:10px}.action-buttons .button{flex:1 1 0}.notice{display:flex;align-items:center;width:100%;height:52px;margin:10px 0 0;padding:6px 10px;overflow:hidden;border:1px solid var(--line);border-radius:10px;background:#121d27;color:var(--muted);font-size:.82rem;line-height:1.25;overflow-wrap:anywhere}.notice.error{border-color:#834650;color:#ff9b91}.notice.success{border-color:#328257;color:var(--green)}
    @media(max-width:1080px){main{grid-template-columns:minmax(0,1fr) minmax(220px,.55fr);grid-template-rows:auto auto auto auto;grid-template-areas:"scope scope" "cursor cursor" "settings state" "settings actions";min-height:0}#settings{grid-row:span 2}.chart-wrap{height:clamp(280px,45vh,460px)}}
    @media(max-width:700px){main{display:flex;flex-direction:column;width:min(calc(100% - 20px),600px);min-height:0;margin:10px auto;gap:10px}.panel{padding:15px;border-radius:15px}.chart-wrap{min-height:230px;height:42vh}.cursor-controls{flex-wrap:wrap}.cursor-controls .button{flex:1 1 42%}.cursor-controls .button:first-child{flex:1 1 100%}#settings{gap:16px}#settings .hint{margin-top:0}}
    @media(prefers-reduced-motion:reduce){*,*::before,*::after{scroll-behavior:auto!important;transition-duration:.01ms!important}}
  </style>
</head>
<body>
<main class="layout" aria-label="Voltmètre Gup">
  <section id="settings" class="panel" aria-labelledby="settings-title">
    <div class="panel-heading"><div><h1 id="settings-title">Réglages</h1><p class="eyebrow">Avant l’enregistrement</p></div></div>
    <div class="setting-group">
      <button class="button" id="scale-toggle" type="button" aria-pressed="false">Échelle Y : fixe</button>
      <div id="fixed-bounds" class="setting-group">
        <div class="setting-group"><label class="setting-label" for="ymin"><span>Vmin</span><output id="ymin-value" for="ymin">0,0 V</output></label><input id="ymin" type="range" min="0" max="31.9" step="0.1" value="0"></div>
        <div class="setting-group"><label class="setting-label" for="ymax"><span>Vmax</span><output id="ymax-value" for="ymax">32,0 V</output></label><input id="ymax" type="range" min="0.1" max="32" step="0.1" value="32"></div>
      </div>
    </div>
    <fieldset id="sample-rates"><legend>Fréquence d’échantillonnage</legend>
      <label><input type="radio" name="sample-rate" value="1"> 1 Hz</label>
      <label><input type="radio" name="sample-rate" value="2"> 2 Hz</label>
      <label><input type="radio" name="sample-rate" value="5"> 5 Hz</label>
      <label><input type="radio" name="sample-rate" value="10" checked> 10 Hz</label>
    </fieldset>
    <p class="hint">Les réglages sont modifiables en attente et appliqués au prochain enregistrement.</p>
  </section>
  <section id="scope" class="panel" aria-labelledby="scope-title">
    <div class="panel-heading"><div><h2 id="scope-title">Scope</h2><p class="eyebrow">Tension en fonction du temps</p></div><span id="count" class="scope-meta">0 point</span></div>
    <div class="chart-wrap"><canvas id="plot" aria-label="Tracé de la tension en fonction du temps"></canvas></div>
    <div id="cursor-value" class="cursor-value" aria-live="polite"></div>
  </section>
  <section id="cursor-controls" class="panel" aria-label="Commandes du curseur">
    <button type="button" id="cursor-toggle" class="button cursor-enter">Mode curseur</button>
    <button type="button" id="previous" class="button repeat" aria-label="Point précédent">◀ Précédent</button>
    <button type="button" id="next" class="button repeat" aria-label="Point suivant">Suivant ▶</button>
  </section>
  <section id="state" class="panel" aria-labelledby="measurements-title">
    <div class="panel-heading"><h2 id="measurements-title">Mesures</h2><span id="mode" class="badge">Connexion…</span></div>
    <dl class="readings">
      <div class="reading"><dt class="label">Tension</dt><dd id="voltage" class="value">— V</dd></div>
      <div class="reading"><dt class="label">Courant</dt><dd id="current" class="value">— mA</dd></div>
      <div class="reading"><dt class="label">Puissance</dt><dd id="power" class="value">— mW</dd></div>
    </dl>
  </section>
  <section id="actions" class="panel" aria-label="Commandes d’enregistrement">
    <div class="action-buttons">
      <button type="button" id="record-toggle" class="button primary">Démarrer</button>
      <button type="button" id="reset" class="button danger">Effacer</button>
    </div>
    <div id="error" class="notice" role="status" aria-live="polite"></div>
  </section>
</main>
<script>
const $=id=>document.getElementById(id), canvas=$('plot'), ctx=canvas.getContext('2d');
let state=null, points=[], chart=null, busy=false, commandMessage='', settingsEditing=false;
const labels={wait:'ATTENTE',record:'ENREGISTREMENT',cursor:'CURSEUR'};
function showMessage(message,success=false){const el=$('error');el.textContent=message||'';el.className='notice '+(success?'success':'error');}
async function sendCommand(action,extra={},refreshState=true){
  commandMessage='';showMessage('Envoi de la commande…',true);
  const query=new URLSearchParams();query.set('action',action);
  Object.keys(extra).forEach(key=>query.set(key,extra[key]));
  try{const response=await fetch('/api/command?'+query.toString(),{method:'POST',cache:'no-store'});
    if(!response.ok){const result=await response.json();throw new Error(result.error||('Commande refusée ('+response.status+')'));}
    commandMessage='Commande acceptée';showMessage(commandMessage,true);
    if(refreshState)await refresh();
  }catch(error){commandMessage=error.message||'Appareil inaccessible';showMessage(commandMessage);}
}
async function resetTrace(){if(confirm('Effacer tous les points enregistrés ?'))await sendCommand('reset');}
function maxSensorVoltage(){const value=Number(state&&state.max_sensor_voltage);return Number.isFinite(value)&&value>0?value:32;}
function setRangeControls(minValue,maxValue){
  const minInput=$('ymin'),maxInput=$('ymax');
  minInput.max=(maxValue-0.1).toFixed(1);maxInput.min=(minValue+0.1).toFixed(1);
  minInput.value=Number(minValue).toFixed(1);maxInput.value=Number(maxValue).toFixed(1);
  $('ymin-value').value=Number(minValue).toFixed(1)+' V';$('ymax-value').value=Number(maxValue).toFixed(1)+' V';
}
function syncRangeControls(changed){
  let minValue=Number($('ymin').value),maxValue=Number($('ymax').value);
  if(changed==='min'&&minValue>=maxValue)minValue=Math.max(0,Math.round((maxValue-0.1)*10)/10);
  if(changed==='max'&&maxValue<=minValue)maxValue=Math.min(maxSensorVoltage(),Math.round((minValue+0.1)*10)/10);
  setRangeControls(minValue,maxValue);return {minValue,maxValue};
}
async function saveYAxisRange(){
  const range=syncRangeControls();
  await sendCommand('set_y_range',{ymin:range.minValue.toFixed(1),ymax:range.maxValue.toFixed(1)});
  settingsEditing=false;
}
async function toggleScaleMode(){
  if(!state||state.mode!=='wait')return;
  settingsEditing=true;
  await sendCommand('set_scale_mode',{mode:state.y_scale_mode==='auto'?'fixed':'auto'});
  settingsEditing=false;
}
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
  const voltage=state.voltage===null?NaN:Number(state.voltage);
  const current=state.current_mA===null?NaN:Number(state.current_mA);
  $('voltage').textContent=Number.isFinite(voltage)?voltage.toFixed(2)+' V':'— V';
  $('current').textContent=Number.isFinite(current)?current.toFixed(1)+' mA':'— mA';
  $('power').textContent=Number.isFinite(voltage)&&Number.isFinite(current)?(voltage*current).toFixed(1)+' mW':'— mW';
  $('count').textContent=points.length+' point'+(points.length>1?'s':'');
  const mode=state.mode,hasPoints=points.length>0;
  const recording=mode==='record',inCursor=mode==='cursor';
  $('record-toggle').textContent=recording?'Arrêter':'Démarrer';
  $('record-toggle').className='button '+(recording?'danger':'primary');
  $('record-toggle').disabled=inCursor;
  $('cursor-toggle').textContent=inCursor?'Quitter le curseur':'Mode curseur';
  $('cursor-toggle').className='button '+(inCursor?'cursor-exit':'cursor-enter');
  $('cursor-toggle').disabled=recording||(!inCursor&&!hasPoints);
  $('previous').disabled=!inCursor||Number(state.cursor_index)<=0;
  $('next').disabled=!inCursor||Number(state.cursor_index)>=points.length-1;
  $('reset').disabled=mode==='record'||!hasPoints;
  const index=state.cursor_index;
  $('cursor-value').textContent=mode==='cursor'&&index!==null&&points[index]?'Indice du point : '+(index+1):'';
  const locked=mode!=='wait';
  $('scale-toggle').disabled=locked;
  $('scale-toggle').textContent='Échelle Y : '+(state.y_scale_mode==='auto'?'automatique':'fixe');
  $('fixed-bounds').hidden=state.y_scale_mode==='auto';
  $('ymin').disabled=locked||state.y_scale_mode==='auto';$('ymax').disabled=locked||state.y_scale_mode==='auto';
  document.querySelectorAll('input[name="sample-rate"]').forEach(input=>{
    input.disabled=locked;
    if(!settingsEditing)input.checked=Number(input.value)===Number(state.sample_rate_hz);
  });
  if(!settingsEditing)setRangeControls(Number(state.fixed_y_min),Number(state.fixed_y_max));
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
  let xs=points.map(p=>Number(p[0]));
  let xmin=xs.length?Math.min(...xs):0,xmax=xs.length?Math.max(xmin+1,Math.max(...xs)):1;
  let ymin=Number(state.y_min),ymax=Number(state.y_max);
  if(!Number.isFinite(ymin)||!Number.isFinite(ymax)||ymax<=ymin){ymin=0;ymax=32;}
  if(xmax===xmin){xmin-=.5;xmax+=.5;}if(ymax===ymin){ymin-=Math.max(.05,Math.abs(ymin)*.03);ymax+=Math.max(.05,Math.abs(ymax)*.03);}
  const xmap=x=>area.left+(x-xmin)/(xmax-xmin)*(area.right-area.left);
  const ymap=y=>area.bottom-(y-ymin)/(ymax-ymin)*(area.bottom-area.top);
  ctx.strokeStyle='#344656';ctx.lineWidth=1;ctx.fillStyle='#a8bac8';ctx.font='12px system-ui';
  for(let i=0;i<5;i++){const y=area.top+i*(area.bottom-area.top)/4;ctx.beginPath();ctx.moveTo(area.left,y);ctx.lineTo(area.right,y);ctx.stroke();ctx.fillText((ymax-i*(ymax-ymin)/4).toFixed(2)+' V',2,y+4);}
  ctx.beginPath();ctx.moveTo(area.left,area.top);ctx.lineTo(area.left,area.bottom);ctx.lineTo(area.right,area.bottom);ctx.stroke();
  ctx.fillText(xmin.toFixed(2)+' s',area.left,area.bottom+20);const xmaxText=xmax.toFixed(2)+' s';ctx.fillText(xmaxText,Math.max(area.left,area.right-ctx.measureText(xmaxText).width),area.bottom+20);
  if(points.length){
    ctx.strokeStyle='#68b9ff';ctx.lineWidth=2;ctx.beginPath();
    points.forEach((point,i)=>{const x=xmap(Number(point[0])),y=ymap(Number(point[1]));if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);});ctx.stroke();
    points.forEach((point,i)=>{ctx.fillStyle=state.mode==='cursor'&&i===state.cursor_index?'#71e0a1':'#68b9ff';ctx.beginPath();ctx.arc(xmap(Number(point[0])),ymap(Number(point[1])),state.mode==='cursor'&&i===state.cursor_index?5:2,0,Math.PI*2);ctx.fill();});
    if(state.mode==='cursor'&&points[state.cursor_index]){
      const selected=points[state.cursor_index],pointX=xmap(Number(selected[0])),pointY=ymap(Number(selected[1]));
      const tipWidth=112,tipHeight=46;
      let tipX=pointX+12;if(tipX+tipWidth>area.right)tipX=pointX-tipWidth-12;
      tipX=Math.max(area.left+3,Math.min(area.right-tipWidth-3,tipX));
      const tipY=Math.max(area.top+3,Math.min(area.bottom-tipHeight-3,pointY-tipHeight/2));
      ctx.save();ctx.fillStyle='rgba(16,25,35,.96)';ctx.strokeStyle='#71e0a1';ctx.lineWidth=1;
      ctx.fillRect(tipX,tipY,tipWidth,tipHeight);ctx.strokeRect(tipX,tipY,tipWidth,tipHeight);
      ctx.fillStyle='#b4ffcf';ctx.font='12px system-ui';ctx.textAlign='left';ctx.textBaseline='top';
      ctx.fillText('t: '+Number(selected[0]).toFixed(2)+' s',tipX+8,tipY+7);
      ctx.fillText('y: '+Number(selected[1]).toFixed(2)+' V',tipX+8,tipY+25);ctx.restore();
    }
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
function bindRepeatButton(id,delta){
  const button=$(id);let holdTimer=null,repeatTimer=null,pressed=false,longPress=false;
  const stopRepeating=()=>{pressed=false;if(holdTimer!==null)clearTimeout(holdTimer);if(repeatTimer!==null)clearTimeout(repeatTimer);holdTimer=null;repeatTimer=null;};
  const repeatStep=async()=>{
    if(!pressed)return;
    await sendCommand('cursor_step',{delta},false);
    if(pressed)repeatTimer=setTimeout(repeatStep,130);
  };
  button.addEventListener('pointerdown',event=>{
    if(event.button!==0)return;
    pressed=true;longPress=false;
    if(button.setPointerCapture)button.setPointerCapture(event.pointerId);
    holdTimer=setTimeout(()=>{holdTimer=null;longPress=true;repeatStep();},380);
  });
  button.addEventListener('pointerup',stopRepeating);
  button.addEventListener('pointercancel',()=>{stopRepeating();longPress=false;});
  button.addEventListener('click',event=>{
    if(longPress&&event.detail>0){event.preventDefault();longPress=false;return;}
    longPress=false;sendCommand('cursor_step',{delta});
  });
  button.addEventListener('contextmenu',event=>event.preventDefault());
}
bindRepeatButton('previous',-1);bindRepeatButton('next',1);
window.addEventListener('resize',()=>{if(state)drawChart();});
$('ymin').addEventListener('input',()=>{settingsEditing=true;syncRangeControls('min');});
$('ymax').addEventListener('input',()=>{settingsEditing=true;syncRangeControls('max');});
$('ymin').addEventListener('change',saveYAxisRange);$('ymax').addEventListener('change',saveYAxisRange);
$('scale-toggle').addEventListener('click',toggleScaleMode);
$('record-toggle').addEventListener('click',()=>sendCommand(state&&state.mode==='record'?'record_stop':'record_start'));
$('cursor-toggle').addEventListener('click',()=>sendCommand(state&&state.mode==='cursor'?'cursor_exit':'cursor_enter'));
$('reset').addEventListener('click',resetTrace);
document.querySelectorAll('input[name="sample-rate"]').forEach(input=>input.addEventListener('change',async()=>{
  settingsEditing=true;await sendCommand('set_sampling_rate',{hz:input.value});settingsEditing=false;
}));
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

void updateAutoYAxisFromTrace()
{
    if (MonAxe.NbVal1 <= 0)
    {
        MonAxe.DefineY1MinMax(0.0f, ValMaxVoltmetre);
        return;
    }

    float yMin = ValMaxVoltmetre;
    float yMax = 0.0f;
    for (int i = 0; i < MonAxe.NbVal1; ++i)
    {
        const float value = constrain(float(MonAxe.Line1[i][1]) * pow(10.0f, MonAxe.ExposantY1),
                                      0.0f, ValMaxVoltmetre);
        yMin = min(yMin, value);
        yMax = max(yMax, value);
    }

    if (yMax <= yMin)
    {
        if (yMin >= ValMaxVoltmetre)
        {
            yMin = ValMaxVoltmetre - 0.1f;
            yMax = ValMaxVoltmetre;
        }
        else
        {
            yMin = max(0.0f, yMin - 0.1f);
            yMax = min(ValMaxVoltmetre, yMax + 0.1f);
        }
    }
    MonAxe.DefineY1MinMax(yMin, yMax);
}

void applyYAxisSettings()
{
    MonAxe.FlagautoScaleY = 0;
    if (autoScaleYEnabled)
    {
        updateAutoYAxisFromTrace();
    }
    else
    {
        MonAxe.DefineY1MinMax(fixedYMin, fixedYMax);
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
    applyYAxisSettings();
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
        applyYAxisSettings();
        refreshScope();
        Flag_efface_record_qd_enreg = false;
    }

    applyYAxisSettings();
    recordStartMillis = millis();
    busvoltage = Sensor_ina219.getBusVoltage_V();
    current_mA = Sensor_ina219.getCurrent_mA();
    MonAxe.AddPlot1(0.0f, busvoltage);
    if (autoScaleYEnabled)
    {
        applyYAxisSettings();
    }
    refreshScope();
    runtimeMode = RuntimeMode::Record;
    mylcd.fillRectangle(0, LargScreen - 16, HautScreen, LargScreen, COLOR_BLACK);
    setStatusLine("Record");
    Serial.println("Mode RECORD");
    timer_measure.Init(1000 / samplingRateHz);
    timer_measure.Reset();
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
    json += ",\"y_min\":" + jsonNumber(MonAxe.GetY1Min(), 2);
    json += ",\"y_max\":" + jsonNumber(MonAxe.GetY1Max(), 2);
    json += ",\"fixed_y_min\":" + jsonNumber(fixedYMin, 1);
    json += ",\"fixed_y_max\":" + jsonNumber(fixedYMax, 1);
    json += String(",\"y_scale_mode\":\"") + (autoScaleYEnabled ? "auto" : "fixed") + "\"";
    json += ",\"sample_rate_hz\":" + String(samplingRateHz);
    json += ",\"max_sensor_voltage\":" + jsonNumber(ValMaxVoltmetre, 1);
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
    else if (action == "set_scale_mode")
    {
        if (runtimeMode != RuntimeMode::Wait)
        {
            sendCommandError(409, "réglage disponible en attente uniquement");
            return;
        }
        const String requestedMode = wifiManager.server.arg("mode");
        if (requestedMode != "fixed" && requestedMode != "auto")
        {
            sendCommandError(400, "mode d’échelle invalide");
            return;
        }
        autoScaleYEnabled = requestedMode == "auto";
        applyYAxisSettings();
        refreshScope();
        accepted = true;
    }
    else if (action == "set_y_range")
    {
        if (runtimeMode != RuntimeMode::Wait || autoScaleYEnabled)
        {
            sendCommandError(409, "échelle fixe réglable en attente uniquement");
            return;
        }
        if (!wifiManager.server.hasArg("ymin") || !wifiManager.server.hasArg("ymax"))
        {
            sendCommandError(400, "Vmin et Vmax sont requis");
            return;
        }
        const float requestedMin = wifiManager.server.arg("ymin").toFloat();
        const float requestedMax = wifiManager.server.arg("ymax").toFloat();
        if (!isfinite(requestedMin) || !isfinite(requestedMax) || requestedMin < 0.0f ||
            requestedMax > ValMaxVoltmetre || requestedMin >= requestedMax)
        {
            sendCommandError(400, "il faut 0 ≤ Vmin < Vmax ≤ 32 V");
            return;
        }
        const float roundedMin = roundf(requestedMin * 10.0f) / 10.0f;
        const float roundedMax = roundf(requestedMax * 10.0f) / 10.0f;
        if (roundedMin >= roundedMax)
        {
            sendCommandError(400, "Vmin doit rester inférieur à Vmax");
            return;
        }
        fixedYMin = roundedMin;
        fixedYMax = roundedMax;
        applyYAxisSettings();
        refreshScope();
        accepted = true;
    }
    else if (action == "set_sampling_rate")
    {
        if (runtimeMode != RuntimeMode::Wait)
        {
            sendCommandError(409, "fréquence réglable en attente uniquement");
            return;
        }
        const int requestedRate = wifiManager.server.arg("hz").toInt();
        if (requestedRate != 1 && requestedRate != 2 && requestedRate != 5 && requestedRate != 10)
        {
            sendCommandError(400, "fréquence invalide");
            return;
        }
        samplingRateHz = requestedRate;
        accepted = true;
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
            const float currentTime = float(millis() - recordStartMillis) / 1000.0f;
            busvoltage = Sensor_ina219.getBusVoltage_V();
            current_mA = Sensor_ina219.getCurrent_mA();
            MonAxe.AddPlot1(currentTime, busvoltage);
            if (autoScaleYEnabled)
            {
                applyYAxisSettings();
            }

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
