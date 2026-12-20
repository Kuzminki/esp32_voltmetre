#include <Arduino.h>
#include <ArduinoOTA.h>
#include <GupWifi.h>
#include <WiFi.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <math.h>
#include <sys/time.h>
#include <time.h>
#include <stdlib.h>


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
constexpr float MaxYAxisScaleVoltage = 33.0f;
AxesGup MonAxe(mylcd, 0, 0, HautScreen, LargScreen - 16);
int indiceLecture = 0;

//////////////////////////////////////////////////
// config pour bouton

#include <GupButton.h>

#define PinBoutonPlus 33
#define PinBoutonMoins 27
#define PinBoutonEnter 25

Bouton BoutonPlus(PinBoutonPlus);
Bouton BoutonMoins(PinBoutonMoins);
Bouton BoutonEnter(PinBoutonEnter);

////////////////////////////////////////
// Config de la LED en utilisant jled
#include <jled.h>


// déclare la led
auto led_record = JLed(26).MaxBrightness(58).On().Forever();

// declare le timer entre deux mesures
#include <Guptime.h>
Guptimer timer_measure;
Guptimer timer_display;
Guptimer timer_wait_display;

// Flag pour effacer le dernier enreg quand un nouveau record commence
bool Flag_efface_record_qd_enreg;

// Configuration du capteur INA3221
#include <Wire.h>
#include <Adafruit_INA3221.h>

constexpr uint8_t INA3221_I2C_ADDRESS = 0x40;
constexpr uint8_t INA3221_CHANNEL_1 = 0; // Les canaux de la bibliothèque sont indexés à partir de 0.
constexpr float INA3221_CHANNEL_1_SHUNT_OHMS = 0.1f; // À adapter à la résistance shunt du module.

// Création de l'instance
Adafruit_INA3221 Sensor_ina3221;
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

enum class BootMode
{
    Wifi,
    StandaloneAccessPoint,
    StandaloneOffline,
    SetupWifi
};

enum class SettingsMenuPage
{
    Closed,
    Main,
    Acquisition,
    VoltageBounds,
    VminValues,
    VmaxValues
};

RuntimeMode runtimeMode = RuntimeMode::Wait;
int cursorIndex = -1;
uint64_t cursorSequence = 0;
uint64_t lcdWindowFirstSequence = 0;
bool webAddressVisible = false;
uint32_t webAddressExpiresAtMs = 0;
bool measurementBannerInitialized = false;
String lastMeasurementBannerText;
uint64_t recordStartUs = 0;
bool autoScaleYEnabled = true;
float fixedYMin = 0.0f;
float fixedYMax = 33.0f;
uint32_t samplingIntervalMs = 100;
bool settingsMenuOpen = false;
SettingsMenuPage settingsMenuPage = SettingsMenuPage::Closed;
size_t mainMenuSelection = 0;
size_t acquisitionMenuSelection = 0;
size_t boundsMenuSelection = 0;
size_t valueMenuSelection = 0;
bool networkAvailable = false;
bool otaAvailable = false;
bool webServerAvailable = false;
bool standaloneApMode = false;
bool ntpClockValid = false;
bool captureClockValid = false;
int64_t captureClockAnchorEpochMs = 0;
uint64_t captureClockAnchorElapsedUs = 0;

constexpr uint64_t AcquisitionHistoryCapacity = 3001;
uint64_t acquisitionTotalSamples = 0;
uint64_t acquisitionElapsedUs[AcquisitionHistoryCapacity] = {};
uint16_t acquisitionMillivolts[AcquisitionHistoryCapacity] = {};
uint64_t activeTraceId = 0;
constexpr uint16_t ColorLightRed = 0xFE18; // RGB565: rouge clair

constexpr uint32_t AllowedSamplingIntervalsMs[] = {100, 200, 500, 1000, 2000, 5000, 10000, 30000};
constexpr float AllowedVoltagePresets[] = {0.0f, 3.5f, 5.5f, 10.0f, 20.0f, 33.0f};

void closeSettingsMenu(bool redrawWait);
void refreshSettingsMenuFromState();
void applyYAxisSettings();

// La configuration Wi-Fi est conservée en EEPROM par GupWiFi.
GupWiFi wifiManager;
Gup_web_time networkClock;
constexpr char OtaHostname[] = "gup-voltmetre";
constexpr char StandaloneApSsid[] = "Gup-Voltmetre";
constexpr char StandaloneApPassword[] = "GupConfig";

void drawMenuOutline(int left, int top, int right, int bottom, uint16_t color)
{
    mylcd.drawLine(left, top, right, top, color);
    mylcd.drawLine(left, bottom, right, bottom, color);
    mylcd.drawLine(left, top, left, bottom, color);
    mylcd.drawLine(right, top, right, bottom, color);
}

void drawMenuOptionOutline(size_t optionIndex, uint16_t color)
{
    constexpr int rowLeft = 10;
    constexpr int rowRight = HautScreen - 10;
    constexpr int rowHeight = 32;
    constexpr int firstRowY = 28;
    constexpr int rowGap = 7;
    const int top = firstRowY + static_cast<int>(optionIndex) * (rowHeight + rowGap);
    drawMenuOutline(rowLeft, top, rowRight, top + rowHeight, color);
}

void drawMenuFrame(const char *title, const char *const options[], size_t optionCount, size_t selectedOption)
{
    mylcd.fillRectangle(0, 0, HautScreen, LargScreen, COLOR_BLACK);
    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal6x8);
    const String heading(title);
    const int headingWidth = heading.length() * 6;
    mylcd.drawText(max(0, (HautScreen - headingWidth) / 2), 8, heading, COLOR_LIGHTCYAN);

    constexpr int rowHeight = 32;
    constexpr int firstRowY = 28;
    constexpr int rowGap = 7;
    for (size_t i = 0; i < optionCount; ++i)
    {
        const int top = firstRowY + static_cast<int>(i) * (rowHeight + rowGap);
        const String label(options[i]);
        const int textWidth = label.length() * 11;
        mylcd.setBackgroundColor(COLOR_BLACK);
        mylcd.setFont(Terminal11x16);
        mylcd.drawText(max(0, (HautScreen - textWidth) / 2), top + 8, label, COLOR_WHITE);
    }

    drawMenuOptionOutline(selectedOption, COLOR_GREENYELLOW);

    constexpr int footerTop = 148;
    constexpr int footerBottom = 170;
    constexpr int leftButtonLeft = 10;
    constexpr int leftButtonRight = 94;
    constexpr int rightButtonLeft = 126;
    constexpr int rightButtonRight = HautScreen - 10;
    drawMenuOutline(leftButtonLeft, footerTop, leftButtonRight, footerBottom, COLOR_WHITE);
    drawMenuOutline(rightButtonLeft, footerTop, rightButtonRight, footerBottom, COLOR_WHITE);

    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal6x8);
    const String nextLabel = "+ Haut / - Bas";
    const String chooseLabel = "Enter: OK";
    const int leftLabelX = leftButtonLeft + ((leftButtonRight - leftButtonLeft) - nextLabel.length() * 6) / 2;
    const int rightLabelX = rightButtonLeft + ((rightButtonRight - rightButtonLeft) - chooseLabel.length() * 6) / 2;
    mylcd.drawText(leftLabelX, footerTop + 7, nextLabel, COLOR_WHITE);
    mylcd.drawText(rightLabelX, footerTop + 7, chooseLabel, COLOR_WHITE);
    mylcd.setFont(Terminal6x8);
}

void discardBootButtonEvents()
{
    while (digitalRead(PinBoutonPlus) == LOW || digitalRead(PinBoutonMoins) == LOW ||
           digitalRead(PinBoutonEnter) == LOW)
    {
        BoutonPlus.Surveille();
        BoutonMoins.Surveille();
        BoutonEnter.Surveille();
        BoutonPlus.EventBouton();
        BoutonMoins.EventBouton();
        BoutonEnter.EventBouton();
        delay(10);
    }

    delay(60);
    BoutonPlus.Surveille();
    BoutonMoins.Surveille();
    BoutonEnter.Surveille();
    BoutonPlus.EventBouton();
    BoutonMoins.EventBouton();
    BoutonEnter.EventBouton();
}

size_t selectMenuOption(const char *title, const char *const options[], size_t optionCount, size_t initialOption)
{
    size_t selectedOption = initialOption % optionCount;
    BoutonPlus.FlagLongPressRafale = false;
    BoutonMoins.FlagLongPressRafale = false;
    BoutonEnter.FlagLongPressRafale = false;
    drawMenuFrame(title, options, optionCount, selectedOption);
    discardBootButtonEvents();

    while (true)
    {
        BoutonPlus.Surveille();
        BoutonMoins.Surveille();
        BoutonEnter.Surveille();
        const bool validate = BoutonEnter.EventBouton();
        const bool moveUp = BoutonPlus.EventBouton();
        const bool moveDown = BoutonMoins.EventBouton();

        if (validate)
        {
            return selectedOption;
        }
        if (moveUp || moveDown)
        {
            const size_t previousOption = selectedOption;
            selectedOption = moveUp
                                 ? (selectedOption + optionCount - 1) % optionCount
                                 : (selectedOption + 1) % optionCount;
            drawMenuOptionOutline(previousOption, COLOR_BLACK);
            drawMenuOptionOutline(selectedOption, COLOR_GREENYELLOW);
        }
        delay(10);
    }
}

BootMode chooseBootMode()
{
    static const char *const mainOptions[] = {"Wifi Mode", "Stand-alone", "Setup wifi"};
    static const char *const standaloneOptions[] = {"Access point", "No Access point", "Retour"};
    size_t mainSelection = 0;

    while (true)
    {
        mainSelection = selectMenuOption("MODE DE DEMARRAGE", mainOptions,
                                         sizeof(mainOptions) / sizeof(mainOptions[0]), mainSelection);
        if (mainSelection == 0)
        {
            return BootMode::Wifi;
        }
        if (mainSelection == 2)
        {
            return BootMode::SetupWifi;
        }

        const size_t standaloneSelection = selectMenuOption("STAND-ALONE", standaloneOptions,
                                                            sizeof(standaloneOptions) / sizeof(standaloneOptions[0]), 0);
        if (standaloneSelection == 0)
        {
            return BootMode::StandaloneAccessPoint;
        }
        if (standaloneSelection == 1)
        {
            return BootMode::StandaloneOffline;
        }
        mainSelection = 1;
    }
}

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
        <div class="setting-group"><label class="setting-label" for="ymax"><span>Vmax</span><output id="ymax-value" for="ymax">33,00 V</output></label><input id="ymax" type="range" min="0.1" max="33" step="0.1" value="33"></div>
      </div>
    </div>
    <fieldset id="sample-rates"><legend>Période d’échantillonnage</legend>
      <label><input type="radio" name="sample-interval" value="100" checked> 100 ms</label>
      <label><input type="radio" name="sample-interval" value="200"> 200 ms</label>
      <label><input type="radio" name="sample-interval" value="500"> 500 ms</label>
      <label><input type="radio" name="sample-interval" value="1000"> 1 s</label>
      <label><input type="radio" name="sample-interval" value="2000"> 2 s</label>
      <label><input type="radio" name="sample-interval" value="5000"> 5 s</label>
      <label><input type="radio" name="sample-interval" value="10000"> 10 s</label>
      <label><input type="radio" name="sample-interval" value="30000"> 30 s</label>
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
let traceId=null,lastSequence=-1,historyIncomplete=false,webCursorActive=false,webCursorIndex=-1;
const labels={wait:'ATTENTE',record:'ENREGISTREMENT',cursor:'CURSEUR LCD'};
function showMessage(message,success=false){const el=$('error');el.textContent=message||'';el.className='notice '+(success?'success':'error');}
function updateNotice(){
  if(historyIncomplete)showMessage('Historique incomplet : les points perdus ne sont plus dans le tampon de l’ESP32.');
  else if(commandMessage)showMessage(commandMessage,true);
  else showMessage('',true);
}
async function sendCommand(action,extra={}){
  commandMessage='';showMessage('Envoi de la commande…',true);
  const query=new URLSearchParams();query.set('action',action);
  Object.keys(extra).forEach(key=>query.set(key,extra[key]));
  try{const response=await fetch('/api/command?'+query.toString(),{method:'POST',cache:'no-store'});
    if(!response.ok){const result=await response.json();throw new Error(result.error||('Commande refusée ('+response.status+')'));}
    commandMessage='Commande acceptée';await refresh();
  }catch(error){commandMessage=error.message||'Appareil inaccessible';showMessage(commandMessage);}
}
async function resetTrace(){if(confirm('Effacer tous les points enregistrés ?'))await sendCommand('reset');}
function maxScaleVoltage(){const value=Number(state&&state.max_scale_voltage);return Number.isFinite(value)&&value>0?value:33;}
function setRangeControls(minValue,maxValue){
  const minInput=$('ymin'),maxInput=$('ymax');
  minInput.min='0';minInput.max=(maxValue-0.1).toFixed(1);maxInput.min=(minValue+0.1).toFixed(1);maxInput.max=maxScaleVoltage().toFixed(1);
  minInput.value=Number(minValue).toFixed(1);maxInput.value=Number(maxValue).toFixed(1);
  $('ymin-value').value=Number(minValue).toFixed(1)+' V';$('ymax-value').value=Number(maxValue).toFixed(1)+' V';
}
function syncRangeControls(changed){
  let minValue=Number($('ymin').value),maxValue=Number($('ymax').value);
  if(changed==='min'&&minValue>=maxValue)minValue=Math.max(0,Math.round((maxValue-0.1)*10)/10);
  if(changed==='max'&&maxValue<=minValue)maxValue=Math.min(maxScaleVoltage(),Math.round((minValue+0.1)*10)/10);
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
function updatePointWallTimes(){
  if(!state||!state.clock_valid)return;
  const anchorEpoch=Number(state.clock_anchor_epoch_ms),anchorElapsed=Number(state.clock_anchor_elapsed_s);
  if(!Number.isFinite(anchorEpoch)||!Number.isFinite(anchorElapsed))return;
  points.forEach(point=>{point[3]=anchorEpoch+(point[1]-anchorElapsed)*1000;});
}
async function refresh(){
  if(busy)return;busy=true;
  try{
    const query=new URLSearchParams({since:String(lastSequence),limit:'250'});
    if(traceId)query.set('trace_id',traceId);
    const response=await fetch('/api/state?'+query.toString(),{cache:'no-store'});
    if(!response.ok)throw new Error('Lecture impossible');
    const nextState=await response.json();
    if(traceId!==nextState.trace_id){
      traceId=nextState.trace_id;points=[];lastSequence=-1;historyIncomplete=false;webCursorIndex=-1;webCursorActive=false;
    }
    if(nextState.gap)historyIncomplete=true;
    const incoming=nextState.points||[];
    incoming.forEach(sample=>{
      const sequence=Number(sample[0]);
      if(sequence<=lastSequence)return;
      const breakBefore=lastSequence>=0&&sequence>lastSequence+1;
      if(breakBefore)historyIncomplete=true;
      points.push([sequence,Number(sample[1]),Number(sample[2]),sample[3]===null?null:Number(sample[3]),breakBefore]);
      lastSequence=sequence;
    });
    state=nextState;updatePointWallTimes();render();updateNotice();
  }catch(error){if(!commandMessage)showMessage('Connexion à l’appareil interrompue');}
  finally{busy=false;}
}
function setBrowserCursor(index){
  if(!points.length)return;
  webCursorIndex=Math.max(0,Math.min(points.length-1,index));
  render();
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
  $('count').textContent=points.length.toLocaleString('fr-LU')+' point'+(points.length>1?'s':'');
  const hasPoints=points.length>0,recording=state.mode==='record',lcdCursor=state.mode==='cursor';
  $('record-toggle').textContent=recording?'Arrêter':'Démarrer';
  $('record-toggle').className='button '+(recording?'danger':'primary');
  $('record-toggle').disabled=lcdCursor;
  $('cursor-toggle').textContent=webCursorActive?'Quitter le curseur Web':'Curseur Web';
  $('cursor-toggle').className='button '+(webCursorActive?'cursor-exit':'cursor-enter');
  $('cursor-toggle').disabled=!hasPoints;
  $('previous').disabled=!webCursorActive||webCursorIndex<=0;
  $('next').disabled=!webCursorActive||webCursorIndex>=points.length-1;
  $('reset').disabled=recording||!hasPoints;
  if(webCursorActive&&points[webCursorIndex]){
    const point=points[webCursorIndex],wallTime=point[3]===null?'heure non synchronisée':new Date(point[3]).toLocaleString('fr-LU',{timeZone:'Europe/Luxembourg'});
    $('cursor-value').textContent='Point '+(Number(point[0])+1)+' · '+point[1].toFixed(2)+' s · '+point[2].toFixed(3)+' V · '+wallTime;
  }else $('cursor-value').textContent='';
  const locked=state.mode!=='wait';
  $('scale-toggle').disabled=locked;
  $('scale-toggle').textContent='Échelle Y : '+(state.y_scale_mode==='auto'?'automatique':'fixe');
  $('fixed-bounds').hidden=state.y_scale_mode==='auto';
  $('ymin').disabled=locked||state.y_scale_mode==='auto';$('ymax').disabled=locked||state.y_scale_mode==='auto';
  document.querySelectorAll('input[name="sample-interval"]').forEach(input=>{
    input.disabled=locked;
    if(!settingsEditing)input.checked=Number(input.value)===Number(state.sample_interval_ms);
  });
  if(!settingsEditing)setRangeControls(Number(state.fixed_y_min),Number(state.fixed_y_max));
  drawChart();
}
function timestampLabel(elapsedSeconds,includeDate=false){
  if(!state||!state.clock_valid)return '—';
  const epoch=Number(state.clock_anchor_epoch_ms)+(elapsedSeconds-Number(state.clock_anchor_elapsed_s))*1000;
  if(!Number.isFinite(epoch))return '—';
  const options=includeDate?{timeZone:'Europe/Luxembourg',day:'2-digit',month:'2-digit',year:'numeric',hour:'2-digit',minute:'2-digit',second:'2-digit'}:{timeZone:'Europe/Luxembourg',hour:'2-digit',minute:'2-digit',second:'2-digit'};
  return new Date(epoch).toLocaleString('fr-LU',options);
}
function decimatedIndices(areaWidth,xmin,xmax){
  if(points.length<=areaWidth*2)return points.map((_,i)=>i);
  const buckets=Array.from({length:areaWidth},()=>null),span=Math.max(1e-9,xmax-xmin);
  points.forEach((point,index)=>{
    const bucket=Math.max(0,Math.min(areaWidth-1,Math.floor((point[1]-xmin)/span*areaWidth)));
    let entry=buckets[bucket];
    if(!entry)entry=buckets[bucket]={first:index,last:index,min:index,max:index,minY:point[2],maxY:point[2],breaks:[]};
    entry.last=index;
    if(point[2]<entry.minY){entry.minY=point[2];entry.min=index;}
    if(point[2]>entry.maxY){entry.maxY=point[2];entry.max=index;}
    if(point[4])entry.breaks.push(index);
  });
  const indices=[];
  buckets.forEach(entry=>{
    if(!entry)return;
    const picks=[entry.first,entry.min,entry.max,entry.last,...entry.breaks].sort((a,b)=>a-b);
    picks.forEach(index=>{if(indices[indices.length-1]!==index)indices.push(index);});
  });
  return indices;
}
function getChart(){
  const rect=canvas.getBoundingClientRect(),dpr=window.devicePixelRatio||1;
  const width=Math.max(1,rect.width),height=Math.max(1,rect.height);
  if(canvas.width!==Math.round(width*dpr)||canvas.height!==Math.round(height*dpr)){
    canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);
  }
  ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);
  const area={left:54,right:width-14,top:38,bottom:height-58};
  let xmin=points.length?points[0][1]:0,xmax=points.length?points[points.length-1][1]:1;
  if(xmax<=xmin)xmax=xmin+1;
  let ymin=Number(state&&state.y_min),ymax=Number(state&&state.y_max);
  if(state&&state.y_scale_mode==='auto'&&points.length){
    ymin=Infinity;ymax=-Infinity;
    points.forEach(point=>{ymin=Math.min(ymin,point[2]);ymax=Math.max(ymax,point[2]);});
    if(ymax<=ymin){ymin-=0.1;ymax+=0.1;}
    else{const margin=(ymax-ymin)*0.05;ymin=Math.max(0,ymin-margin);ymax+=margin;}
  }
  if(!Number.isFinite(ymin)||!Number.isFinite(ymax)||ymax<=ymin){ymin=0;ymax=32;}
  const xmap=x=>area.left+(x-xmin)/(xmax-xmin)*(area.right-area.left);
  const ymap=y=>area.bottom-(y-ymin)/(ymax-ymin)*(area.bottom-area.top);
  ctx.strokeStyle='#344656';ctx.lineWidth=1;ctx.fillStyle='#a8bac8';ctx.font='12px system-ui';
  for(let i=0;i<5;i++){
    const y=area.top+i*(area.bottom-area.top)/4;
    ctx.beginPath();ctx.moveTo(area.left,y);ctx.lineTo(area.right,y);ctx.stroke();
    ctx.fillText((ymax-i*(ymax-ymin)/4).toFixed(2)+' V',2,y+4);
  }
  ctx.beginPath();ctx.moveTo(area.left,area.top);ctx.lineTo(area.left,area.bottom);ctx.lineTo(area.right,area.bottom);ctx.stroke();
  ctx.fillStyle='#a8bac8';ctx.textAlign='left';ctx.fillText('Temps écoulé',area.left,15);
  ctx.fillText('Heure réelle (Europe/Luxembourg)',area.left,height-7);
  for(let i=0;i<5;i++){
    const elapsed=xmin+(xmax-xmin)*i/4,x=xmap(elapsed);
    ctx.textAlign=i===0?'left':i===4?'right':'center';
    ctx.fillText(elapsed.toFixed(2)+' s',x,31);
    ctx.fillText(timestampLabel(elapsed),x,area.bottom+20);
  }
  if(points.length){
    ctx.strokeStyle='#68b9ff';ctx.lineWidth=2;ctx.beginPath();
    decimatedIndices(Math.max(1,Math.floor(area.right-area.left)),xmin,xmax).forEach((index,position)=>{
      const point=points[index],x=xmap(point[1]),y=ymap(point[2]);
      if(position===0||point[4])ctx.moveTo(x,y);else ctx.lineTo(x,y);
    });ctx.stroke();
    if(webCursorActive&&points[webCursorIndex]){
      const selected=points[webCursorIndex],px=xmap(selected[1]),py=ymap(selected[2]);
      ctx.fillStyle='#71e0a1';ctx.beginPath();ctx.arc(px,py,5,0,Math.PI*2);ctx.fill();
      const tipWidth=142,tipHeight=48;let tipX=px+12;if(tipX+tipWidth>area.right)tipX=px-tipWidth-12;
      tipX=Math.max(area.left+3,Math.min(area.right-tipWidth-3,tipX));
      const tipY=Math.max(area.top+3,Math.min(area.bottom-tipHeight-3,py-tipHeight/2));
      ctx.save();ctx.fillStyle='rgba(16,25,35,.96)';ctx.strokeStyle='#71e0a1';ctx.lineWidth=1;
      ctx.fillRect(tipX,tipY,tipWidth,tipHeight);ctx.strokeRect(tipX,tipY,tipWidth,tipHeight);
      ctx.fillStyle='#b4ffcf';ctx.font='12px system-ui';ctx.textAlign='left';ctx.textBaseline='top';
      ctx.fillText('t: '+selected[1].toFixed(2)+' s',tipX+8,tipY+7);
      ctx.fillText('y: '+selected[2].toFixed(3)+' V',tipX+8,tipY+25);ctx.restore();
    }
    chart={area,xmap,ymap,xmin,xmax};
  }else{
    chart=null;ctx.fillStyle='#a8bac8';ctx.textAlign='center';ctx.fillText('Aucune mesure enregistrée',width/2,(area.top+area.bottom)/2);ctx.textAlign='start';
  }
}
function drawChart(){getChart();}
function nearestPointIndex(x,y){
  const elapsed=chart.xmin+(x-chart.area.left)/(chart.area.right-chart.area.left)*(chart.xmax-chart.xmin);
  let low=0,high=points.length;
  while(low<high){const middle=(low+high)>>1;if(points[middle][1]<elapsed)low=middle+1;else high=middle;}
  const samplesPerPixel=Math.max(1,points.length/(chart.area.right-chart.area.left));
  const radius=Math.ceil(samplesPerPixel*2)+2,start=Math.max(0,low-radius),end=Math.min(points.length-1,low+radius);
  let best=start,bestDistance=Infinity;
  for(let i=start;i<=end;i++){
    const dx=chart.xmap(points[i][1])-x,dy=chart.ymap(points[i][2])-y,distance=dx*dx+dy*dy;
    if(distance<bestDistance){bestDistance=distance;best=i;}
  }
  return best;
}
canvas.addEventListener('pointerup',event=>{
  if(!webCursorActive||!chart||!points.length)return;
  const rect=canvas.getBoundingClientRect();
  setBrowserCursor(nearestPointIndex(event.clientX-rect.left,event.clientY-rect.top));
});
function stepBrowserCursor(delta){if(webCursorActive)setBrowserCursor(webCursorIndex+delta);}
function bindRepeatButton(id,delta){
  const button=$(id);let holdTimer=null,repeatTimer=null,pressed=false,longPress=false;
  const stopRepeating=()=>{pressed=false;if(holdTimer!==null)clearTimeout(holdTimer);if(repeatTimer!==null)clearTimeout(repeatTimer);holdTimer=null;repeatTimer=null;};
  const repeatStep=()=>{if(!pressed)return;stepBrowserCursor(delta);if(pressed)repeatTimer=setTimeout(repeatStep,130);};
  button.addEventListener('pointerdown',event=>{
    if(event.button!==0)return;pressed=true;longPress=false;
    if(button.setPointerCapture)button.setPointerCapture(event.pointerId);
    holdTimer=setTimeout(()=>{holdTimer=null;longPress=true;repeatStep();},380);
  });
  button.addEventListener('pointerup',stopRepeating);
  button.addEventListener('pointercancel',()=>{stopRepeating();longPress=false;});
  button.addEventListener('click',event=>{
    if(longPress&&event.detail>0){event.preventDefault();longPress=false;return;}
    longPress=false;stepBrowserCursor(delta);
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
$('cursor-toggle').addEventListener('click',()=>{
  webCursorActive=!webCursorActive;
  if(webCursorActive&&points.length)webCursorIndex=points.length-1;
  render();
});
$('reset').addEventListener('click',resetTrace);
document.querySelectorAll('input[name="sample-interval"]').forEach(input=>input.addEventListener('change',async()=>{
  settingsEditing=true;await sendCommand('set_sampling_interval',{ms:input.value});settingsEditing=false;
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

uint64_t oldestSampleSequence()
{
    return acquisitionTotalSamples > AcquisitionHistoryCapacity
               ? acquisitionTotalSamples - AcquisitionHistoryCapacity
               : 0;
}

bool readSample(uint64_t sequence, uint64_t &elapsedUs, uint16_t &millivolts)
{
    if (sequence < oldestSampleSequence() || sequence >= acquisitionTotalSamples)
    {
        return false;
    }
    const uint64_t slot = sequence % AcquisitionHistoryCapacity;
    elapsedUs = acquisitionElapsedUs[slot];
    millivolts = acquisitionMillivolts[slot];
    return true;
}

bool wallTimeForElapsed(uint64_t elapsedUs, int64_t &epochMilliseconds)
{
    if (!captureClockValid)
    {
        return false;
    }
    const int64_t elapsedDeltaUs = static_cast<int64_t>(elapsedUs) - static_cast<int64_t>(captureClockAnchorElapsedUs);
    epochMilliseconds = captureClockAnchorEpochMs + elapsedDeltaUs / 1000;
    return true;
}

bool currentEpochMilliseconds(int64_t &epochMilliseconds)
{
    timeval now{};
    gettimeofday(&now, nullptr);
    if (now.tv_sec < 1704067200) // 2024-01-01: refuse the unsynchronized 1970 clock.
    {
        return false;
    }
    epochMilliseconds = static_cast<int64_t>(now.tv_sec) * 1000 + now.tv_usec / 1000;
    return true;
}

void setCaptureClockAnchor(uint64_t elapsedUs)
{
    int64_t epochMilliseconds = 0;
    if (!currentEpochMilliseconds(epochMilliseconds))
    {
        captureClockValid = false;
        return;
    }
    captureClockAnchorEpochMs = epochMilliseconds;
    captureClockAnchorElapsedUs = elapsedUs;
    captureClockValid = true;
}

void updateClockSynchronization()
{
    if (ntpClockValid || !networkAvailable)
    {
        return;
    }
    int64_t epochMilliseconds = 0;
    if (!currentEpochMilliseconds(epochMilliseconds))
    {
        return;
    }

    ntpClockValid = true;
    if (acquisitionTotalSamples > 0)
    {
        const uint64_t elapsedUs = esp_timer_get_time() - recordStartUs;
        setCaptureClockAnchor(elapsedUs);
        Serial.println("NTP clock became valid; current acquisition timestamps are now available");
    }
}

void clearAcquisitionHistory()
{
    acquisitionTotalSamples = 0;
    captureClockValid = false;
    ++activeTraceId;
}

void appendAcquisitionSample(uint64_t elapsedUs, float voltage)
{
    const uint64_t slot = acquisitionTotalSamples % AcquisitionHistoryCapacity;
    acquisitionElapsedUs[slot] = elapsedUs;
    const long millivolts = lroundf(voltage * 1000.0f);
    acquisitionMillivolts[slot] = static_cast<uint16_t>(constrain(millivolts, 0L, 65535L));
    ++acquisitionTotalSamples;
}

bool isAllowedSamplingInterval(uint32_t intervalMs)
{
    for (uint32_t allowed : AllowedSamplingIntervalsMs)
    {
        if (intervalMs == allowed)
        {
            return true;
        }
    }
    return false;
}

String unsigned64ToString(uint64_t value)
{
    char buffer[21];
    snprintf(buffer, sizeof(buffer), "%llu", static_cast<unsigned long long>(value));
    return String(buffer);
}

String traceIdToString()
{
    char buffer[17];
    snprintf(buffer, sizeof(buffer), "%016llx", static_cast<unsigned long long>(activeTraceId));
    return String(buffer);
}

void drawStandaloneAccessScreen()
{
    mylcd.fillRectangle(0, 0, HautScreen, LargScreen, COLOR_BLACK);
    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal11x16);
    mylcd.drawText(44, 10, "ACCESS POINT", COLOR_LIGHTCYAN);
    mylcd.setFont(Terminal6x8);
    mylcd.drawText(18, 39, "Reseau", COLOR_WHITE);
    mylcd.setFont(Terminal11x16);
    mylcd.drawText(18, 50, StandaloneApSsid, COLOR_GREENYELLOW);
    mylcd.setFont(Terminal6x8);
    mylcd.drawText(18, 79, "Code", COLOR_WHITE);
    mylcd.setFont(Terminal11x16);
    mylcd.drawText(18, 90, StandaloneApPassword, COLOR_GREENYELLOW);
    mylcd.setFont(Terminal6x8);
    mylcd.drawText(18, 122, "Connectez-vous puis ouvrez :", COLOR_WHITE);
    mylcd.drawText(51, 143, String("http://") + WiFi.softAPIP().toString(), COLOR_LIGHTCYAN);
    mylcd.setFont(Terminal6x8);
}

void drawWebAccessInfo()
{
    if (standaloneApMode)
    {
        drawStandaloneAccessScreen();
        return;
    }
    const int y = LargScreen - 16;
    mylcd.fillRectangle(0, y, HautScreen, LargScreen, COLOR_BLACK);
    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal6x8);
    mylcd.drawText(0, y, String("http://") + WiFi.localIP().toString(), COLOR_LIGHTCYAN);
    measurementBannerInitialized = false;
}

void drawMeasurementBanner(bool force = false)
{
    if (standaloneApMode || settingsMenuOpen ||
        (webAddressVisible && runtimeMode != RuntimeMode::Record))
    {
        return;
    }
    const uint16_t bannerColor = runtimeMode == RuntimeMode::Record ? ColorLightRed : COLOR_WHITE;
    const int y = LargScreen - 16;
    char valueText[32];
    snprintf(valueText, sizeof(valueText), "%6.2f V %7.1f mA", busvoltage, current_mA);
    const String formatted(valueText);

    if (!measurementBannerInitialized)
    {
        mylcd.fillRectangle(0, y, HautScreen, LargScreen, bannerColor);
        measurementBannerInitialized = true;
        lastMeasurementBannerText = "";
    }
    if (force || formatted != lastMeasurementBannerText)
    {
        mylcd.setBackgroundColor(bannerColor);
        mylcd.setFont(Terminal11x16);
        mylcd.drawText(0, y, formatted, COLOR_NAVY);
        lastMeasurementBannerText = formatted;
    }
    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal6x8);
}

void refreshScope()
{
    if (standaloneApMode)
    {
        return;
    }
    if (MonAxe.NbVal1 > 0)
    {
        MonAxe.RefreshAllLines();
    }
    else
    {
        MonAxe.ClearAll();
    }
}

void redrawWaitScreen()
{
    webAddressVisible = false;
    webAddressExpiresAtMs = 0;
    measurementBannerInitialized = false;
    MonAxe.LastNbVal1 = 0;
    MonAxe.InitAxes();
    applyYAxisSettings();
    refreshScope();
    if (standaloneApMode)
    {
        drawStandaloneAccessScreen();
    }
    else
    {
        drawMeasurementBanner(true);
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

void rebuildLcdWindow(uint64_t firstSequence)
{
    const uint64_t oldest = oldestSampleSequence();
    const uint64_t total = acquisitionTotalSamples;
    if (total == 0)
    {
        MonAxe.ClearLine1();
        MonAxe.NbVal1 = 0;
        MonAxe.LastNbVal1 = 0;
        lcdWindowFirstSequence = 0;
        refreshScope();
        return;
    }

    if (firstSequence < oldest)
    {
        firstSequence = oldest;
    }
    const uint64_t lastFullWindowStart = total > NBValMAXLine ? total - NBValMAXLine : oldest;
    if (firstSequence > lastFullWindowStart)
    {
        firstSequence = lastFullWindowStart;
    }

    MonAxe.ClearLine1();
    MonAxe.NbVal1 = 0;
    MonAxe.LastNbVal1 = 0;
    lcdWindowFirstSequence = firstSequence;
    const uint64_t endSequence = min(total, firstSequence + NBValMAXLine);
    for (uint64_t sequence = firstSequence; sequence < endSequence; ++sequence)
    {
        uint64_t elapsedUs = 0;
        uint16_t millivolts = 0;
        if (!readSample(sequence, elapsedUs, millivolts))
        {
            continue;
        }
        MonAxe.AddPlot1(static_cast<float>(elapsedUs) / 1000000.0f,
                        static_cast<float>(millivolts) / 1000.0f);
    }
    applyYAxisSettings();
    refreshScope();
}

void drawLcdCursorValue()
{
    uint64_t elapsedUs = 0;
    uint16_t millivolts = 0;
    char cursorValue[32];
    const bool hasSample = readSample(cursorSequence, elapsedUs, millivolts);
    if (hasSample)
    {
        snprintf(cursorValue, sizeof(cursorValue), "t:%.2fs y:%.3fV",
                 static_cast<double>(elapsedUs) / 1000000.0,
                 static_cast<double>(millivolts) / 1000.0);
    }
    else
    {
        snprintf(cursorValue, sizeof(cursorValue), "t: -- s y: -- V");
    }

    const int bannerY = LargScreen - 16;
    mylcd.fillRectangle(0, bannerY, HautScreen, LargScreen, COLOR_LIGHTGREEN);
    mylcd.setBackgroundColor(COLOR_LIGHTGREEN);
    mylcd.setFont(Terminal11x16);
    String cursorText(cursorValue);
    int textWidth = mylcd.getTextWidth(cursorText);
    if (textWidth > HautScreen && hasSample)
    {
        // Pour les durées longues, on garde la hauteur de police mais on resserre
        // l'espacement entre caractères afin de faire tenir les deux valeurs.
        snprintf(cursorValue, sizeof(cursorValue), "t%.2fs%.3fV",
                 static_cast<double>(elapsedUs) / 1000000.0,
                 static_cast<double>(millivolts) / 1000.0);
        cursorText = cursorValue;
        textWidth = static_cast<int>(mylcd.getTextWidth(cursorText)) -
                    static_cast<int>(cursorText.length()) + 1;
        int textX = max(0, (HautScreen - textWidth) / 2);
        for (size_t i = 0; i < cursorText.length(); ++i)
        {
            const uint16_t characterWidth = mylcd.drawChar(textX, bannerY, cursorText.charAt(i), COLOR_BLACK);
            textX += characterWidth;
        }
    }
    else
    {
        const int textX = max(0, (HautScreen - textWidth) / 2);
        mylcd.drawText(textX, bannerY, cursorText, COLOR_BLACK);
    }
    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal6x8);
}

void redrawLcdCursor()
{
    if (cursorSequence < lcdWindowFirstSequence || MonAxe.NbVal1 <= 0)
    {
        return;
    }
    cursorIndex = static_cast<int>(cursorSequence - lcdWindowFirstSequence);
    if (cursorIndex >= 0 && cursorIndex < MonAxe.NbVal1)
    {
        MonAxe.drawCursor(cursorIndex, COLOR_LIGHTGREEN);
        drawLcdCursorValue();
    }
}

void clearTrace()
{
    const bool settingsWereOpen = settingsMenuOpen;
    closeSettingsMenu(false);
    if (runtimeMode == RuntimeMode::Cursor && cursorIndex >= 0 && cursorIndex < MonAxe.NbVal1)
    {
        MonAxe.drawCursor(cursorIndex, COLOR_BLACK);
    }
    runtimeMode = RuntimeMode::Wait;
    cursorIndex = -1;
    cursorSequence = 0;
    MonAxe.SetCoordinatePointVisible(true);
    BoutonPlus.FlagLongPressRafale = false;
    BoutonMoins.FlagLongPressRafale = false;
    clearAcquisitionHistory();
    MonAxe.NbVal1 = 0;
    indiceLecture = 0;
    Flag_efface_record_qd_enreg = false;
    timer_measure.Init(200);
    timer_wait_display.Reset();
    measurementBannerInitialized = false;
    if (settingsWereOpen || standaloneApMode)
    {
        redrawWaitScreen();
    }
    else
    {
        applyYAxisSettings();
        refreshScope();
        drawMeasurementBanner(true);
    }
}

constexpr size_t SettingsMenuVisibleRows = 7;
constexpr int SettingsMenuFirstRowY = 22;
constexpr int SettingsMenuRowHeight = 15;
constexpr int SettingsMenuRowGap = 2;
constexpr int SettingsMenuRowLeft = 10;
constexpr int SettingsMenuRowRight = HautScreen - 10;
bool settingsMenuPainted = false;
SettingsMenuPage paintedSettingsPage = SettingsMenuPage::Closed;
String paintedSettingsTitle;
String paintedSettingsLabels[10];
bool paintedSettingsDisabled[10] = {};
size_t paintedSettingsCount = 0;
size_t paintedSettingsSelection = 0;
size_t paintedSettingsWindowStart = 0;

String formatSettingsVoltage(float value, uint8_t decimals)
{
    char buffer[16];
    snprintf(buffer, sizeof(buffer), "%.*f", decimals, static_cast<double>(value));
    return String(buffer);
}

String formatSamplingInterval(uint32_t intervalMs)
{
    char buffer[20];
    if (intervalMs < 1000)
    {
        snprintf(buffer, sizeof(buffer), "%.1f s", static_cast<double>(intervalMs) / 1000.0);
    }
    else
    {
        snprintf(buffer, sizeof(buffer), "%lu s", static_cast<unsigned long>(intervalMs / 1000));
    }
    return String(buffer);
}

size_t currentSettingsSelection()
{
    switch (settingsMenuPage)
    {
    case SettingsMenuPage::Main:
        return mainMenuSelection;
    case SettingsMenuPage::Acquisition:
        return acquisitionMenuSelection;
    case SettingsMenuPage::VoltageBounds:
        return boundsMenuSelection;
    case SettingsMenuPage::VminValues:
    case SettingsMenuPage::VmaxValues:
        return valueMenuSelection;
    case SettingsMenuPage::Closed:
        break;
    }
    return 0;
}

void setCurrentSettingsSelection(size_t selection)
{
    switch (settingsMenuPage)
    {
    case SettingsMenuPage::Main:
        mainMenuSelection = selection;
        break;
    case SettingsMenuPage::Acquisition:
        acquisitionMenuSelection = selection;
        break;
    case SettingsMenuPage::VoltageBounds:
        boundsMenuSelection = selection;
        break;
    case SettingsMenuPage::VminValues:
    case SettingsMenuPage::VmaxValues:
        valueMenuSelection = selection;
        break;
    case SettingsMenuPage::Closed:
        break;
    }
}

size_t buildVoltageChoices(bool forVmax, float *choices)
{
    size_t count = 0;
    const size_t presetCount = sizeof(AllowedVoltagePresets) / sizeof(AllowedVoltagePresets[0]);
    for (size_t i = 0; i < presetCount; ++i)
    {
        const float value = AllowedVoltagePresets[i];
        if (!forVmax && i == presetCount - 1)
        {
            // 33 V is reserved for Vmax so that Vmax can always exceed Vmin.
            continue;
        }
        if (forVmax && value <= fixedYMin)
        {
            continue;
        }
        choices[count++] = value;
    }
    return count;
}

size_t nearestChoiceIndex(const float *choices, size_t count, float currentValue)
{
    if (count == 0)
    {
        return 0;
    }
    size_t nearest = 0;
    float nearestDistance = fabsf(choices[0] - currentValue);
    for (size_t i = 1; i < count; ++i)
    {
        const float distance = fabsf(choices[i] - currentValue);
        if (distance < nearestDistance)
        {
            nearest = i;
            nearestDistance = distance;
        }
    }
    return nearest;
}

void buildSettingsMenuOptions(String *labels, bool *disabled, size_t &count, String &title)
{
    for (size_t i = 0; i < 10; ++i)
    {
        disabled[i] = false;
    }

    switch (settingsMenuPage)
    {
    case SettingsMenuPage::Main:
        title = "REGLAGES";
        count = 5;
        labels[0] = autoScaleYEnabled ? "Echelle [AUTO]" : "Echelle [FIXE]";
        labels[1] = String("Acquisition ") + formatSamplingInterval(samplingIntervalMs);
        labels[2] = autoScaleYEnabled
                        ? "Vmin/Vmax - Inactif"
                        : String("Vmin ") + formatSettingsVoltage(fixedYMin, 1) + " V / Vmax " +
                              formatSettingsVoltage(fixedYMax, 2) + " V";
        labels[3] = "Effacer la trace";
        labels[4] = "Retour Attente";
        disabled[2] = autoScaleYEnabled;
        break;

    case SettingsMenuPage::Acquisition:
        title = "ACQUISITION";
        count = sizeof(AllowedSamplingIntervalsMs) / sizeof(AllowedSamplingIntervalsMs[0]);
        for (size_t i = 0; i < count; ++i)
        {
            labels[i] = formatSamplingInterval(AllowedSamplingIntervalsMs[count - 1 - i]);
        }
        labels[count++] = "Retour";
        break;

    case SettingsMenuPage::VoltageBounds:
        title = "VMIN / VMAX";
        count = 3;
        labels[0] = String("Vmin : ") + formatSettingsVoltage(fixedYMin, 1) + " V";
        labels[1] = String("Vmax : ") + formatSettingsVoltage(fixedYMax, 2) + " V";
        labels[2] = "Retour";
        break;

    case SettingsMenuPage::VminValues:
    case SettingsMenuPage::VmaxValues:
    {
        const bool forVmax = settingsMenuPage == SettingsMenuPage::VmaxValues;
        title = forVmax
                    ? String("VMAX ") + formatSettingsVoltage(fixedYMax, 2) + " > " +
                          formatSettingsVoltage(fixedYMin, 1)
                    : String("VMIN ") + formatSettingsVoltage(fixedYMin, 1) + " < " +
                          formatSettingsVoltage(fixedYMax, 2);
        float choices[6];
        count = buildVoltageChoices(forVmax, choices);
        for (size_t i = 0; i < count; ++i)
        {
            labels[i] = formatSettingsVoltage(choices[count - 1 - i], 1) + " V";
        }
        labels[count++] = "Retour";
        break;
    }

    case SettingsMenuPage::Closed:
        title = "";
        count = 0;
        break;
    }
}

size_t settingsWindowStart(size_t selection, size_t optionCount)
{
    if (optionCount <= SettingsMenuVisibleRows)
    {
        return 0;
    }
    return (selection / SettingsMenuVisibleRows) * SettingsMenuVisibleRows;
}

void drawSettingsMenuHeader(const String &title, size_t selection, size_t optionCount)
{
    const String heading = title + " " + String(selection + 1) + "/" + String(optionCount);
    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal6x8);
    const int headingWidth = heading.length() * 6;
    mylcd.drawText(max(0, (HautScreen - headingWidth) / 2), 8, heading, COLOR_LIGHTCYAN);
}

void drawSettingsMenuRow(const String *labels, const bool *disabled,
                         size_t optionIndex, size_t row, size_t selection)
{
    const int top = SettingsMenuFirstRowY + static_cast<int>(row) * (SettingsMenuRowHeight + SettingsMenuRowGap);
    const int bottom = top + SettingsMenuRowHeight;
    mylcd.fillRectangle(SettingsMenuRowLeft + 1, top + 1, SettingsMenuRowRight - 1, bottom - 1, COLOR_BLACK);
    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal6x8);
    mylcd.drawText(SettingsMenuRowLeft + 7, top + 3, labels[optionIndex],
                   disabled[optionIndex] ? COLOR_GRAY : COLOR_WHITE);
    if (optionIndex == selection && !disabled[optionIndex])
    {
        drawMenuOutline(SettingsMenuRowLeft, top, SettingsMenuRowRight, bottom, COLOR_GREENYELLOW);
    }
    mylcd.setFont(Terminal6x8);
}

void drawSettingsMenuRows(const String *labels, const bool *disabled, size_t optionCount,
                          size_t selection, size_t windowStart)
{
    for (size_t row = 0; row < SettingsMenuVisibleRows && windowStart + row < optionCount; ++row)
    {
        drawSettingsMenuRow(labels, disabled, windowStart + row, row, selection);
    }
}

void drawSettingsMenuFooter()
{
    constexpr int footerTop = 148;
    constexpr int footerBottom = 170;
    constexpr int leftButtonLeft = 10;
    constexpr int leftButtonRight = 94;
    constexpr int rightButtonLeft = 126;
    constexpr int rightButtonRight = HautScreen - 10;
    drawMenuOutline(leftButtonLeft, footerTop, leftButtonRight, footerBottom, COLOR_WHITE);
    drawMenuOutline(rightButtonLeft, footerTop, rightButtonRight, footerBottom, COLOR_WHITE);

    mylcd.setBackgroundColor(COLOR_BLACK);
    mylcd.setFont(Terminal6x8);
    const String nextLabel = "+ Haut / - Bas";
    const String chooseLabel = "Enter: OK";
    const int leftLabelX = leftButtonLeft + ((leftButtonRight - leftButtonLeft) - nextLabel.length() * 6) / 2;
    const int rightLabelX = rightButtonLeft + ((rightButtonRight - rightButtonLeft) - chooseLabel.length() * 6) / 2;
    mylcd.drawText(leftLabelX, footerTop + 7, nextLabel, COLOR_WHITE);
    mylcd.drawText(rightLabelX, footerTop + 7, chooseLabel, COLOR_WHITE);
}

void drawSettingsMenu(bool fullRedraw)
{
    if (!settingsMenuOpen)
    {
        return;
    }

    String labels[10];
    bool disabled[10];
    size_t count = 0;
    String title;
    buildSettingsMenuOptions(labels, disabled, count, title);
    if (count == 0)
    {
        return;
    }

    size_t selection = currentSettingsSelection();
    if (selection >= count)
    {
        selection = 0;
        setCurrentSettingsSelection(selection);
    }
    if (disabled[selection])
    {
        selection = 0;
        setCurrentSettingsSelection(selection);
    }
    const size_t windowStart = settingsWindowStart(selection, count);

    const bool firstPaint = fullRedraw || !settingsMenuPainted;
    const bool pageChanged = !firstPaint && paintedSettingsPage != settingsMenuPage;
    const bool windowChanged = !firstPaint && paintedSettingsWindowStart != windowStart;
    const bool countChanged = !firstPaint && paintedSettingsCount != count;
    const bool redrawVisibleRows = firstPaint || pageChanged || windowChanged || countChanged;
    const bool headerChanged = firstPaint || redrawVisibleRows || paintedSettingsTitle != title ||
                               paintedSettingsSelection != selection || paintedSettingsCount != count;

    if (firstPaint)
    {
        mylcd.fillRectangle(0, 0, HautScreen, LargScreen, COLOR_BLACK);
        drawSettingsMenuHeader(title, selection, count);
        drawSettingsMenuRows(labels, disabled, count, selection, windowStart);
        drawSettingsMenuFooter();
    }
    else
    {
        if (headerChanged)
        {
            mylcd.fillRectangle(0, 0, HautScreen, 23, COLOR_BLACK);
            drawSettingsMenuHeader(title, selection, count);
        }
        if (redrawVisibleRows)
        {
            mylcd.fillRectangle(0, SettingsMenuFirstRowY - 2, HautScreen, 143, COLOR_BLACK);
            drawSettingsMenuRows(labels, disabled, count, selection, windowStart);
        }
        else
        {
            if (paintedSettingsSelection != selection &&
                paintedSettingsSelection >= paintedSettingsWindowStart &&
                paintedSettingsSelection < paintedSettingsWindowStart + SettingsMenuVisibleRows &&
                paintedSettingsSelection < paintedSettingsCount &&
                !paintedSettingsDisabled[paintedSettingsSelection])
            {
                const size_t oldRow = paintedSettingsSelection - paintedSettingsWindowStart;
                const int oldTop = SettingsMenuFirstRowY +
                                   static_cast<int>(oldRow) * (SettingsMenuRowHeight + SettingsMenuRowGap);
                drawMenuOutline(SettingsMenuRowLeft, oldTop, SettingsMenuRowRight,
                                oldTop + SettingsMenuRowHeight, COLOR_BLACK);
            }

            for (size_t row = 0; row < SettingsMenuVisibleRows && windowStart + row < count; ++row)
            {
                const size_t optionIndex = windowStart + row;
                if (optionIndex >= paintedSettingsCount || labels[optionIndex] != paintedSettingsLabels[optionIndex] ||
                    disabled[optionIndex] != paintedSettingsDisabled[optionIndex])
                {
                    drawSettingsMenuRow(labels, disabled, optionIndex, row, selection);
                }
            }

            if (paintedSettingsSelection != selection && !disabled[selection])
            {
                const size_t newRow = selection - windowStart;
                const int newTop = SettingsMenuFirstRowY +
                                   static_cast<int>(newRow) * (SettingsMenuRowHeight + SettingsMenuRowGap);
                drawMenuOutline(SettingsMenuRowLeft, newTop, SettingsMenuRowRight,
                                newTop + SettingsMenuRowHeight, COLOR_GREENYELLOW);
            }
        }
    }

    for (size_t i = 0; i < count; ++i)
    {
        paintedSettingsLabels[i] = labels[i];
        paintedSettingsDisabled[i] = disabled[i];
    }
    paintedSettingsPage = settingsMenuPage;
    paintedSettingsTitle = title;
    paintedSettingsCount = count;
    paintedSettingsSelection = selection;
    paintedSettingsWindowStart = windowStart;
    settingsMenuPainted = true;
}

void openSettingsMenu()
{
    if (runtimeMode != RuntimeMode::Wait || standaloneApMode || settingsMenuOpen)
    {
        return;
    }
    settingsMenuOpen = true;
    settingsMenuPage = SettingsMenuPage::Main;
    mainMenuSelection = 0;
    webAddressVisible = false;
    webAddressExpiresAtMs = 0;
    settingsMenuPainted = false;
    drawSettingsMenu(true);
}

void closeSettingsMenu(bool redrawWait)
{
    const bool wasOpen = settingsMenuOpen;
    settingsMenuOpen = false;
    settingsMenuPage = SettingsMenuPage::Closed;
    settingsMenuPainted = false;
    webAddressVisible = false;
    webAddressExpiresAtMs = 0;
    if (redrawWait && wasOpen && runtimeMode == RuntimeMode::Wait)
    {
        timer_wait_display.Reset();
        redrawWaitScreen();
    }
}

void refreshSettingsMenuFromState()
{
    if (!settingsMenuOpen)
    {
        return;
    }
    if (autoScaleYEnabled && (settingsMenuPage == SettingsMenuPage::VoltageBounds ||
                              settingsMenuPage == SettingsMenuPage::VminValues ||
                              settingsMenuPage == SettingsMenuPage::VmaxValues))
    {
        settingsMenuPage = SettingsMenuPage::Main;
        mainMenuSelection = 0;
        drawSettingsMenu(false);
        return;
    }

    if (settingsMenuPage == SettingsMenuPage::Acquisition)
    {
        const size_t count = sizeof(AllowedSamplingIntervalsMs) / sizeof(AllowedSamplingIntervalsMs[0]);
        acquisitionMenuSelection = 0;
        for (size_t i = 0; i < count; ++i)
        {
            if (AllowedSamplingIntervalsMs[i] == samplingIntervalMs)
            {
                acquisitionMenuSelection = count - 1 - i;
                break;
            }
        }
    }
    else if (settingsMenuPage == SettingsMenuPage::VminValues || settingsMenuPage == SettingsMenuPage::VmaxValues)
    {
        const bool forVmax = settingsMenuPage == SettingsMenuPage::VmaxValues;
        float choices[6];
        const size_t count = buildVoltageChoices(forVmax, choices);
        valueMenuSelection = count - 1 -
                             nearestChoiceIndex(choices, count, forVmax ? fixedYMax : fixedYMin);
    }
    drawSettingsMenu(false);
}

void moveSettingsMenuSelection(int direction)
{
    if (!settingsMenuOpen || (direction != -1 && direction != 1))
    {
        return;
    }
    String labels[10];
    bool disabled[10];
    size_t count = 0;
    String title;
    buildSettingsMenuOptions(labels, disabled, count, title);
    if (count == 0)
    {
        return;
    }

    const size_t oldSelection = currentSettingsSelection();
    size_t nextSelection = oldSelection;
    const bool numericChoices = settingsMenuPage == SettingsMenuPage::Acquisition ||
                                settingsMenuPage == SettingsMenuPage::VminValues ||
                                settingsMenuPage == SettingsMenuPage::VmaxValues;
    for (size_t attempt = 0; attempt < count; ++attempt)
    {
        if (numericChoices)
        {
            if (direction < 0)
            {
                if (nextSelection == 0)
                {
                    break;
                }
                --nextSelection;
            }
            else
            {
                if (nextSelection + 1 >= count)
                {
                    break;
                }
                ++nextSelection;
            }
        }
        else
        {
            nextSelection = direction < 0
                                ? (nextSelection + count - 1) % count
                                : (nextSelection + 1) % count;
        }
        if (!disabled[nextSelection])
        {
            break;
        }
    }
    if (nextSelection == oldSelection)
    {
        return;
    }
    setCurrentSettingsSelection(nextSelection);
    drawSettingsMenu(false);
}

void chooseSettingsMenuOption()
{
    if (!settingsMenuOpen)
    {
        return;
    }

    String labels[10];
    bool disabled[10];
    size_t count = 0;
    String title;
    buildSettingsMenuOptions(labels, disabled, count, title);
    const size_t selection = currentSettingsSelection();
    if (selection >= count || disabled[selection])
    {
        return;
    }

    switch (settingsMenuPage)
    {
    case SettingsMenuPage::Main:
        if (selection == 0)
        {
            autoScaleYEnabled = !autoScaleYEnabled;
            applyYAxisSettings();
            drawSettingsMenu(false);
        }
        else if (selection == 1)
        {
            settingsMenuPage = SettingsMenuPage::Acquisition;
            acquisitionMenuSelection = 0;
            const size_t intervalCount = sizeof(AllowedSamplingIntervalsMs) / sizeof(AllowedSamplingIntervalsMs[0]);
            for (size_t i = 0; i < intervalCount; ++i)
            {
                if (AllowedSamplingIntervalsMs[i] == samplingIntervalMs)
                {
                    acquisitionMenuSelection = intervalCount - 1 - i;
                    break;
                }
            }
            drawSettingsMenu(false);
        }
        else if (selection == 2 && !autoScaleYEnabled)
        {
            settingsMenuPage = SettingsMenuPage::VoltageBounds;
            boundsMenuSelection = 0;
            drawSettingsMenu(false);
        }
        else if (selection == 3)
        {
            clearTrace();
        }
        else if (selection == 4)
        {
            closeSettingsMenu(true);
        }
        break;

    case SettingsMenuPage::Acquisition:
        if (selection < sizeof(AllowedSamplingIntervalsMs) / sizeof(AllowedSamplingIntervalsMs[0]))
        {
            samplingIntervalMs = AllowedSamplingIntervalsMs[
                sizeof(AllowedSamplingIntervalsMs) / sizeof(AllowedSamplingIntervalsMs[0]) - 1 - selection];
            mainMenuSelection = 1;
            settingsMenuPage = SettingsMenuPage::Main;
            drawSettingsMenu(false);
        }
        else
        {
            mainMenuSelection = 1;
            settingsMenuPage = SettingsMenuPage::Main;
            drawSettingsMenu(false);
        }
        break;

    case SettingsMenuPage::VoltageBounds:
        if (selection == 0)
        {
            settingsMenuPage = SettingsMenuPage::VminValues;
            float choices[6];
            const size_t choiceCount = buildVoltageChoices(false, choices);
            valueMenuSelection = choiceCount - 1 - nearestChoiceIndex(choices, choiceCount, fixedYMin);
            drawSettingsMenu(false);
        }
        else if (selection == 1)
        {
            settingsMenuPage = SettingsMenuPage::VmaxValues;
            float choices[6];
            const size_t choiceCount = buildVoltageChoices(true, choices);
            valueMenuSelection = choiceCount - 1 - nearestChoiceIndex(choices, choiceCount, fixedYMax);
            drawSettingsMenu(false);
        }
        else
        {
            settingsMenuPage = SettingsMenuPage::Main;
            mainMenuSelection = 2;
            drawSettingsMenu(false);
        }
        break;

    case SettingsMenuPage::VminValues:
    {
        float choices[6];
        const size_t choiceCount = buildVoltageChoices(false, choices);
        if (selection < choiceCount)
        {
            fixedYMin = choices[choiceCount - 1 - selection];
            if (fixedYMin >= fixedYMax)
            {
                const size_t presetCount = sizeof(AllowedVoltagePresets) / sizeof(AllowedVoltagePresets[0]);
                for (size_t i = 0; i < presetCount; ++i)
                {
                    if (AllowedVoltagePresets[i] > fixedYMin)
                    {
                        fixedYMax = AllowedVoltagePresets[i];
                        break;
                    }
                }
            }
            applyYAxisSettings();
            settingsMenuPage = SettingsMenuPage::VoltageBounds;
            boundsMenuSelection = 0;
            drawSettingsMenu(false);
        }
        else
        {
            settingsMenuPage = SettingsMenuPage::VoltageBounds;
            boundsMenuSelection = 0;
            drawSettingsMenu(false);
        }
        break;
    }

    case SettingsMenuPage::VmaxValues:
    {
        float choices[6];
        const size_t choiceCount = buildVoltageChoices(true, choices);
        if (selection < choiceCount)
        {
            fixedYMax = choices[choiceCount - 1 - selection];
            applyYAxisSettings();
            settingsMenuPage = SettingsMenuPage::VoltageBounds;
            boundsMenuSelection = 1;
            drawSettingsMenu(false);
        }
        else
        {
            settingsMenuPage = SettingsMenuPage::VoltageBounds;
            boundsMenuSelection = 1;
            drawSettingsMenu(false);
        }
        break;
    }

    case SettingsMenuPage::Closed:
        break;
    }
}

bool startRecording()
{
    if (runtimeMode != RuntimeMode::Wait)
    {
        return false;
    }

    if (settingsMenuOpen)
    {
        closeSettingsMenu(true);
    }
    webAddressVisible = false;
    webAddressExpiresAtMs = 0;

    if (Flag_efface_record_qd_enreg)
    {
        MonAxe.NbVal1 = 0;
        indiceLecture = 0;
        applyYAxisSettings();
        refreshScope();
        Flag_efface_record_qd_enreg = false;
    }

    clearAcquisitionHistory();
    applyYAxisSettings();
    recordStartUs = static_cast<uint64_t>(esp_timer_get_time());
    captureClockValid = false;
    if (ntpClockValid)
    {
        setCaptureClockAnchor(0);
    }
    busvoltage = Sensor_ina3221.getBusVoltage(INA3221_CHANNEL_1);
    current_mA = Sensor_ina3221.getCurrentAmps(INA3221_CHANNEL_1) * 1000.0f;
    MonAxe.AddPlot1(0.0f, busvoltage);
    appendAcquisitionSample(0, busvoltage);
    if (autoScaleYEnabled)
    {
        applyYAxisSettings();
    }
    refreshScope();
    runtimeMode = RuntimeMode::Record;
    measurementBannerInitialized = false;
    drawMeasurementBanner(true);
    Serial.println("Mode RECORD");
    timer_measure.Init(samplingIntervalMs);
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
    timer_wait_display.Reset();
    measurementBannerInitialized = false;
    drawMeasurementBanner(true);
    Serial.println("Mode WAIT");
    return true;
}

bool enterCursorMode()
{
    if (runtimeMode == RuntimeMode::Record)
    {
        stopRecording();
    }
    if (runtimeMode != RuntimeMode::Wait || acquisitionTotalSamples == 0)
    {
        return false;
    }

    runtimeMode = RuntimeMode::Cursor;
    webAddressVisible = false;
    webAddressExpiresAtMs = 0;
    MonAxe.SetCoordinatePointVisible(false);
    cursorSequence = acquisitionTotalSamples - 1;
    lcdWindowFirstSequence = max(oldestSampleSequence(),
                                 acquisitionTotalSamples > NBValMAXLine
                                     ? acquisitionTotalSamples - NBValMAXLine
                                     : oldestSampleSequence());
    BoutonPlus.FlagLongPressRafale = true;
    BoutonMoins.FlagLongPressRafale = true;
    rebuildLcdWindow(lcdWindowFirstSequence);
    redrawLcdCursor();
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
    BoutonPlus.FlagLongPressRafale = false;
    BoutonMoins.FlagLongPressRafale = false;
    MonAxe.SetCoordinatePointVisible(true);
    refreshScope();
    measurementBannerInitialized = false;
    drawMeasurementBanner(true);
    Serial.println("Mode Back WAIT");
    return true;
}

bool moveLcdCursor(int delta)
{
    if (runtimeMode != RuntimeMode::Cursor || MonAxe.NbVal1 <= 0 || (delta != -1 && delta != 1))
    {
        return false;
    }

    const uint64_t oldest = oldestSampleSequence();
    const uint64_t newest = acquisitionTotalSamples - 1;
    uint64_t nextSequence = cursorSequence;
    if (delta < 0)
    {
        if (nextSequence == oldest)
        {
            return true;
        }
        --nextSequence;
    }
    else
    {
        if (nextSequence == newest)
        {
            return true;
        }
        ++nextSequence;
    }

    const uint64_t windowEnd = lcdWindowFirstSequence + static_cast<uint64_t>(MonAxe.NbVal1);
    if (nextSequence < lcdWindowFirstSequence || nextSequence >= windowEnd)
    {
        const uint64_t newWindowStart = delta < 0
                                            ? max(oldest, lcdWindowFirstSequence - 1)
                                            : lcdWindowFirstSequence + 1;
        cursorSequence = nextSequence;
        rebuildLcdWindow(newWindowStart);
        redrawLcdCursor();
        return true;
    }

    if (cursorIndex >= 0 && cursorIndex < MonAxe.NbVal1)
    {
        MonAxe.drawCursor(cursorIndex, COLOR_BLACK);
    }
    MonAxe.drawLine1(COLOR_LIGHTBLUE);
    cursorSequence = nextSequence;
    cursorIndex = static_cast<int>(cursorSequence - lcdWindowFirstSequence);
    redrawLcdCursor();
    return true;
}

String jsonNumber(float value, unsigned int decimals)
{
    return isfinite(value) ? String(value, decimals) : String("null");
}

String jsonNumber(double value, unsigned int decimals)
{
    return isfinite(value) ? String(value, decimals) : String("null");
}

String signed64ToString(int64_t value)
{
    char buffer[24];
    snprintf(buffer, sizeof(buffer), "%lld", static_cast<long long>(value));
    return String(buffer);
}

void sendState()
{
    const String currentTraceId = traceIdToString();
    uint64_t requestedStart = 0;
    const String clientTraceId = wifiManager.server.arg("trace_id");
    if (clientTraceId == currentTraceId && wifiManager.server.hasArg("since"))
    {
        const long long afterSequence = strtoll(wifiManager.server.arg("since").c_str(), nullptr, 10);
        if (afterSequence >= 0)
        {
            requestedStart = static_cast<uint64_t>(afterSequence) + 1;
        }
    }

    const uint64_t oldest = oldestSampleSequence();
    const bool gap = requestedStart < oldest;
    uint64_t firstSequence = requestedStart < oldest ? oldest : requestedStart;
    if (firstSequence > acquisitionTotalSamples)
    {
        firstSequence = acquisitionTotalSamples;
    }
    int requestedLimit = wifiManager.server.hasArg("limit") ? wifiManager.server.arg("limit").toInt() : 250;
    requestedLimit = constrain(requestedLimit, 1, 250);
    const uint64_t sampleCount = min(static_cast<uint64_t>(requestedLimit),
                                     acquisitionTotalSamples - firstSequence);

    String json;
    json.reserve(512 + sampleCount * 80);
    json = "{\"mode\":\"" + modeName() + "\",\"voltage\":" + jsonNumber(busvoltage, 3) +
           ",\"current_mA\":" + jsonNumber(current_mA, 2) + ",\"trace_id\":\"" + currentTraceId + "\"";
    json += ",\"gap\":" + String(gap ? "true" : "false");
    json += ",\"first_sequence\":" + unsigned64ToString(firstSequence);
    json += ",\"oldest_sequence\":" + unsigned64ToString(oldest);
    json += ",\"total_samples\":" + unsigned64ToString(acquisitionTotalSamples);
    json += ",\"y_min\":" + jsonNumber(MonAxe.GetY1Min(), 2);
    json += ",\"y_max\":" + jsonNumber(MonAxe.GetY1Max(), 2);
    json += ",\"fixed_y_min\":" + jsonNumber(fixedYMin, 1);
    json += ",\"fixed_y_max\":" + jsonNumber(fixedYMax, 1);
    json += String(",\"y_scale_mode\":\"") + (autoScaleYEnabled ? "auto" : "fixed") + "\"";
    json += ",\"sample_interval_ms\":" + String(samplingIntervalMs);
    json += ",\"max_sensor_voltage\":" + jsonNumber(ValMaxVoltmetre, 1);
    json += ",\"max_scale_voltage\":" + jsonNumber(MaxYAxisScaleVoltage, 1);
    json += String(",\"clock_valid\":") + (captureClockValid ? "true" : "false");
    json += ",\"clock_anchor_epoch_ms\":" +
            (captureClockValid ? signed64ToString(captureClockAnchorEpochMs) : String("null"));
    json += ",\"clock_anchor_elapsed_s\":" +
            (captureClockValid ? jsonNumber(static_cast<double>(captureClockAnchorElapsedUs) / 1000000.0, 6)
                                : String("null"));
    json += ",\"points\":[";
    for (uint64_t offset = 0; offset < sampleCount; ++offset)
    {
        if (offset > 0)
        {
            json += ',';
        }
        const uint64_t sequence = firstSequence + offset;
        const uint64_t slot = sequence % AcquisitionHistoryCapacity;
        const uint64_t elapsedUs = acquisitionElapsedUs[slot];
        const double timeSeconds = static_cast<double>(elapsedUs) / 1000000.0;
        const double voltage = static_cast<double>(acquisitionMillivolts[slot]) / 1000.0;
        int64_t epochMilliseconds = 0;
        json += '[';
        json += unsigned64ToString(sequence);
        json += ',';
        json += jsonNumber(timeSeconds, 2);
        json += ',';
        json += jsonNumber(voltage, 3);
        json += ',';
        json += wallTimeForElapsed(elapsedUs, epochMilliseconds) ? signed64ToString(epochMilliseconds) : String("null");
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
        if (!settingsMenuOpen)
        {
            refreshScope();
        }
        refreshSettingsMenuFromState();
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
            requestedMax > MaxYAxisScaleVoltage || requestedMin >= requestedMax)
        {
            sendCommandError(400, "il faut 0 ≤ Vmin < Vmax ≤ 33 V");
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
        if (!settingsMenuOpen)
        {
            refreshScope();
        }
        refreshSettingsMenuFromState();
        accepted = true;
    }
    else if (action == "set_sampling_interval")
    {
        if (runtimeMode != RuntimeMode::Wait)
        {
            sendCommandError(409, "fréquence réglable en attente uniquement");
            return;
        }
        const uint32_t requestedInterval = static_cast<uint32_t>(strtoul(wifiManager.server.arg("ms").c_str(), nullptr, 10));
        if (!isAllowedSamplingInterval(requestedInterval))
        {
            sendCommandError(400, "période d’échantillonnage invalide");
            return;
        }
        samplingIntervalMs = requestedInterval;
        refreshSettingsMenuFromState();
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

bool waitForStoredWifi(uint32_t timeoutMs)
{
    const uint32_t startMs = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startMs < timeoutMs)
    {
        delay(100);
    }
    return WiFi.status() == WL_CONNECTED;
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
    webServerAvailable = true;
    const String address = standaloneApMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
    Serial.printf("Web scope ready: http://%s/\n", address.c_str());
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

bool initOTA()
{
    drawWifiStatus("WiFi: lecture configuration");
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);
    wifiManager.Init(0);

    drawWifiStatus("WiFi: connexion (10 s max)");
    if (!waitForStoredWifi(10000))
    {
        Serial.println("Wi-Fi unavailable after 10 seconds; continuing offline until next reboot");
        WiFi.setAutoReconnect(false);
        WiFi.disconnect(true, false);
        WiFi.mode(WIFI_OFF);
        drawWifiStatus("WiFi absent; mode autonome");
        networkAvailable = false;
        otaAvailable = false;
        ntpClockValid = false;
        delay(800);
        return false;
    }

    networkAvailable = true;
    otaAvailable = true;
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

    drawWifiStatus("Heure: synchronisation NTP");
    networkClock.Init();
    ntpClockValid = networkClock.GetCurrentTime(20);
    if (ntpClockValid)
    {
        drawWifiStatus("Heure synchronisee");
        Serial.println("NTP time synchronized");
    }
    else
    {
        drawWifiStatus("NTP absent; heure relative");
        Serial.println("NTP synchronization timed out; continuing with elapsed time only");
    }
    delay(800);
    return true;
}

inline void handleOTA()
{
    ArduinoOTA.handle();
}

bool startStandaloneAccessPoint()
{
    networkAvailable = false;
    otaAvailable = false;
    webServerAvailable = false;
    ntpClockValid = false;
    WiFi.setAutoReconnect(false);
    WiFi.disconnect(true, false);
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(StandaloneApSsid, StandaloneApPassword))
    {
        Serial.println("Could not start Stand-alone access point; continuing offline");
        WiFi.mode(WIFI_OFF);
        return false;
    }

    standaloneApMode = true;
    Serial.printf("Stand-alone AP ready: %s at http://%s/\n",
                  StandaloneApSsid, WiFi.softAPIP().toString().c_str());
    return true;
}

void setup()
{
    pinMode(PinBoutonPlus, INPUT_PULLUP);
    pinMode(PinBoutonMoins, INPUT_PULLUP);
    pinMode(PinBoutonEnter, INPUT_PULLUP);

    Serial.begin(115200);
    delay(500);
    Serial.println("--- GUP SYSTEM READY ---");
    activeTraceId = (static_cast<uint64_t>(esp_random()) << 32) | esp_random();

    //--- init LCD ---

    mylcd.begin();
    mylcd.setOrientation(3);
    mylcd.setFont(Terminal6x8); // height 8
    mylcd.fillRectangle(0, 0, HautScreen, LargScreen, COLOR_BLACK);
    mylcd.println("LCD OK");

    MonAxe.DefineY1MinMax(0, ValMaxVoltmetre);
    MonAxe.FlagautoScaleY = 0;
    MonAxe.FlagLinetype1 = 1;

    led_record.Stop();

    // parametres de frequences
    // entre deux mesures
    timer_measure.Init(200);
    // entre deux affichages
    timer_display.Init(1000);
    timer_wait_display.Init(500);

    // Aucun chemin réseau n'est démarré avant que l'utilisateur valide un choix.
    const BootMode bootMode = chooseBootMode();
    MonAxe.InitAxes();
    applyYAxisSettings();

    bool shouldStartWebServer = false;
    if (bootMode == BootMode::Wifi)
    {
        networkAvailable = initOTA();
        shouldStartWebServer = networkAvailable;
    }
    else if (bootMode == BootMode::StandaloneAccessPoint)
    {
        shouldStartWebServer = startStandaloneAccessPoint();
    }
    else if (bootMode == BootMode::StandaloneOffline)
    {
        networkAvailable = false;
        otaAvailable = false;
        webServerAvailable = false;
        ntpClockValid = false;
        WiFi.disconnect(true, false);
        WiFi.mode(WIFI_OFF);
    }
    else // Setup wifi : ouvre le portail sans essayer les identifiants mémorisés.
    {
        drawWifiConfigScreen();
        wifiManager.InitForConfig(0);
        wifiManager.setupWiFi(); // Le portail redémarre l'ESP32 après sauvegarde.
        while (true)
        {
            delay(10);
        }
    }

    // Configuration INA3221; le serveur web ne dépend pas du moniteur série.
    mylcd.println("Initialisation INA3221...");

    // Initialisation du capteur sur le canal 1 (adresse I2C par défaut 0x40).
    Wire.begin();
    if (!Sensor_ina3221.begin(INA3221_I2C_ADDRESS, &Wire))
    {
        mylcd.println("Erreur: INA3221 introuvable");
        while (1)
        {
            if (otaAvailable)
            {
                handleOTA();
            }
            if (webServerAvailable)
            {
                wifiManager.server.handleClient();
            }
            delay(10);
        }
    }
    // Le courant dépend de la résistance shunt réellement montée sur le canal 1.
    Sensor_ina3221.setShuntResistance(INA3221_CHANNEL_1, INA3221_CHANNEL_1_SHUNT_OHMS);

    Serial.println("Mode WAIT");
    timer_wait_display.Reset();
    if (shouldStartWebServer)
    {
        startWebServer();
    }
    if (standaloneApMode)
    {
        // En mode AP, l'écran TFT reste dédié aux informations de connexion ;
        // les mesures et commandes sont accessibles depuis WebScope.
        drawStandaloneAccessScreen();
    }
    else
    {
        drawMeasurementBanner(true);
    }
}

void loop()
{
    if (otaAvailable)
    {
        handleOTA();
    }
    if (webServerAvailable)
    {
        wifiManager.server.handleClient();
    }
    updateClockSynchronization();

    BoutonPlus.Surveille();
    BoutonMoins.Surveille();
    BoutonEnter.Surveille();

    if (!standaloneApMode && BoutonEnter.EventBouton())
    {
        if (settingsMenuOpen)
        {
            chooseSettingsMenuOption();
        }
        else if (BoutonEnter.LongPress)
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
            exitCursorMode();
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

    if (!standaloneApMode && BoutonPlus.EventBouton())
    {
        if (settingsMenuOpen)
        {
            moveSettingsMenuSelection(-1);
        }
        else if (runtimeMode == RuntimeMode::Cursor)
        {
            moveLcdCursor(1);
        }
        else if (runtimeMode == RuntimeMode::Wait && !BoutonPlus.LongPress)
        {
            openSettingsMenu();
        }
    }

    if (!standaloneApMode && BoutonMoins.EventBouton())
    {
        if (settingsMenuOpen)
        {
            moveSettingsMenuSelection(1);
        }
        else if (runtimeMode == RuntimeMode::Cursor)
        {
            moveLcdCursor(-1);
        }
        else if (runtimeMode == RuntimeMode::Wait && !BoutonMoins.LongPress && networkAvailable)
        {
            webAddressVisible = true;
            webAddressExpiresAtMs = millis() + 5000UL;
            drawWebAccessInfo();
        }
    }

    const bool webAddressExpired = webAddressVisible &&
                                   (runtimeMode != RuntimeMode::Wait || settingsMenuOpen ||
                                    !networkAvailable ||
                                    static_cast<int32_t>(millis() - webAddressExpiresAtMs) >= 0);
    if (webAddressExpired)
    {
        webAddressVisible = false;
        webAddressExpiresAtMs = 0;
        timer_wait_display.Reset();
        measurementBannerInitialized = false;
        if (runtimeMode == RuntimeMode::Wait && !settingsMenuOpen)
        {
            drawMeasurementBanner(true);
        }
    }

    if (runtimeMode == RuntimeMode::Record)
    {
        if (timer_measure.Check() && (standaloneApMode || !BoutonEnter.PositionBouton))
        {
            timer_measure.Reset();
            indiceLecture++;
            const uint64_t elapsedUs = static_cast<uint64_t>(esp_timer_get_time()) - recordStartUs;
            const double currentTime = static_cast<double>(elapsedUs) / 1000000.0;
            busvoltage = Sensor_ina3221.getBusVoltage(INA3221_CHANNEL_1);
            current_mA = Sensor_ina3221.getCurrentAmps(INA3221_CHANNEL_1) * 1000.0f;
            appendAcquisitionSample(elapsedUs, busvoltage);
            MonAxe.AddPlot1(static_cast<float>(currentTime), busvoltage);
            if (autoScaleYEnabled)
            {
                applyYAxisSettings();
            }
            drawMeasurementBanner();

            if (MonAxe.NbVal1 > 1)
            {
                const float previousTime = float(MonAxe.Line1[MonAxe.NbVal1 - 2][0]) * pow(10.0f, MonAxe.ExposantX);
                Serial.printf("time %.2f | last time %.2f | delta time %.2f | Value %.2f\n",
                              static_cast<double>(currentTime), previousTime,
                              static_cast<double>(currentTime) - previousTime, busvoltage);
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
        busvoltage = Sensor_ina3221.getBusVoltage(INA3221_CHANNEL_1);
        current_mA = Sensor_ina3221.getCurrentAmps(INA3221_CHANNEL_1) * 1000.0f;
    }

    if (runtimeMode == RuntimeMode::Wait && !webAddressVisible && !settingsMenuOpen && timer_wait_display.Check())
    {
        timer_wait_display.Reset();
        drawMeasurementBanner();
    }

    led_record.Update();
}
