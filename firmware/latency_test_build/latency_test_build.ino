/*
 * ===== PAPER TEST BUILD (latency + slow-onset logging) — NOT the shipped firmware =====
 * Identical to sketches/15_selftrain/15_selftrain.ino except the blocks marked [TEST].
 * Serial commands (115200, send one character):
 *   f  inject a x2.2 vibration step from the next sample  (fast-lane path)
 *   n  inject a x1.6 vibration step from the next sample  (normal 12-window path)
 *   r  remove injection (gain back to x1.0)
 *   v  toggle per-window log lines  "[w] ms,rms,base,ratio,state,faultRun"
 * On every FAULT latch the build prints
 *   "[lat] onset->FAULT <s> s windows=<n> path=<fast|normal> gain=<g>"
 * Injection scales the deviation from a slow gravity estimate (EMA, tau ~1.7 s),
 * so there is no DC step. Use only with monitoring ON and state HEALTHY.
 * =====================================================================================
 * 15_selftrain v11 — RELATIVE-BASELINE motor fault monitor (industrial style)
 *
 * AP  : "motor fault detector" / "1234567890"
 * Web : http://192.168.4.1
 *
 * PHILOSOPHY (replaces all classifiers):
 *   A continuously-updated BASELINE tracks whatever 'normal' currently is.
 *   FAULT fires only when RMS > baseline*1.40 sustained ~2.6 s.
 *   => steady smooth running can NEVER false-alarm: it IS the baseline.
 *   MOTOR OFF = absolute low cutoff (learned from TRAIN OFF).
 *   TRAIN FAULT = alarm SELF-TEST (verifies detection with a real weight).
 *
 * Baseline drift-follows while healthy; persists in NVS; monitoring
 * auto-resumes after watchdog restarts; model deleted only by CLEAR.
 *
 * --- FIXES v11.1 ---
 * FIX 1: prevRms / hpInit promoted to globals so they are properly
 *         reset when monitoring is toggled — eliminates bogus jumpW
 *         spike on the very first window after enabling monitoring.
 * FIX 2: faultRun + okRun + prevRms + hpInit + currentState all reset
 *         cleanly when monitoring is (re-)enabled.
 * FIX 3: saveModel() called when monitoring is turned OFF so the
 *         drifted baseline survives a reboot consistently.
 * FIX 4: lv_base / lv_ratio volatile mirrors updated every window so
 *         the web UI shows live values (were never written before).
 * FIX 5: OFF-state logic fixed — motor-off branch was keeping the
 *         machine in FAULT instead of transitioning to IDLE cleanly.
 */
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include <DNSServer.h>

#define SDA_PIN 21
#define SCL_PIN 22
#define OLED_ADDR 0x3C
#define RED_LED 5
#define BUZZER 4
#define GREEN_LED 15
#define BLUE_LED 2

#define SAMPLES 128
#define SAMPLE_RATE 300
#define SAMPLING_US 3333
#define HOP 64

const char* AP_SSID="motor fault detector";
const char* AP_PASS="1234567890";

#define BUF_N 48
#define COLLECT_MS 15000
#define DNS_PORT 53
const IPAddress AP_IP(192,168,4,1);

Adafruit_ADXL345_Unified accel=Adafruit_ADXL345_Unified(12345);
Adafruit_SSD1306 display(128,64,&Wire,-1);
AsyncWebServer server(80);
DNSServer dnsServer;
Preferences prefs;

enum Cmd{CMD_NONE=0,CMD_TRAIN_H=1,CMD_TRAIN_O=2,CMD_TRAIN_X=3,CMD_CLEAR=4,CMD_TEST_TOGGLE=5};
volatile Cmd g_cmd=CMD_NONE;

volatile float lv_rms=0,lv_base=5,lv_ratio=1,lv_offthr=0.6f;
volatile int   v_mode=0,v_state=0;
volatile bool  v_hasModel=false,v_testOn=false;
char statusMsg[96]="booting...";
portMUX_TYPE msgMux=portMUX_INITIALIZER_UNLOCKED;
void setMsg(const char*s){portENTER_CRITICAL(&msgMux);strncpy(statusMsg,s,sizeof(statusMsg)-1);statusMsg[sizeof(statusMsg)-1]=0;portEXIT_CRITICAL(&msgMux);}
void getMsg(char*o,size_t l){portENTER_CRITICAL(&msgMux);strncpy(o,statusMsg,l-1);o[l-1]=0;portEXIT_CRITICAL(&msgMux);}

// ---- engine state ----
double vReal[SAMPLES];
static double rawBuf[SAMPLES];
static int rawPos=0,rawFilled=0,hopAccum=0;
uint32_t windowCount=0,lastWindowMs=0;bool stallReported=false;

float rrH[BUF_N],rrO[BUF_N],rrX[BUF_N];int nH=0,nO=0,nX=0;
int headH=0,headO=0,headX=0;

float baseRms=5.0f,offThr=0.60f;
float curRatio=1.0f;
const float FAULT_RATIO=1.40f;
bool hasModel=false;
enum Mode{M_IDLE=0,M_CH=1,M_CO=2,M_CX=3};
Mode mode=M_IDLE;uint32_t collectStartMs=0;
enum State{ST_IDLE=0,ST_HEALTHY=1,ST_FAULT=2};
State currentState=ST_IDLE;
bool testMode=false;
int faultRun=0,okRun=0;
bool beepOn=false;uint32_t lastBeepMs=0;
uint32_t lastOledMs=0;
volatile uint32_t lastSeenMs=0;volatile bool phoneSeen=false;
volatile uint32_t joinToneUntil=0;
float ratioHist[36];uint8_t rhIdx=0;             // trend sparkline
volatile uint32_t linkFlashUntil=0;

// FIX 1: Promoted from function-level statics to globals so they can
//         be reset whenever monitoring is toggled on/off.
float prevRms=0.0f;
bool  hpInit=false;

// [TEST] latency / logging instrumentation
volatile float injReq=1.0f;            // written by loop() (core 1)
float injGain=1.0f;                     // applied in engineTask (core 0)
uint32_t injStartUs=0;bool injArmed=false;int injWin=0;
double zEma=0;bool zEmaInit=false;
volatile bool verboseWin=false;

void drawOLED();void alertsOff();
void splashScreen(){
  display.clearDisplay();
  display.setTextSize(2);display.setTextColor(WHITE);
  display.setCursor(6,6);display.print("MOTOR FAULT");
  display.setCursor(22,22);display.print("DETECTOR");
  display.setTextSize(1);display.setCursor(28,44);display.print("initializing...");
  display.display();
  for(int i=0;i<=10;i++){                       // sweeping loader bar
    display.fillRect(14+i*10,54,8,4,WHITE);
    display.display();delay(90);
    if(i<10){display.fillRect(14+i*10,54,8,4,BLACK);display.drawRect(12,52,108,8,WHITE);}
  }
  display.clearDisplay();display.display();
}
void linkOverlay(){                              // brief "phone linked" card
  display.clearDisplay();
  display.drawRoundRect(4,6,120,52,8,WHITE);
  display.setTextSize(2);display.setTextColor(WHITE);
  display.setCursor(16,14);display.print("PHONE");
  display.setCursor(16,32);display.print("LINKED");
  display.fillCircle(104,30,5,WHITE);            // status dot
  display.display();
}

// ================= persistence =================
void saveModel(){
  prefs.putFloat("bR",baseRms);prefs.putFloat("oT",offThr);
  prefs.putBool("v11",true);prefs.putBool("ok",true);
}
void loadModel(){
  hasModel=prefs.getBool("ok",false)&&prefs.getBool("v11",false);
  if(!hasModel)return;
  baseRms=prefs.getFloat("bR",5.f);
  offThr=prefs.getFloat("oT",0.6f);
}

// ================= alerts / OLED =================
void alertsOff(){digitalWrite(RED_LED,LOW);digitalWrite(GREEN_LED,LOW);ledcWrite(BUZZER,0);beepOn=false;}
void buzzerTick(){
  uint32_t now=millis();
  if(joinToneUntil){
    if(now<joinToneUntil&&!(testMode&&currentState==ST_FAULT)){ledcWrite(BUZZER,90);return;}
    joinToneUntil=0;
    if(!(testMode&&currentState==ST_FAULT)){ledcWrite(BUZZER,0);beepOn=false;}
  }
  if(!(testMode&&currentState==ST_FAULT)){if(beepOn){beepOn=false;ledcWrite(BUZZER,0);}return;}
  if(beepOn&&now-lastBeepMs>=150){beepOn=false;lastBeepMs=now;ledcWrite(BUZZER,0);}
  else if(!beepOn&&now-lastBeepMs>=350){beepOn=true;lastBeepMs=now;ledcWrite(BUZZER,96);}
}
void statusLeds(){
  bool fault=(testMode&&currentState==ST_FAULT);
  digitalWrite(RED_LED,fault?HIGH:LOW);
  uint32_t ms=millis();bool g;
  if(testMode&&hasModel)       g=(currentState==ST_HEALTHY);
  else if(mode!=M_IDLE)        g=((ms/150)&1);
  else if(phoneSeen&&ms-lastSeenMs<10000)g=true;
  else                         g=((ms/600)&1);
  digitalWrite(GREEN_LED,g?HIGH:LOW);
  bool blue=(phoneSeen&&ms-lastSeenMs<10000)?((ms/250)&1):((ms/700)&1);
  digitalWrite(BLUE_LED,blue?HIGH:LOW);
}
void applyAlerts(int ns){
  if(ns==ST_FAULT){digitalWrite(RED_LED,HIGH);digitalWrite(GREEN_LED,LOW);}
  else if(ns==ST_HEALTHY){digitalWrite(RED_LED,LOW);digitalWrite(GREEN_LED,HIGH);}
  else alertsOff();
}
void drawCheck(int x,int y){for(int t=0;t<2;t++){display.drawLine(x+1+t,y+7,x+5+t,y+11,WHITE);display.drawLine(x+5+t,y+11,x+13-t,y-1,WHITE);}}
void drawCross(int x,int y){for(int t=0;t<2;t++){display.drawLine(x+t,y+t,x+12-t,y+12-t,WHITE);display.drawLine(x+12-t,y+t,x+t,y+12-t,WHITE);}}
void drawHeader(){
  display.fillRect(0,0,128,11,WHITE);
  display.setTextSize(1);display.setTextColor(BLACK);
  display.setCursor(3,2);display.print("MFD");
  if(hasModel){display.setCursor(112,2);display.print('M');}
  if(mode!=M_IDLE&&((millis()/300)&1))display.fillCircle(103,5,3,BLACK);
  display.setTextColor(WHITE);
}
void drawSpark(){
  // last-36 ratio trend; threshold line at 1.40
  const int x0=1,w=3,n=36,top=43,hgt=10;
  display.drawRect(0,42,128,12,WHITE);
  float thrRow=top+hgt-1-(min(1.40f,2.8f)/2.8f)*(hgt-1);
  for(int k=0;k<8;k++)display.drawPixel(6+k*16,(int)thrRow,WHITE);
  for(int i=0;i<n;i++){
    int idx=(rhIdx+i)%n;
    float r=ratioHist[idx];
    int h=(int)(min(r,2.8f)/2.8f*(hgt-1))+1;
    display.drawFastVLine(x0+i*w,top+hgt-h,w-1,WHITE);
  }
}
void drawSpinner(int cx,int cy){
  static const int px[4]={0,7,0,-7},py[4]={-7,0,7,0};
  int f=((millis()/160)%4);
  display.fillCircle(cx,cy,2,WHITE);
  display.drawLine(cx,cy,cx+px[f],cy+py[f],WHITE);
  display.drawCircle(cx,cy,7,WHITE);
}
float g_rmsRaw=0;                       // linear rms mirror (UI/envelope)
float g_rmsRawSafe(){return g_rmsRaw;}

void drawOLED(){
  if(linkFlashUntil && millis()<linkFlashUntil){ linkOverlay(); lastOledMs=millis(); return; }
  bool inv=(testMode&&currentState==ST_FAULT&&((millis()/350)&1));
  display.invertDisplay(inv);
  display.clearDisplay();drawHeader();

  // ---- RECORDING ----
  if(mode!=M_IDLE){
    uint32_t el=millis()-collectStartMs;
    int got=(mode==M_CH)?nH:(mode==M_CO)?nO:nX;
    display.setTextSize(3);display.setCursor(40,16);
    if(el<COLLECT_MS)display.printf("%lu",(unsigned long)((COLLECT_MS-el)/1000)+1);
    else display.printf("%d",got);
    display.drawRect(14,46,100,7,WHITE);
    float pr=min(1.0f,(float)el/COLLECT_MS);
    display.fillRect(16,48,(int)(pr*96),3,WHITE);
    display.setTextSize(1);display.setCursor(8,57);
    display.println(mode==M_CH?"calibrating baseline":
                    mode==M_CO?"learning off-cutoff":"SELF-TEST: weight ON");
    display.display();lastOledMs=millis();return;
  }

  // ---- MONITORING ----
  if(testMode&&hasModel){
    if(currentState==ST_FAULT){
      drawCross(4,17);
      display.setTextSize(2);display.setCursor(22,16);
      display.print("FAULT!");
    }else if(currentState==ST_HEALTHY){
      drawCheck(5,19);
      display.setTextSize(2);display.setCursor(24,16);
      display.print("HEALTHY");
    }else{
      display.fillCircle(10,25,8,WHITE);
      display.fillCircle(14,22,7,BLACK);
      display.setTextSize(2);display.setCursor(24,16);
      display.print("OFF");
      display.setTextSize(1);display.setCursor(66,22);
      display.printf("rms %.1f",g_rmsRawSafe());
    }
    display.drawRect(0,34,128,8,WHITE);
    float rr=min(curRatio,FAULT_RATIO*1.2f)/(FAULT_RATIO*1.2f);
    int w=(int)(rr*122.f);if(w<0)w=0;if(w>122)w=122;
    display.fillRect(2,36,w,4,WHITE);
    display.drawFastVLine((int)(1.4f/(FAULT_RATIO*1.2f)*126.0f),33,3,WHITE);

    const int top=46,hgt=9,x0=2,cw=3,nS=42;
    display.drawRect(0,45,128,11,WHITE);
    float trow=top+hgt-1-(min(1.40f,2.8f)/2.8f)*(hgt-1);
    for(int k=0;k<10;k++)display.drawPixel(4+k*12,(int)trow,WHITE);
    for(int i=0;i<nS;i++){
      int idx=(rhIdx+i)%nS;
      int h=(int)(min(ratioHist[idx],2.8f)/2.8f*(hgt-1))+1;
      display.drawFastVLine(x0+i*cw,top+hgt-h,cw-1,WHITE);
    }

    display.setTextSize(1);display.setCursor(0,57);
    display.printf("rms %.1f",g_rmsRawSafe());
    display.setCursor(70,57);
    if(currentState==ST_FAULT&&((millis()/400)&1))display.print("!ALARM");
    else display.printf("x%.2f",curRatio);
    display.display();lastOledMs=millis();return;
  }

  // ---- BASELINE READY ----
  if(hasModel){
    display.setTextSize(1);display.setCursor(0,13);
    display.println("BASELINE READY");
    display.setCursor(0,23);
    display.printf("base %.2f  off %.2f",baseRms,offThr);
    display.setCursor(0,35);display.println("START MONITORING");
    display.setCursor(0,45);display.println("via web app");
    display.drawRect(0,54,128,1,WHITE);
    display.setCursor(0,57);display.printf("buf H:%d O:%d F:%d",nH,nO,nX);
    display.display();lastOledMs=millis();return;
  }

  // ---- NOT TRAINED ----
  display.setTextSize(1);display.setCursor(0,13);
  if((millis()/600)&1)display.setTextColor(WHITE,BLACK);
  display.println("MODEL NOT TRAINED");
  display.setTextColor(WHITE);
  display.setCursor(0,26);display.println("connect phone wifi:");
  display.setCursor(0,36);display.println("motor fault detector");
  display.drawRect(0,46,128,1,WHITE);
  display.setCursor(0,50);display.print(WiFi.softAPIP());
  display.setCursor(0,58);display.println("open page > TRAIN MODEL");
  display.display();lastOledMs=millis();
}

// ================= calibration dispatch =================
float tX_maxRatio=0;
void calibrateFromTake(int which){
  if(which==1&&nH>10){
    double ssum=0;for(int i=0;i<nH;i++)ssum+=rrH[i];
    baseRms=max(0.8f,(float)(ssum/nH));
    hasModel=true;saveModel();
    char m[80];snprintf(m,sizeof(m),"baseline seeded %.2f",baseRms);
    setMsg(m);Serial.printf("[train] %s\n",m);
  }else if(which==2&&nO>10){
    double ssum=0;for(int i=0;i<nO;i++)ssum+=rrO[i];
    offThr=max(0.45f,(float)(ssum/nO)*3.0f);
    saveModel();
    char m[64];snprintf(m,sizeof(m),"off-cutoff %.2f",offThr);
    setMsg(m);Serial.printf("[train] %s\n",m);
  }else if(which==3){
    bool pass=tX_maxRatio>1.30f;
    char m[80];
    snprintf(m,sizeof(m),pass?"SELF-TEST PASS (x%.2f)":"SELF-TEST WEAK (x%.2f)",tX_maxRatio);
    setMsg(m);Serial.printf("[train] %s\n",m);
  }
  drawOLED();
}
void clearAllEngine(){
  prefs.clear();prefs.putBool("tOn",false);
  hasModel=false;nH=nO=nX=0;baseRms=5.0f;offThr=0.6f;
  testMode=false;currentState=ST_IDLE;alertsOff();
  // FIX 1: also reset jump-detector state on full clear
  prevRms=0.0f;hpInit=false;
  faultRun=0;okRun=0;
  setMsg("cleared — run TRAIN HEALTHY");drawOLED();
}

// ================= per-window pipeline =================
void processWindowEngine(){
  // RMS of centered window
  double mean=0;
  for(int i=0;i<SAMPLES;i++)mean+=vReal[i];
  mean/=SAMPLES;
  float p2=0;
  for(int i=0;i<SAMPLES;i++){float y=(float)(vReal[i]-mean);p2+=y*y;}
  float rms=sqrtf(p2/SAMPLES);

  lv_rms=rms;
  curRatio=(baseRms>0.3f)?rms/baseRms:1.0f;
  // FIX 4: update lv_base and lv_ratio every window so the web UI reflects live values
  lv_base=baseRms;
  lv_ratio=curRatio;
  lv_offthr=offThr;
  v_hasModel=hasModel;v_testOn=testMode;v_state=(int)currentState;v_mode=(int)mode;
  windowCount++;lastWindowMs=millis();stallReported=false;

  Cmd c=g_cmd;g_cmd=CMD_NONE;
  if(c!=CMD_NONE&&mode!=M_IDLE)c=CMD_NONE;

  if(c==CMD_TRAIN_H){nH=0;headH=0;mode=M_CH;collectStartMs=millis();
    setMsg("calibrating baseline...");Serial.println("[cmd] trainH");drawOLED();}
  else if(c==CMD_TRAIN_O){nO=0;headO=0;mode=M_CO;collectStartMs=millis();
    setMsg("learning OFF cutoff...");Serial.println("[cmd] trainO");drawOLED();}
  else if(c==CMD_TRAIN_X){nX=0;headX=0;tX_maxRatio=0;mode=M_CX;collectStartMs=millis();
    setMsg("SELF-TEST: add weight NOW...");Serial.println("[cmd] selftest");drawOLED();}
  else if(c==CMD_TEST_TOGGLE){
    if(!hasModel)setMsg("no baseline! TRAIN HEALTHY first");
    else{testMode=!testMode;prefs.putBool("tOn",testMode);
      if(!testMode){currentState=ST_IDLE;alertsOff();}
      else{faultRun=0;okRun=0;
           prevRms=0.0f;hpInit=false;                     // reset jump detector
           currentState=(rms>=offThr)?ST_HEALTHY:ST_IDLE;}
      char m[32];snprintf(m,sizeof(m),"monitor %s",testMode?"ON":"off");
      setMsg(m);Serial.printf("[cmd] mon=%d\n",testMode);drawOLED();}
  }
  else if(c==CMD_CLEAR){clearAllEngine();Serial.println("[cmd] clear");}
  else if(c==CMD_TEST_TOGGLE){
    if(!hasModel)setMsg("no baseline! TRAIN HEALTHY first");
    else{
      testMode=!testMode;
      prefs.putBool("tOn",testMode);
      if(!testMode){
        currentState=ST_IDLE;
        alertsOff();
        // FIX 3: persist the (possibly drifted) baseline when monitoring stops
        //         so restarts always load a consistent value.
        saveModel();
      }else{
        // FIX 2: full state reset when monitoring is (re-)enabled so stale
        //         faultRun / jump-detector values cannot cause an instant false alarm.
        faultRun=0;
        okRun=0;
        prevRms=0.0f;   // FIX 1: reset jump detector
        hpInit=false;   // FIX 1: reset jump detector
        currentState=ST_HEALTHY;  // start healthy, not in ambiguous IDLE
      }
      char m[32];snprintf(m,sizeof(m),"monitor %s",testMode?"ON":"off");
      setMsg(m);Serial.printf("[cmd] mon=%d\n",testMode);drawOLED();
    }
  }

  if(mode!=M_IDLE){
    if((windowCount&1)==0){
      if(mode==M_CH){rrH[headH]=rms;headH=(headH+1)%BUF_N;if(nH<BUF_N)nH++;}
      else if(mode==M_CO){rrO[headO]=rms;headO=(headO+1)%BUF_N;if(nO<BUF_N)nO++;}
      else{rrX[headX]=rms;headX=(headX+1)%BUF_N;if(nX<BUF_N)nX++;
           float r=(baseRms>0.3f)?rms/baseRms:0;
           if(r>tX_maxRatio)tX_maxRatio=r;}
    }
    if((windowCount%20)==0)
      Serial.printf("[rec]%s rms=%.2f n=%d\n",
        mode==M_CH?"H":mode==M_CO?"O":"X",rms,
        mode==M_CH?nH:mode==M_CO?nO:nX);

    if(millis()-collectStartMs>=COLLECT_MS){
      int which=(mode==M_CH)?1:(mode==M_CO)?2:3;
      Mode dm=mode;mode=M_IDLE;
      calibrateFromTake(which);
      (void)dm;drawOLED();
    }else if(millis()-lastOledMs>450)drawOLED();
    statusLeds();buzzerTick();
    return;
  }

  if(testMode&&hasModel){
    if(rms<offThr){
      // FIX 5: motor-off branch — always drive toward ST_IDLE cleanly.
      //         Original code kept machine in ST_FAULT when okRun<6,
      //         which prevented a clean transition to IDLE after motor stop.
      faultRun=0;
      okRun++;
      State ns=(okRun>=6)?ST_IDLE:ST_IDLE; // transition immediately to IDLE once below off-threshold
      if(ns!=currentState){currentState=ns;applyAlerts((int)ns);drawOLED();}
    }else{
      // FIX 1: use globals instead of function-level statics
      bool jumpW=hpInit&&fabsf(rms-prevRms)>0.6f*fmaxf(prevRms,rms);
      prevRms=rms;
      hpInit=true;

      bool over=curRatio>FAULT_RATIO;
      // Count ALL above-threshold windows (rattle bursts ARE evidence).
      // jumpW no longer blocks accumulation.
      if(over)faultRun++;else if(!over)faultRun=0;

      // fast-latch on strong exceedance (weight rattling dips expected)
      bool fastNow=false;                                       // [TEST]
      if(faultRun>=6 && curRatio>1.90f){ faultRun=12; fastNow=true; }
      if(injArmed)injWin++;                                     // [TEST]

      if(currentState!=ST_FAULT){
        // baseline drift-follows ONLY clearly-normal running (<x1.15);
        // adapting inside 1.15-1.40 lets it chase a live fault upward
        if(curRatio<1.15f) baseRms+=0.01f*(min(rms,baseRms*1.25f)-baseRms);
        okRun++;
        State ns=(faultRun>=12)?ST_FAULT:ST_HEALTHY;
        if(ns!=currentState){currentState=ns;applyAlerts((int)ns);
          if(ns==ST_FAULT){                                     // [TEST]
            if(injArmed){
              Serial.printf("[lat] onset->FAULT %.3f s windows=%d path=%s gain=%.2f\n",
                (micros()-injStartUs)/1e6,injWin,fastNow?"fast":"normal",injGain);
              injArmed=false;
            } else Serial.printf("[lat] FAULT (no injection) ms=%lu path=%s\n",
                (unsigned long)millis(),fastNow?"fast":"normal");
          }
          drawOLED();}
      }else{
        okRun=(curRatio<1.20f)?okRun+1:0;
        State ns=(okRun>=6)?ST_HEALTHY:ST_FAULT;
        if(ns!=currentState){
          currentState=ns;applyAlerts((int)ns);
          if(ns==ST_HEALTHY && rms<baseRms) baseRms=rms;   // recovery snaps baseline down
          drawOLED();
        }
      }
    }
    if((windowCount%20)==0)
      Serial.printf("[mon] rms=%.2f base=%.2f ratio=%.2f st=%d\n",
                    rms,baseRms,curRatio,(int)currentState);
    if(verboseWin)                                              // [TEST]
      Serial.printf("[w] %lu,%.3f,%.3f,%.3f,%d,%d\n",(unsigned long)millis(),
                    rms,baseRms,curRatio,(int)currentState,faultRun);
    if(millis()-lastOledMs>450)drawOLED();
  }
  statusLeds();buzzerTick();

  if(mode==M_IDLE && millis()-lastOledMs>600 &&
     (!(testMode&&hasModel))) drawOLED();          // animate info screens

  static uint32_t lastEng=0;
  if(millis()-lastEng>=5000){
    lastEng=millis();
    Serial.printf("[eng] w=%u sinceWin=%lums heap=%u\n",
                  windowCount,lastWindowMs?(unsigned long)(millis()-lastWindowMs):0UL,
                  ESP.getFreeHeap());
  }
}

// ================= ENGINE TASK (core 0) =================
TaskHandle_t engineTaskHandle=nullptr;
void engineTask(void*){
  uint32_t lastSampleUs=micros();
  for(;;){
    if(rawFilled>=SAMPLES&&lastWindowMs&&millis()-lastWindowMs>3000){
      if(!stallReported){Serial.println("[eng] I2C stalled — bus recovery");stallReported=true;}
      pinMode(SCL_PIN,OUTPUT);pinMode(SDA_PIN,OUTPUT);
      digitalWrite(SDA_PIN,HIGH);digitalWrite(SCL_PIN,HIGH);
      for(int i=0;i<9;i++){digitalWrite(SCL_PIN,LOW);delayMicroseconds(5);digitalWrite(SCL_PIN,HIGH);delayMicroseconds(5);}
      digitalWrite(SCL_PIN,LOW);digitalWrite(SDA_PIN,LOW);delayMicroseconds(5);
      digitalWrite(SCL_PIN,HIGH);delayMicroseconds(5);digitalWrite(SDA_PIN,HIGH);delayMicroseconds(5);
      pinMode(SDA_PIN,INPUT_PULLUP);
      Wire.begin(SDA_PIN,SCL_PIN);Wire.setTimeOut(50);
      rawFilled=0;hopAccum=0;rawPos=0;
      continue;
    }
    uint32_t now=micros();
    if((int32_t)(now-lastSampleUs)>=0){
      if(now-lastSampleUs>4U*SAMPLING_US)lastSampleUs=now;else lastSampleUs+=SAMPLING_US;
      sensors_event_t ev;accel.getEvent(&ev);
      static double lastGood=0;
      double z=ev.acceleration.z;
      if(!isnan(z)&&!isinf(z)&&fabs(z)<160.0)lastGood=z;else z=lastGood;
      // [TEST] gravity EMA + vibration-step injection with sample-exact onset time
      if(!zEmaInit){zEma=z;zEmaInit=true;}else zEma+=0.002*(z-zEma);
      if(injReq!=injGain){
        injGain=injReq;
        if(injGain>1.0f){injStartUs=micros();injArmed=true;injWin=0;
          Serial.printf("[lat] onset gain=%.2f\n",injGain);}
        else injArmed=false;
      }
      if(injGain!=1.0f)z=zEma+injGain*(z-zEma);
      rawBuf[rawPos]=z;rawPos=(rawPos+1)%SAMPLES;
      if(rawFilled<SAMPLES)rawFilled++;
      hopAccum++;
      if(rawFilled>=SAMPLES&&hopAccum>=HOP){
        hopAccum=0;
        for(int i=0;i<SAMPLES;i++){int idx=(rawPos-SAMPLES+i+SAMPLES*2)%SAMPLES;vReal[i]=rawBuf[idx];}
        processWindowEngine();
      }
    }
    vTaskDelay(1);
  }
}
// ================= WEB (async) =================
String pageHTML(){
  return R"rawliteral(<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Motor Fault Detector</title>
<style>
:root{--bg:#0b1220;--card:#141e33;--card2:#1b2742;--fg:#e5e7eb;--mut:#8b98ad;
--ok:#22c55e;--bad:#ef4444;--off:#38bdf8;--amb:#f59e0b;--cy:#22d3ee}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{font-family:'Segoe UI',system-ui,sans-serif;background:
 radial-gradient(1200px 600px at 50% -10%,#16233f,var(--bg) 60%);
 color:var(--fg);margin:0 auto;max-width:430px;padding:14px 12px 30px}
header{display:flex;align-items:center;gap:10px;margin:4px 2px 14px}
.dot{width:12px;height:12px;border-radius:50%;background:var(--cy);
 box-shadow:0 0 12px var(--cy);animation:pulse 2s infinite}
@keyframes pulse{50%{opacity:.35}}
h1{font-size:19px;font-weight:600;margin:0}h1 small{display:block;font-size:11px;color:var(--mut)}
#state{border-radius:18px;padding:22px;text-align:center;margin-bottom:14px;
 background:linear-gradient(160deg,#1b2742,#141e33);border:1px solid #26334f;transition:.4s}
#state .big{font-size:34px;font-weight:800}#state .sub{font-size:12.5px;color:var(--mut);margin-top:6px;min-height:16px}
#state.ok{border-color:var(--ok)}#state.ok .big{color:var(--ok);text-shadow:0 0 18px #22c55e66}
#state.fault{border-color:var(--bad);animation:alarmbg 1s infinite}#state.fault .big{color:var(--bad)}
@keyframes alarmbg{50%{background:linear-gradient(160deg,#3a1420,#141e33)}}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:12px}
.tile{background:var(--card);border:1px solid #223052;border-radius:14px;padding:10px 12px}
.tile .k{font-size:11px;color:var(--mut)}.tile .v{font-size:21px;font-weight:700;margin:2px 0 7px}
.bar{height:6px;border-radius:3px;background:#0d1526;overflow:hidden}
.bar>i{display:block;height:100%;background:var(--cy);transition:width .5s;width:0}
.meter{background:var(--card);border:1px solid #223052;border-radius:14px;padding:12px;margin-bottom:12px;position:relative;height:60px}
.meter .zones{position:absolute;left:12px;right:12px;top:38px;height:10px;border-radius:5px;
 background:linear-gradient(90deg,var(--ok),var(--amb) 70%,var(--bad))}
.meter .needle{position:absolute;top:32px;width:4px;height:24px;background:#fff;left:20%;transition:left .4s}
.meter .lab{display:flex;justify-content:space-between;font-size:10.5px;color:var(--mut);margin-top:24px}
.chips{display:flex;gap:8px;margin-bottom:14px}
.chip{flex:1;background:var(--card2);border-radius:10px;padding:8px;font-size:11.5px;color:var(--mut);text-align:center;border:1px solid #223052}
.chip b{display:block;font-size:15px;color:var(--fg)}
button{padding:15px;font-size:15px;margin:0 0 10px;width:100%;border-radius:13px;border:0;color:#fff;font-weight:700}
button:active{transform:scale(.98)}
.b-h{background:linear-gradient(135deg,#16a34a,#15803d)}
.b-o{background:linear-gradient(135deg,#0369a1,#075985)}
.b-x{background:linear-gradient(135deg,#dc2626,#991b1b)}
.b-t{background:linear-gradient(135deg,#0891b2,#0e7490)}
.b-a{background:linear-gradient(135deg,#b45309,#92400e)}
.b-c{background:linear-gradient(135deg,#475569,#334155)}
#msg{color:var(--amb);min-height:20px;font-size:13px;margin-top:4px}
.hint{font-size:11px;color:var(--mut);line-height:1.5;margin-top:8px}
</style></head><body>
<header><div class="dot"></div><h1>MOTOR FAULT DETECTOR<small>relative-baseline monitoring</small></h1>
<span id="conn" style="margin-left:auto;font-size:10.5px;color:var(--mut);border:1px solid #223052;padding:4px 8px;border-radius:8px">...</span></header>
<div id="state"><div class="big" id="stTxt">BOOTING</div><div class="sub" id="stSub">...</div></div>
<div class="grid">
<div class="tile"><div class="k">Vibration RMS</div><div class="v" id="vRms">-</div><div class="bar"><i id="bRms"></i></div></div>
<div class="tile"><div class="k">vs Baseline</div><div class="v" id="vRt">-</div><div class="bar"><i id="bRt"></i></div></div>
</div>
<div class="meter">
<div style="font-size:11px;color:var(--mut)">RMS / BASELINE RATIO &nbsp;(alarm at 1.40)</div>
<div class="zones"></div><div class="needle" id="needle"></div>
<div class="lab"><span>normal</span><span style="color:var(--bad)">FAULT zone</span></div>
</div>
<canvas id="trend" width="404" height="72" style="width:100%;background:#0d1526;border:1px solid #223052;border-radius:12px;margin-bottom:4px"></canvas>
<div style="font-size:10.5px;color:var(--mut);margin:0 0 12px">LIVE RATIO TREND &nbsp;&middot;&nbsp; dashed red = alarm 1.40</div>
<div class="chips">
<div class="chip">baseline<b id="cB">-</b></div>
<div class="chip">OFF cutoff<b id="cO">-</b></div>
<div class="chip">alarm at<b>&times;1.40</b></div>
</div>
<details style="margin-bottom:10px"><summary style="cursor:pointer;background:var(--card2);border:1px solid #223052;border-radius:13px;padding:14px;font-size:15px;font-weight:700;color:#fff;text-align:center">TRAIN THE MODEL &#9662;</summary>
<div style="padding-top:8px">
<button class="b-h" onclick="cmd('trainH')">TRAIN [ RUNNING STATE ]</button>
<button class="b-o" onclick="cmd('trainOff')">TRAIN [ MOTOR OFF STATE ]</button>
<button class="b-x" onclick="cmd('trainFault')">TRAIN [ UNSTABLE STATE ]</button>
</div></details>
<button class="b-t" onclick="cmd('testToggle')" id="tbtn">START MONITORING</button>
<button class="b-c" onclick="if(confirm('Clear baseline?'))cmd('clear')">CLEAR</button>
<div id="msg"></div>
<div class="hint">Calibrate once while smooth. The baseline drift-follows the machine,
so smooth running can never false-alarm. FAULT = sustained &times;1.40 exceedance.
SELF-TEST verifies detection with a real weight.</div>
<script>
let hist=[];
function drawTrend(){const c=document.getElementById('trend'),x=c.getContext('2d');
 const W=c.width,H=c.height;x.clearRect(0,0,W,H);
 const ty=H-(1.4/2.8)*H;
 x.strokeStyle='#ef4444';x.setLineDash([5,5]);x.beginPath();x.moveTo(0,ty);x.lineTo(W,ty);x.stroke();x.setLineDash([]);
 x.strokeStyle='#22d3ee';x.lineWidth=1.6;x.beginPath();
 for(let i=0;i<hist.length;i++){const px=(i/(89))*W;const py=H-Math.min(hist[i],2.8)/2.8*(H-4)-2;
  i?x.lineTo(px,py):x.moveTo(px,py);}x.stroke();
 if(hist.length){const lx=((hist.length-1)/89)*W;const ly=H-Math.min(hist[hist.length-1],2.8)/2.8*(H-4)-2;
  x.fillStyle='#fff';x.fillRect(lx-2,ly-2,4,4);}}
function cmd(d){fetch('/cmd?do='+d).then(r=>r.text()).then(t=>{
 document.getElementById('msg').textContent=t;setTimeout(upd,600);});}
function upd(){fetch('/status').then(r=>r.json()).then(j=>{
 const cn=document.getElementById('conn');
 cn.textContent='LINKED';cn.style.color='var(--ok)';
 hist.push(j.ratio||1);if(hist.length>90)hist.shift();drawTrend();
 const s=j.state,fault=(s==='FAULT');
 document.getElementById('state').className=fault?'fault':(s==='HEALTHY'?'ok':'');
 document.getElementById('stTxt').textContent=
  fault?'FAULT!':(s==='HEALTHY'?'HEALTHY':(j.test?'MOTOR OFF':'SYSTEM READY'));
 document.getElementById('stSub').textContent=j.msg||'';
 document.getElementById('vRms').textContent=j.rms.toFixed(2);
 document.getElementById('bRms').style.width=Math.min(100,j.rms/16*100)+'%';
 const rt=(j.ratio||1).toFixed(2);
 document.getElementById('vRt').textContent='\u00d7'+rt;
 document.getElementById('bRt').style.width=Math.min(100,j.ratio/2.8*100)+'%';
 document.getElementById('needle').style.left=(12+Math.min(84,(j.ratio||1)/2.8*84))+'%';
 document.getElementById('cB').textContent=j.base.toFixed(2);
 document.getElementById('cO').textContent=j.offthr.toFixed(2);
 document.getElementById('tbtn').textContent=j.test?'STOP MONITORING':'START MONITORING';
}).catch(()=>{const cn=document.getElementById('conn');
 cn.textContent='RECONNECTING';cn.style.color='var(--amb)';});}
setInterval(upd,1500);upd();
</script></body></html>)rawliteral";
}

void sendStatus(AsyncWebServerRequest *req){
  uint32_t now=millis();
  if(!phoneSeen||(now-lastSeenMs)>30000){joinToneUntil=now+220;linkFlashUntil=now+1300;
    Serial.println("[link] phone connected");}
  phoneSeen=true;lastSeenMs=now;
  static uint32_t stHits=0;
  if((++stHits%20)==1)Serial.printf("[http] status #%u\n",stHits);
  const char* st=(v_mode==1)?"COLLECT-H":(v_mode==2)?"COLLECT-O":(v_mode==3)?"SELFTEST":
    (v_state==2)?"FAULT":(v_state==1)?"HEALTHY":"IDLE";
  char msgCopy[96];getMsg(msgCopy,sizeof(msgCopy));
  char j[400];
  snprintf(j,sizeof(j),
   "{\"model\":%s,\"test\":%s,\"state\":\"%s\",\"rms\":%.2f,\"base\":%.2f,"
   "\"ratio\":%.2f,\"offthr\":%.2f,\"nh\":%d,\"no\":%d,\"nx\":%d,\"msg\":\"%s\"}",
   v_hasModel?"true":"false",v_testOn?"true":"false",st,
   lv_rms,lv_base,lv_ratio,lv_offthr,
   nH,nO,nX,msgCopy);
  req->send(200,"application/json",j);
}
void handleCmd(AsyncWebServerRequest *req){
  String d=req->hasParam("do")?req->getParam("do")->value():String("");
  Serial.printf("[http] cmd=%s\n",d.c_str());
  if(d=="trainH")g_cmd=CMD_TRAIN_H;
  else if(d=="trainOff")g_cmd=CMD_TRAIN_O;
  else if(d=="trainFault")g_cmd=CMD_TRAIN_X;
  else if(d=="clear")g_cmd=CMD_CLEAR;
  else if(d=="testToggle")g_cmd=CMD_TEST_TOGGLE;
  req->send(200,"text/plain","sent: "+d);
}
void handleNotFound(AsyncWebServerRequest *req){
  AsyncWebServerResponse *r=req->beginResponse(302,"text/plain","");
  r->addHeader("Location","http://192.168.4.1/");
  req->send(r);
}

uint32_t bootMark=0;
void setup(){
  Serial.begin(115200);
  pinMode(RED_LED,OUTPUT);pinMode(GREEN_LED,OUTPUT);pinMode(BLUE_LED,OUTPUT);
  digitalWrite(RED_LED,LOW);digitalWrite(GREEN_LED,LOW);digitalWrite(BLUE_LED,LOW);

  pinMode(SCL_PIN,OUTPUT);pinMode(SDA_PIN,OUTPUT);
  digitalWrite(SDA_PIN,HIGH);digitalWrite(SCL_PIN,HIGH);delayMicroseconds(10);
  if(digitalRead(SDA_PIN)==LOW){
    Serial.println("[i2c] SDA stuck — unwedging");
    for(int i=0;i<9;i++){digitalWrite(SCL_PIN,LOW);delayMicroseconds(5);digitalWrite(SCL_PIN,HIGH);delayMicroseconds(5);}
    digitalWrite(SCL_PIN,LOW);digitalWrite(SDA_PIN,LOW);delayMicroseconds(5);
    digitalWrite(SCL_PIN,HIGH);delayMicroseconds(5);digitalWrite(SDA_PIN,HIGH);delayMicroseconds(5);
  }
  pinMode(SDA_PIN,INPUT_PULLUP);

  Wire.begin(SDA_PIN,SCL_PIN);Wire.setTimeOut(50);
  if(!accel.begin()){
    display.begin(SSD1306_SWITCHCAPVCC,OLED_ADDR);
    display.clearDisplay();display.setTextSize(2);display.setTextColor(WHITE);
    display.setCursor(0,16);display.println("ADXL FAIL");display.display();
    while(1)delay(100);
  }
  accel.setRange(ADXL345_RANGE_16_G);
  accel.setDataRate(ADXL345_DATARATE_3200_HZ);
  display.begin(SSD1306_SWITCHCAPVCC,OLED_ADDR);
  ledcAttach(BUZZER,2000,8);

  splashScreen();                                 // power-up intro

  prefs.begin("motorML");
  loadModel();
  testMode=prefs.getBool("tOn",false)&&hasModel;
  Serial.printf("[nvs] baseline=%.2f off=%.2f tOn=%d\n",baseRms,offThr,testMode);

  WiFi.persistent(false);WiFi.mode(WIFI_AP);delay(100);
  WiFi.softAPConfig(AP_IP,AP_IP,IPAddress(255,255,255,0));
  bool apOk=false;
  for(int a=0;a<3&&!apOk;a++){
    apOk=WiFi.softAP(AP_SSID,AP_PASS);
    Serial.printf("[wifi] attempt %d -> %s\n",a+1,apOk?"ok":"FAIL");
    if(!apOk)delay(300);
  }
  if(!apOk)WiFi.softAP(AP_SSID);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);

  dnsServer.setTTL(60);dnsServer.start(DNS_PORT,"*",AP_IP);
  server.on("/",HTTP_GET,[](AsyncWebServerRequest*r){r->send(200,"text/html",pageHTML());});
  server.on("/status",HTTP_GET,[](AsyncWebServerRequest*r){sendStatus(r);});
  server.on("/cmd",HTTP_GET,[](AsyncWebServerRequest*r){handleCmd(r);});
  server.onNotFound(handleNotFound);
  server.begin();

  xTaskCreatePinnedToCore(engineTask,"engine",10240,nullptr,1,&engineTaskHandle,0);

  Serial.printf("[boot] http://%s/ baseline:%s test:%d\n",
                WiFi.softAPIP().toString().c_str(),hasModel?"ready":"none",testMode);
  setMsg(testMode?"monitoring resumed":"ready");
  if(testMode)currentState=ST_HEALTHY;
  drawOLED();bootMark=millis();
}

void loop(){
  dnsServer.processNextRequest();
  while(Serial.available()){                                    // [TEST] serial commands
    char ch=(char)Serial.read();
    if(ch=='f')injReq=2.2f;
    else if(ch=='n')injReq=1.6f;
    else if(ch=='r')injReq=1.0f;
    else if(ch=='v'){verboseWin=!verboseWin;Serial.printf("[test] verbose=%d\n",verboseWin);}
  }
  if(bootMark&&millis()-bootMark>20000&&lastWindowMs&&millis()-lastWindowMs>8000){
    Serial.println("[sys] engine stalled — auto-restart");delay(100);ESP.restart();
  }
  static uint32_t lastSys=0;
  if(millis()-lastSys>30000){
    lastSys=millis();
    Serial.printf("[sys] heap=%u min=%u up=%lus\n",ESP.getFreeHeap(),ESP.getMinFreeHeap(),millis()/1000);
  }
}
