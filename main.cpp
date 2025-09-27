#include <WiFi.h>
#include <ArduinoOSC.h>
#include <FastAccelStepper.h>
#include <TMCStepper.h>
#include <Preferences.h>

// ===== Réseau =====
const char* ssid     = "TonSSID";
const char* password = "TonMdp";
const int   OSC_PORT = 8000;

// ===== Moteurs =====
FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper* steppers[4];
TMC2209Stepper* drivers[4];

int STEP_PINS[4] = {25, 27, 29, 31}; // PAN, TILT, ZOOM, SLIDE
int DIR_PINS [4] = {26, 28, 30, 32};
int ENA_PINS [4] = {33, 34, 35, 36};

#define R_SENSE 0.11f
HardwareSerial MySerial(1);
int RX_PIN = 16;
int TX_PIN = 17;

const float DEFAULT_MAX_SPEED = 2500;
const float DEFAULT_MAX_ACCEL = 3000;

// ===== Config persistante =====
struct AxisConfig {
  long minLimit;
  long maxLimit;
  int  current_mA;
  int  microsteps;
  long position;        // position absolue connue
};
AxisConfig cfg[4] = {
  {-5000,5000,800,16,0},   // PAN
  {-3000,3000,800,16,0},   // TILT
  {0,20000,800,16,0},      // ZOOM
  {0,100000,800,16,0}      // SLIDE
};

Preferences prefs;

// ===== Etats internes =====
long presetTarget[4]   = {0,0,0,0};
float joystickOffset[4]= {0,0,0,0};
float jogOffset[4]     = {0,0,0,0};
float moveDuration = 5.0f;
bool  moving = false;

// ===== Util =====
long clamp(long v,long mn,long mx){ return v<mn?mn:(v>mx?mx:v); }

// ----- Homing SLIDE -----
void homeSlide(int dir=-1){
  int i=3;
  Serial.println("Homing SLIDE...");
  steppers[i]->setSpeedInHz(200);
  steppers[i]->setAcceleration(200);
  drivers[i]->en_spreadCycle(true);
  drivers[i]->SGTHRS(10);
  drivers[i]->TCOOLTHRS(0xFFFFF);
  steppers[i]->setCurrentPosition(0);
  long step=0;
  while(true){
    steppers[i]->move(dir*1);
    steppers[i]->applySpeedAcceleration();
    delayMicroseconds(1000);
    step+=dir;
    uint32_t drv=drivers[i]->DRV_STATUS();
    bool stall=drv & 0x100;
    if(stall){
      Serial.printf("SLIDE stalled at %ld\n",step);
      steppers[i]->forceStopAndNewPosition(0);
      cfg[i].position=0;
      break;
    }
    if(abs(step)>120000){Serial.println("Homing timeout");break;}
  }
}

// ===== Planification preset =====
void planMove(float duration_s){
  float maxT=0;
  for(int i=0;i<4;i++){
    float dist=abs(presetTarget[i]-cfg[i].position);
    float t=dist/DEFAULT_MAX_SPEED;
    if(t>maxT)maxT=t;
  }
  if(duration_s<maxT) duration_s=maxT;
  for(int i=0;i<4;i++){
    float v=abs(presetTarget[i]-cfg[i].position)/duration_s;
    if(v>DEFAULT_MAX_SPEED) v=DEFAULT_MAX_SPEED;
    float acc=2*v/duration_s;
    if(acc>DEFAULT_MAX_ACCEL) acc=DEFAULT_MAX_ACCEL;
    steppers[i]->setAcceleration(acc);
    steppers[i]->setSpeedInHz(v);
    steppers[i]->moveTo(clamp(presetTarget[i],cfg[i].minLimit,cfg[i].maxLimit));
  }
  moving=true;
}

// ===== Mise à jour cible effective =====
void updateTargets(){
  for(int i=0;i<4;i++){
    long eff=presetTarget[i]+(long)joystickOffset[i]+(long)jogOffset[i];
    eff=clamp(eff,cfg[i].minLimit,cfg[i].maxLimit);
    steppers[i]->moveTo(eff);
  }
}

// ===== Sauvegarde / chargement =====
void saveConfig(){
  prefs.begin("motorcfg",false);
  prefs.putBytes("cfg",cfg,sizeof(cfg));
  prefs.end();
  Serial.println("Config saved to flash");
}
void loadConfig(){
  prefs.begin("motorcfg",true);
  if(prefs.isKey("cfg")){
    prefs.getBytes("cfg",cfg,sizeof(cfg));
    Serial.println("Config loaded from flash");
  }
  prefs.end();
}

// ===== SETUP =====
void setup(){
  Serial.begin(115200);
  WiFi.begin(ssid,password);
  while(WiFi.status()!=WL_CONNECTED){delay(500);Serial.print(".");}
  Serial.println("\nWiFi OK : "+WiFi.localIP().toString());
  MySerial.begin(115200,SERIAL_8N1,RX_PIN,TX_PIN);
  engine.init();

  loadConfig(); // charger config si existante

  for(int i=0;i<4;i++){
    steppers[i]=engine.stepperConnectToPin(STEP_PINS[i]);
    if(steppers[i]){
      steppers[i]->setDirectionPin(DIR_PINS[i]);
      steppers[i]->setEnablePin(ENA_PINS[i]);
      steppers[i]->setAutoEnable(true);
      steppers[i]->setSpeedInHz(DEFAULT_MAX_SPEED);
      steppers[i]->setAcceleration(DEFAULT_MAX_ACCEL);
      steppers[i]->setCurrentPosition(cfg[i].position);
    }
    drivers[i]=new TMC2209Stepper(&MySerial,R_SENSE,i);
    drivers[i]->begin();
    drivers[i]->rms_current(cfg[i].current_mA);
    drivers[i]->microsteps(cfg[i].microsteps);
    drivers[i]->en_spreadCycle(true);
    drivers[i]->pdn_disable(true);
    drivers[i]->I_scale_analog(false);
  }

  // Homing slide si position inconnue
  if(cfg[3].position==0){ homeSlide(-1); }

  // === OSC ===
  OscWiFi.subscribe(OSC_PORT,"/preset",
    [](OscMessage&m){
      if(m.size()<5)return;
      for(int i=0;i<4;i++)presetTarget[i]=m.arg<long>(i);
      moveDuration=m.arg<float>(4);
      planMove(moveDuration);
    });

  OscWiFi.subscribe(OSC_PORT,"/joystick",
    [](OscMessage&m){
      for(int i=0;i<4&&i<m.size();i++)joystickOffset[i]=m.arg<float>(i);
    });

  OscWiFi.subscribe(OSC_PORT,"/jog",
    [](OscMessage&m){
      for(int i=0;i<4&&i<m.size();i++)jogOffset[i]=m.arg<float>(i);
    });

  // Limites
  OscWiFi.subscribe(OSC_PORT,"/limit/pan",
    [](OscMessage&m){if(m.size()>=2){cfg[0].minLimit=m.arg<long>(0);cfg[0].maxLimit=m.arg<long>(1);}});
  OscWiFi.subscribe(OSC_PORT,"/limit/tilt",
    [](OscMessage&m){if(m.size()>=2){cfg[1].minLimit=m.arg<long>(0);cfg[1].maxLimit=m.arg<long>(1);}});
  OscWiFi.subscribe(OSC_PORT,"/limit/zoom",
    [](OscMessage&m){if(m.size()>=2){cfg[2].minLimit=m.arg<long>(0);cfg[2].maxLimit=m.arg<long>(1);}});
  OscWiFi.subscribe(OSC_PORT,"/limit/slide",
    [](OscMessage&m){if(m.size()>=2){cfg[3].minLimit=m.arg<long>(0);cfg[3].maxLimit=m.arg<long>(1);}});

  // Moteur courant & microstep
  OscWiFi.subscribe(OSC_PORT,"/config/pan/current",
    [](OscMessage&m){cfg[0].current_mA=m.arg<int>(0);drivers[0]->rms_current(cfg[0].current_mA);});
  OscWiFi.subscribe(OSC_PORT,"/config/pan/microstep",
    [](OscMessage&m){cfg[0].microsteps=m.arg<int>(0);drivers[0]->microsteps(cfg[0].microsteps);});
  // idem pour tilt/zoom/slide si besoin...

  // Save / Load
  OscWiFi.subscribe(OSC_PORT,"/save",[](OscMessage&m){saveConfig();});
  OscWiFi.subscribe(OSC_PORT,"/load",[](OscMessage&m){
    loadConfig();
    for(int i=0;i<4;i++){
      drivers[i]->rms_current(cfg[i].current_mA);
      drivers[i]->microsteps(cfg[i].microsteps);
      steppers[i]->setCurrentPosition(cfg[i].position);
    }
  });

  // Homing manuel slide
  OscWiFi.subscribe(OSC_PORT,"/home/slide",[](OscMessage&m){homeSlide(-1);});
}

// ===== LOOP =====
void loop(){
  OscWiFi.parse();
  if(moving){
    updateTargets();
    bool allDone=true;
    for(int i=0;i<4;i++) if(steppers[i]->distanceToGo()!=0) allDone=false;
    if(allDone){
      for(int i=0;i<4;i++){
        cfg[i].position=steppers[i]->getCurrentPosition();
      }
      moving=false;
    }
  }
}
