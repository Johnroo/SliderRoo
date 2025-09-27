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
#define NUM_MOTORS 4
FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper* steppers[NUM_MOTORS];
TMC2209Stepper* drivers[NUM_MOTORS];

const int STEP_PINS[NUM_MOTORS] = {18, 21, 23, 26};
const int DIR_PINS[NUM_MOTORS] = {19, 22, 25, 27};
const int ENABLE_PINS[NUM_MOTORS] = {13, 14, 32, 33};

// Configuration UART
#define SERIAL_PORT Serial2
#define R_SENSE 0.11f

// Adresses des drivers
const uint8_t DRIVER_ADDRESSES[NUM_MOTORS] = {0b00, 0b01, 0b10, 0b11};

// Configuration par défaut
const int DEFAULT_MOTOR_SPEED[NUM_MOTORS] = {15000, 15000, 15000, 15000};
const int DEFAULT_MOTOR_ACCELERATION[NUM_MOTORS] = {10000, 10000, 10000, 10000};
const int DEFAULT_MICROSTEPS[NUM_MOTORS] = {16, 32, 4, 8};
const int DEFAULT_MOTOR_CURRENT[NUM_MOTORS] = {2000, 2000, 211, 2000};

// ===== Config persistante =====
struct AxisConfig {
  long minLimit;
  long maxLimit;
  int  current_mA;
  int  microsteps;
  long position;        // position absolue connue
};
AxisConfig cfg[NUM_MOTORS] = {
  {-5000,5000,2000,16,0},   // PAN
  {-3000,3000,2000,32,0},   // TILT
  {0,20000,211,4,0},        // ZOOM
  {0,100000,2000,8,0}       // SLIDE
};

Preferences prefs;

// ===== Etats internes =====
long presetTarget[NUM_MOTORS]   = {0,0,0,0};
float joystickOffset[NUM_MOTORS]= {0,0,0,0};
float jogOffset[NUM_MOTORS]     = {0,0,0,0};
float moveDuration = 5.0f;
bool  moving = false;

// ===== Util =====
long clamp(long v,long mn,long mx){ return v<mn?mn:(v>mx?mx:v); }

// ----- Homing SLIDE -----
void homeSlide(int dir=-1){
  int i=3; // SLIDE est le 4ème moteur (index 3)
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
  for(int i=0;i<NUM_MOTORS;i++){
    float dist=abs(presetTarget[i]-cfg[i].position);
    float t=dist/DEFAULT_MOTOR_SPEED[i];
    if(t>maxT)maxT=t;
  }
  if(duration_s<maxT) duration_s=maxT;
  for(int i=0;i<NUM_MOTORS;i++){
    float v=abs(presetTarget[i]-cfg[i].position)/duration_s;
    if(v>DEFAULT_MOTOR_SPEED[i]) v=DEFAULT_MOTOR_SPEED[i];
    float acc=2*v/duration_s;
    if(acc>DEFAULT_MOTOR_ACCELERATION[i]) acc=DEFAULT_MOTOR_ACCELERATION[i];
    steppers[i]->setAcceleration(acc);
    steppers[i]->setSpeedInHz(v);
    steppers[i]->moveTo(clamp(presetTarget[i],cfg[i].minLimit,cfg[i].maxLimit));
  }
  moving=true;
}

// ===== Mise à jour cible effective =====
void updateTargets(){
  for(int i=0;i<NUM_MOTORS;i++){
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
  SERIAL_PORT.begin(115200);
  engine.init();

  loadConfig(); // charger config si existante

  for(int i=0;i<NUM_MOTORS;i++){
    steppers[i]=engine.stepperConnectToPin(STEP_PINS[i]);
    if(steppers[i]){
      steppers[i]->setDirectionPin(DIR_PINS[i]);
      steppers[i]->setEnablePin(ENABLE_PINS[i]);
      steppers[i]->setAutoEnable(true);
      steppers[i]->setSpeedInHz(DEFAULT_MOTOR_SPEED[i]);
      steppers[i]->setAcceleration(DEFAULT_MOTOR_ACCELERATION[i]);
      steppers[i]->setCurrentPosition(cfg[i].position);
    }
    drivers[i]=new TMC2209Stepper(&SERIAL_PORT,R_SENSE,DRIVER_ADDRESSES[i]);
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
      for(int i=0;i<NUM_MOTORS;i++)presetTarget[i]=m.arg<long>(i);
      moveDuration=m.arg<float>(4);
      planMove(moveDuration);
    });

  OscWiFi.subscribe(OSC_PORT,"/joystick",
    [](OscMessage&m){
      for(int i=0;i<NUM_MOTORS&&i<m.size();i++)joystickOffset[i]=m.arg<float>(i);
    });

  OscWiFi.subscribe(OSC_PORT,"/jog",
    [](OscMessage&m){
      for(int i=0;i<NUM_MOTORS&&i<m.size();i++)jogOffset[i]=m.arg<float>(i);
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
    for(int i=0;i<NUM_MOTORS;i++){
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
    for(int i=0;i<NUM_MOTORS;i++) if(steppers[i]->distanceToGo()!=0) allDone=false;
    if(allDone){
      for(int i=0;i<NUM_MOTORS;i++){
        cfg[i].position=steppers[i]->getCurrentPosition();
      }
      moving=false;
    }
  }
}
