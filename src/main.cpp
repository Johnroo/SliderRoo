#include <WiFi.h>
#include <WiFiManager.h>
#include <ESPmDNS.h>
#include <ArduinoOSCWiFi.h>
#include <FastAccelStepper.h>
#include <TMCStepper.h>
#include <Preferences.h>
#include "config.h"

WiFiManager wm;

// ===== Moteurs =====
FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper* steppers[NUM_MOTORS];
TMC2209Stepper* drivers[NUM_MOTORS];

// ===== Config persistante =====
struct AxisConfig {
  long minLimit;
  long maxLimit;
  int  current_mA;
  int  microsteps;
  int  maxSpeed;        // vitesse maximale
  int  maxAcceleration; // accélération maximale
  long position;        // position absolue connue
  // Options TMC2209 avancées
  bool coolstep;        // CoolStep activé
  bool spreadcycle;     // SpreadCycle activé
  bool stealthchop;     // StealthChop activé
  bool stallguard;      // StallGuard activé
  int  stallguard_threshold; // Seuil StallGuard
};
AxisConfig cfg[NUM_MOTORS] = {
  {-5000,5000,2000,16,DEFAULT_MOTOR_SPEED[0],DEFAULT_MOTOR_ACCELERATION[0],0,true,true,true,true,64},   // PAN
  {-3000,3000,2000,32,DEFAULT_MOTOR_SPEED[1],DEFAULT_MOTOR_ACCELERATION[1],0,true,true,true,true,64},   // TILT
  {0,20000,211,4,DEFAULT_MOTOR_SPEED[2],DEFAULT_MOTOR_ACCELERATION[2],0,true,true,true,true,64},        // ZOOM
  {0,100000,2000,8,DEFAULT_MOTOR_SPEED[3],DEFAULT_MOTOR_ACCELERATION[3],0,true,true,true,true,64}       // SLIDE
};

Preferences prefs;

// ===== Etats internes =====
long presetTarget[NUM_MOTORS]   = {0,0,0,0};
float joystickOffset[NUM_MOTORS]= {0,0,0,0};
float jogOffset[NUM_MOTORS]     = {0,0,0,0};
float moveDuration = 5.0f;
bool  moving = false;

// ===== Util =====
long clamp(long v,long mn,long mx){ 
  long result = v<mn?mn:(v>mx?mx:v);
  if(result != v) {
    OSC_DEBUGLN("⚠️ Limite atteinte: " + String(v) + " → " + String(result) + " (min:" + String(mn) + ", max:" + String(mx) + ")");
  }
  return result; 
}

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
  OSC_DEBUGLN("🎯 Planification mouvement - cibles: [" + 
    String(presetTarget[0]) + ", " + String(presetTarget[1]) + ", " + 
    String(presetTarget[2]) + ", " + String(presetTarget[3]) + "]");
  
  for(int i=0;i<NUM_MOTORS;i++){
    float dist=abs(presetTarget[i]-cfg[i].position);
    float t=dist/cfg[i].maxSpeed;
    if(t>maxT)maxT=t;
    OSC_DEBUGLN("📊 Moteur " + String(i) + ": distance=" + String(dist) + ", temps=" + String(t) + "s");
  }
  if(duration_s<maxT) duration_s=maxT;
  OSC_DEBUGLN("⏱️ Durée finale: " + String(duration_s) + "s");
  
  for(int i=0;i<NUM_MOTORS;i++){
    float v=abs(presetTarget[i]-cfg[i].position)/duration_s;
    if(v>cfg[i].maxSpeed) v=cfg[i].maxSpeed;
    float acc=2*v/duration_s;
    if(acc>cfg[i].maxAcceleration) acc=cfg[i].maxAcceleration;
    steppers[i]->setAcceleration(acc);
    steppers[i]->setSpeedInHz(v);
    
    long target = clamp(presetTarget[i],cfg[i].minLimit,cfg[i].maxLimit);
    OSC_DEBUGLN("🎯 Moteur " + String(i) + " → " + String(target) + " (vitesse:" + String(v) + ", acc:" + String(acc) + ")");
    steppers[i]->moveTo(target);
  }
  moving=true;
}

// ===== Mise à jour cible effective =====
void updateTargets(){
  for(int i=0;i<NUM_MOTORS;i++){
    long eff=presetTarget[i]+(long)joystickOffset[i]+(long)jogOffset[i];
    long target = clamp(eff,cfg[i].minLimit,cfg[i].maxLimit);
    
    // Debug seulement si il y a des offsets actifs
    if(joystickOffset[i] != 0 || jogOffset[i] != 0) {
      OSC_DEBUGLN("🎮 Moteur " + String(i) + ": preset=" + String(presetTarget[i]) + 
                  " + joystick=" + String(joystickOffset[i]) + 
                  " + jog=" + String(jogOffset[i]) + 
                  " = " + String(eff) + " → " + String(target));
    }
    
    steppers[i]->moveTo(target);
  }
}

// ===== Sauvegarde / chargement =====
void saveConfig(){
  prefs.begin("motorcfg",false);
  prefs.putBytes("cfg",cfg,sizeof(cfg));
  prefs.end();
  Serial.println("Config saved to flash");
  OSC_DEBUGLN("💾 Configuration sauvegardée dans NVS (vitesse/accélération incluses)");
}
void loadConfig(){
  prefs.begin("motorcfg",true);
  if(prefs.isKey("cfg")){
    prefs.getBytes("cfg",cfg,sizeof(cfg));
    Serial.println("Config loaded from flash");
    OSC_DEBUGLN("📂 Configuration chargée depuis NVS (vitesse/accélération incluses)");
    
    // Vérifier et corriger les limites si elles sont inversées
    for(int i=0;i<NUM_MOTORS;i++){
      if(cfg[i].minLimit > cfg[i].maxLimit) {
        OSC_DEBUGLN("⚠️ Limites inversées détectées pour moteur " + String(i) + " - correction automatique");
        long temp = cfg[i].minLimit;
        cfg[i].minLimit = cfg[i].maxLimit;
        cfg[i].maxLimit = temp;
      }
    }
  }
  prefs.end();
}

// ===== SETUP =====
void setup(){
  Serial.begin(115200);
  
  // Configuration WiFiManager
  wm.setConfigPortalTimeout(180); // Timeout de 3 minutes
  wm.setAPStaticIPConfig(IPAddress(192,168,4,1), IPAddress(192,168,4,1), IPAddress(255,255,255,0));
  
  // Tentative de connexion automatique
  bool res = wm.autoConnect(AP_SSID, AP_PASSWORD);
  
  if(!res) {
    Serial.println("Échec de la connexion WiFi et du portail de configuration");
    // Redémarrage après 5 secondes
    delay(5000);
    ESP.restart();
  } else {
    Serial.println("WiFi connecté avec succès!");
    Serial.println("IP address: " + WiFi.localIP().toString());
    
    // Affichage du statut du debug et homing
    Serial.println("🐛 Debug OSC: " + String(DEBUG_OSC ? "ACTIVÉ" : "DÉSACTIVÉ"));
    Serial.println("🏠 Homing: " + String(ENABLE_HOMING ? "ACTIVÉ" : "DÉSACTIVÉ"));
    
    // Configuration mDNS pour accès via esproo.local
    if (MDNS.begin(MDNS_NAME)) {
      Serial.println("mDNS démarré avec succès");
      Serial.println("Accès via: http://esproo.local");
    } else {
      Serial.println("Erreur lors du démarrage mDNS");
    }
  }
  SERIAL_PORT.begin(115200);
  engine.init();

  loadConfig(); // charger config si existante

  for(int i=0;i<NUM_MOTORS;i++){
    steppers[i]=engine.stepperConnectToPin(STEP_PINS[i]);
    if(steppers[i]){
      steppers[i]->setDirectionPin(DIR_PINS[i]);
      steppers[i]->setEnablePin(ENABLE_PINS[i]);
      steppers[i]->setAutoEnable(true);
      steppers[i]->setSpeedInHz(cfg[i].maxSpeed);
      steppers[i]->setAcceleration(cfg[i].maxAcceleration);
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
  if(ENABLE_HOMING && cfg[3].position==0){ 
    homeSlide(-1); 
  } else {
    OSC_DEBUGLN("⚠️ Homing automatique désactivé");
  }

  // === OSC ===
  OSC_DEBUGLN("🔌 Configuration OSC sur le port " + String(OSC_PORT));
  
  OscWiFi.subscribe(OSC_PORT,"/preset",
    [](OscMessage&m){
      OSC_DEBUG("📨 OSC /preset reçu - taille: ");
      OSC_DEBUGLN(m.size());
      if(m.size()<5){
        OSC_DEBUGLN("❌ Erreur: pas assez d'arguments pour /preset");
        return;
      }
      OSC_DEBUG("🎯 Positions cibles: ");
      for(int i=0;i<NUM_MOTORS;i++){
        presetTarget[i]=m.arg<long>(i);
        OSC_DEBUG(presetTarget[i]);
        if(i<NUM_MOTORS-1) OSC_DEBUG(", ");
      }
      moveDuration=m.arg<float>(4);
      OSC_DEBUG(" | Durée: ");
      OSC_DEBUGLN(moveDuration);
      planMove(moveDuration);
      OSC_DEBUGLN("✅ Mouvement planifié");
    });

  OscWiFi.subscribe(OSC_PORT,"/joystick",
    [](OscMessage&m){
      OSC_DEBUG("🎮 OSC /joystick reçu - valeurs -1/+1: ");
      
      // PAN: -1 à +1 → -5000 à +5000
      if(m.size() > 0) {
        float panRaw = m.arg<float>(0);
        if (isnan(panRaw)) panRaw = 0.0f;
        joystickOffset[0] = panRaw * 5000.0f;  // Scale -1/+1 vers -5000/+5000
        OSC_DEBUG("PAN:" + String(panRaw) + "→" + String(joystickOffset[0]));
      }
      
      // TILT: -1 à +1 → -3000 à +3000
      if(m.size() > 1) {
        float tiltRaw = m.arg<float>(1);
        if (isnan(tiltRaw)) tiltRaw = 0.0f;
        joystickOffset[1] = tiltRaw * 3000.0f;  // Scale -1/+1 vers -3000/+3000
        OSC_DEBUG(", TILT:" + String(tiltRaw) + "→" + String(joystickOffset[1]));
      }
      
      // ZOOM et SLIDE à 0 pour l'instant
      if(m.size() > 2) {
        joystickOffset[2] = 0.0f;
        joystickOffset[3] = 0.0f;
      }
      
      OSC_DEBUGLN();
    });

  OscWiFi.subscribe(OSC_PORT,"/jog",
    [](OscMessage&m){
      OSC_DEBUG("🔧 OSC /jog reçu - ajustements: ");
      for(int i=0;i<NUM_MOTORS&&i<m.size();i++){
        float value = m.arg<float>(i);
        // Vérifier si la valeur est NaN et la corriger à 0
        if (isnan(value)) {
          OSC_DEBUG("(NaN→0)");
          value = 0.0f;
        } else {
          OSC_DEBUG(value);
        }
        jogOffset[i] = value;
        if(i<NUM_MOTORS-1) OSC_DEBUG(", ");
      }
      OSC_DEBUGLN();
    });

  // Limites avec debug
  OscWiFi.subscribe(OSC_PORT,"/limit/pan",
    [](OscMessage&m){
      if(m.size()>=2){
        cfg[0].minLimit=m.arg<long>(0);
        cfg[0].maxLimit=m.arg<long>(1);
        OSC_DEBUGLN("📏 PAN limites: " + String(cfg[0].minLimit) + " à " + String(cfg[0].maxLimit));
      } else {
        OSC_DEBUGLN("❌ Erreur: /limit/pan nécessite 2 arguments (min, max)");
      }
    });
  OscWiFi.subscribe(OSC_PORT,"/limit/tilt",
    [](OscMessage&m){
      if(m.size()>=2){
        cfg[1].minLimit=m.arg<long>(0);
        cfg[1].maxLimit=m.arg<long>(1);
        OSC_DEBUGLN("📏 TILT limites: " + String(cfg[1].minLimit) + " à " + String(cfg[1].maxLimit));
      } else {
        OSC_DEBUGLN("❌ Erreur: /limit/tilt nécessite 2 arguments (min, max)");
      }
    });
  OscWiFi.subscribe(OSC_PORT,"/limit/zoom",
    [](OscMessage&m){
      if(m.size()>=2){
        cfg[2].minLimit=m.arg<long>(0);
        cfg[2].maxLimit=m.arg<long>(1);
        OSC_DEBUGLN("📏 ZOOM limites: " + String(cfg[2].minLimit) + " à " + String(cfg[2].maxLimit));
      } else {
        OSC_DEBUGLN("❌ Erreur: /limit/zoom nécessite 2 arguments (min, max)");
      }
    });
  OscWiFi.subscribe(OSC_PORT,"/limit/slide",
    [](OscMessage&m){
      if(m.size()>=2){
        cfg[3].minLimit=m.arg<long>(0);
        cfg[3].maxLimit=m.arg<long>(1);
        OSC_DEBUGLN("📏 SLIDE limites: " + String(cfg[3].minLimit) + " à " + String(cfg[3].maxLimit));
      } else {
        OSC_DEBUGLN("❌ Erreur: /limit/slide nécessite 2 arguments (min, max)");
      }
    });

  // Moteur courant & microstep
  OscWiFi.subscribe(OSC_PORT,"/config/pan/current",
    [](OscMessage&m){
      cfg[0].current_mA=m.arg<int>(0);
      drivers[0]->rms_current(cfg[0].current_mA);
      OSC_DEBUGLN("🔧 PAN courant: " + String(cfg[0].current_mA) + "mA");
    });
  OscWiFi.subscribe(OSC_PORT,"/config/pan/microstep",
    [](OscMessage&m){
      cfg[0].microsteps=m.arg<int>(0);
      drivers[0]->microsteps(cfg[0].microsteps);
      OSC_DEBUGLN("🔧 PAN microsteps: " + String(cfg[0].microsteps));
      // Lecture UART pour vérification
      delay(100); // Attendre que le driver traite
      uint16_t ms = drivers[0]->MSCNT();
      OSC_DEBUGLN("📡 PAN microsteps UART lu: " + String(ms));
    });
  OscWiFi.subscribe(OSC_PORT,"/config/pan/maxspeed",
    [](OscMessage&m){
      cfg[0].maxSpeed=m.arg<int>(0);
      steppers[0]->setSpeedInHz(cfg[0].maxSpeed);
      OSC_DEBUGLN("🔧 PAN vitesse max: " + String(cfg[0].maxSpeed) + " Hz");
    });
  OscWiFi.subscribe(OSC_PORT,"/config/pan/maxaccel",
    [](OscMessage&m){
      cfg[0].maxAcceleration=m.arg<int>(0);
      steppers[0]->setAcceleration(cfg[0].maxAcceleration);
      OSC_DEBUGLN("🔧 PAN accélération max: " + String(cfg[0].maxAcceleration));
    });

  // Handlers pour TILT
  OscWiFi.subscribe(OSC_PORT,"/config/tilt/current",
    [](OscMessage&m){
      cfg[1].current_mA=m.arg<int>(0);
      drivers[1]->rms_current(cfg[1].current_mA);
      OSC_DEBUGLN("🔧 TILT courant: " + String(cfg[1].current_mA) + "mA");
    });
  OscWiFi.subscribe(OSC_PORT,"/config/tilt/microstep",
    [](OscMessage&m){
      cfg[1].microsteps=m.arg<int>(0);
      drivers[1]->microsteps(cfg[1].microsteps);
      OSC_DEBUGLN("🔧 TILT microsteps: " + String(cfg[1].microsteps));
    });
  OscWiFi.subscribe(OSC_PORT,"/config/tilt/maxspeed",
    [](OscMessage&m){
      cfg[1].maxSpeed=m.arg<int>(0);
      steppers[1]->setSpeedInHz(cfg[1].maxSpeed);
      OSC_DEBUGLN("🔧 TILT vitesse max: " + String(cfg[1].maxSpeed) + " Hz");
    });
  OscWiFi.subscribe(OSC_PORT,"/config/tilt/maxaccel",
    [](OscMessage&m){
      cfg[1].maxAcceleration=m.arg<int>(0);
      steppers[1]->setAcceleration(cfg[1].maxAcceleration);
      OSC_DEBUGLN("🔧 TILT accélération max: " + String(cfg[1].maxAcceleration));
    });

  // Handlers pour ZOOM
  OscWiFi.subscribe(OSC_PORT,"/config/zoom/current",
    [](OscMessage&m){
      cfg[2].current_mA=m.arg<int>(0);
      drivers[2]->rms_current(cfg[2].current_mA);
      OSC_DEBUGLN("🔧 ZOOM courant: " + String(cfg[2].current_mA) + "mA");
    });
  OscWiFi.subscribe(OSC_PORT,"/config/zoom/microstep",
    [](OscMessage&m){
      cfg[2].microsteps=m.arg<int>(0);
      drivers[2]->microsteps(cfg[2].microsteps);
      OSC_DEBUGLN("🔧 ZOOM microsteps: " + String(cfg[2].microsteps));
    });
  OscWiFi.subscribe(OSC_PORT,"/config/zoom/maxspeed",
    [](OscMessage&m){
      cfg[2].maxSpeed=m.arg<int>(0);
      steppers[2]->setSpeedInHz(cfg[2].maxSpeed);
      OSC_DEBUGLN("🔧 ZOOM vitesse max: " + String(cfg[2].maxSpeed) + " Hz");
    });
  OscWiFi.subscribe(OSC_PORT,"/config/zoom/maxaccel",
    [](OscMessage&m){
      cfg[2].maxAcceleration=m.arg<int>(0);
      steppers[2]->setAcceleration(cfg[2].maxAcceleration);
      OSC_DEBUGLN("🔧 ZOOM accélération max: " + String(cfg[2].maxAcceleration));
    });

  // Handlers pour SLIDE
  OscWiFi.subscribe(OSC_PORT,"/config/slide/current",
    [](OscMessage&m){
      cfg[3].current_mA=m.arg<int>(0);
      drivers[3]->rms_current(cfg[3].current_mA);
      OSC_DEBUGLN("🔧 SLIDE courant: " + String(cfg[3].current_mA) + "mA");
    });
  OscWiFi.subscribe(OSC_PORT,"/config/slide/microstep",
    [](OscMessage&m){
      cfg[3].microsteps=m.arg<int>(0);
      drivers[3]->microsteps(cfg[3].microsteps);
      OSC_DEBUGLN("🔧 SLIDE microsteps: " + String(cfg[3].microsteps));
    });
  OscWiFi.subscribe(OSC_PORT,"/config/slide/maxspeed",
    [](OscMessage&m){
      cfg[3].maxSpeed=m.arg<int>(0);
      steppers[3]->setSpeedInHz(cfg[3].maxSpeed);
      OSC_DEBUGLN("🔧 SLIDE vitesse max: " + String(cfg[3].maxSpeed) + " Hz");
    });
  OscWiFi.subscribe(OSC_PORT,"/config/slide/maxaccel",
    [](OscMessage&m){
      cfg[3].maxAcceleration=m.arg<int>(0);
      steppers[3]->setAcceleration(cfg[3].maxAcceleration);
      OSC_DEBUGLN("🔧 SLIDE accélération max: " + String(cfg[3].maxAcceleration));
    });

  // === Options TMC2209 Avancées ===
  
  // CoolStep (via TCOOLTHRS et semin/semax/sedn)
  OscWiFi.subscribe(OSC_PORT,"/tmc/pan/coolstep",[](OscMessage&m){
    cfg[0].coolstep = m.arg<int>(0) > 0;
    if(cfg[0].coolstep) {
      drivers[0]->TCOOLTHRS(0xFFFFF); // Activer CoolStep
      drivers[0]->semin(5);           // Seuil minimum
      drivers[0]->semax(2);           // Seuil maximum  
      drivers[0]->sedn(0b01);         // Décrément
    } else {
      drivers[0]->TCOOLTHRS(0);       // Désactiver CoolStep
    }
    OSC_DEBUGLN("❄️ PAN CoolStep: " + String(cfg[0].coolstep ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/tilt/coolstep",[](OscMessage&m){
    cfg[1].coolstep = m.arg<int>(0) > 0;
    if(cfg[1].coolstep) {
      drivers[1]->TCOOLTHRS(0xFFFFF);
      drivers[1]->semin(5);
      drivers[1]->semax(2);
      drivers[1]->sedn(0b01);
    } else {
      drivers[1]->TCOOLTHRS(0);
    }
    OSC_DEBUGLN("❄️ TILT CoolStep: " + String(cfg[1].coolstep ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/zoom/coolstep",[](OscMessage&m){
    cfg[2].coolstep = m.arg<int>(0) > 0;
    if(cfg[2].coolstep) {
      drivers[2]->TCOOLTHRS(0xFFFFF);
      drivers[2]->semin(5);
      drivers[2]->semax(2);
      drivers[2]->sedn(0b01);
    } else {
      drivers[2]->TCOOLTHRS(0);
    }
    OSC_DEBUGLN("❄️ ZOOM CoolStep: " + String(cfg[2].coolstep ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/slide/coolstep",[](OscMessage&m){
    cfg[3].coolstep = m.arg<int>(0) > 0;
    if(cfg[3].coolstep) {
      drivers[3]->TCOOLTHRS(0xFFFFF);
      drivers[3]->semin(5);
      drivers[3]->semax(2);
      drivers[3]->sedn(0b01);
    } else {
      drivers[3]->TCOOLTHRS(0);
    }
    OSC_DEBUGLN("❄️ SLIDE CoolStep: " + String(cfg[3].coolstep ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });

// SpreadCycle
OscWiFi.subscribe(OSC_PORT,"/tmc/pan/spreadcycle",[](OscMessage&m){
  cfg[0].spreadcycle = m.arg<int>(0) > 0;
  if(cfg[0].spreadcycle) {
    cfg[0].stealthchop = false; // Désactiver StealthChop si SpreadCycle activé
    drivers[0]->pwm_autoscale(false);
    drivers[0]->pwm_autograd(false);
  }
  drivers[0]->en_spreadCycle(cfg[0].spreadcycle);
  OSC_DEBUGLN("🔄 PAN SpreadCycle: " + String(cfg[0].spreadcycle ? "ACTIVÉ" : "DÉSACTIVÉ"));
});
  OscWiFi.subscribe(OSC_PORT,"/tmc/tilt/spreadcycle",[](OscMessage&m){
    cfg[1].spreadcycle = m.arg<int>(0) > 0;
    if(cfg[1].spreadcycle) {
      cfg[1].stealthchop = false;
      drivers[1]->pwm_autoscale(false);
      drivers[1]->pwm_autograd(false);
    }
    drivers[1]->en_spreadCycle(cfg[1].spreadcycle);
    OSC_DEBUGLN("🔄 TILT SpreadCycle: " + String(cfg[1].spreadcycle ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/zoom/spreadcycle",[](OscMessage&m){
    cfg[2].spreadcycle = m.arg<int>(0) > 0;
    if(cfg[2].spreadcycle) {
      cfg[2].stealthchop = false;
      drivers[2]->pwm_autoscale(false);
      drivers[2]->pwm_autograd(false);
    }
    drivers[2]->en_spreadCycle(cfg[2].spreadcycle);
    OSC_DEBUGLN("🔄 ZOOM SpreadCycle: " + String(cfg[2].spreadcycle ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/slide/spreadcycle",[](OscMessage&m){
    cfg[3].spreadcycle = m.arg<int>(0) > 0;
    if(cfg[3].spreadcycle) {
      cfg[3].stealthchop = false;
      drivers[3]->pwm_autoscale(false);
      drivers[3]->pwm_autograd(false);
    }
    drivers[3]->en_spreadCycle(cfg[3].spreadcycle);
    OSC_DEBUGLN("🔄 SLIDE SpreadCycle: " + String(cfg[3].spreadcycle ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });

// StealthChop (via pwm_autoscale et pwm_autograd)
OscWiFi.subscribe(OSC_PORT,"/tmc/pan/stealthchop",[](OscMessage&m){
  cfg[0].stealthchop = m.arg<int>(0) > 0;
  if(cfg[0].stealthchop) {
    cfg[0].spreadcycle = false; // Désactiver SpreadCycle si StealthChop activé
    drivers[0]->en_spreadCycle(false);
  }
  drivers[0]->pwm_autoscale(cfg[0].stealthchop);
  drivers[0]->pwm_autograd(cfg[0].stealthchop);
  OSC_DEBUGLN("🔇 PAN StealthChop: " + String(cfg[0].stealthchop ? "ACTIVÉ" : "DÉSACTIVÉ"));
});
  OscWiFi.subscribe(OSC_PORT,"/tmc/tilt/stealthchop",[](OscMessage&m){
    cfg[1].stealthchop = m.arg<int>(0) > 0;
    if(cfg[1].stealthchop) {
      cfg[1].spreadcycle = false;
      drivers[1]->en_spreadCycle(false);
    }
    drivers[1]->pwm_autoscale(cfg[1].stealthchop);
    drivers[1]->pwm_autograd(cfg[1].stealthchop);
    OSC_DEBUGLN("🔇 TILT StealthChop: " + String(cfg[1].stealthchop ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/zoom/stealthchop",[](OscMessage&m){
    cfg[2].stealthchop = m.arg<int>(0) > 0;
    if(cfg[2].stealthchop) {
      cfg[2].spreadcycle = false;
      drivers[2]->en_spreadCycle(false);
    }
    drivers[2]->pwm_autoscale(cfg[2].stealthchop);
    drivers[2]->pwm_autograd(cfg[2].stealthchop);
    OSC_DEBUGLN("🔇 ZOOM StealthChop: " + String(cfg[2].stealthchop ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/slide/stealthchop",[](OscMessage&m){
    cfg[3].stealthchop = m.arg<int>(0) > 0;
    if(cfg[3].stealthchop) {
      cfg[3].spreadcycle = false;
      drivers[3]->en_spreadCycle(false);
    }
    drivers[3]->pwm_autoscale(cfg[3].stealthchop);
    drivers[3]->pwm_autograd(cfg[3].stealthchop);
    OSC_DEBUGLN("🔇 SLIDE StealthChop: " + String(cfg[3].stealthchop ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });

  // StallGuard
  OscWiFi.subscribe(OSC_PORT,"/tmc/pan/stallguard",[](OscMessage&m){
    cfg[0].stallguard = m.arg<int>(0) > 0;
    drivers[0]->TCOOLTHRS(cfg[0].stallguard ? 0xFFFFF : 0);
    OSC_DEBUGLN("🛡️ PAN StallGuard: " + String(cfg[0].stallguard ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/tilt/stallguard",[](OscMessage&m){
    cfg[1].stallguard = m.arg<int>(0) > 0;
    drivers[1]->TCOOLTHRS(cfg[1].stallguard ? 0xFFFFF : 0);
    OSC_DEBUGLN("🛡️ TILT StallGuard: " + String(cfg[1].stallguard ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/zoom/stallguard",[](OscMessage&m){
    cfg[2].stallguard = m.arg<int>(0) > 0;
    drivers[2]->TCOOLTHRS(cfg[2].stallguard ? 0xFFFFF : 0);
    OSC_DEBUGLN("🛡️ ZOOM StallGuard: " + String(cfg[2].stallguard ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/slide/stallguard",[](OscMessage&m){
    cfg[3].stallguard = m.arg<int>(0) > 0;
    drivers[3]->TCOOLTHRS(cfg[3].stallguard ? 0xFFFFF : 0);
    OSC_DEBUGLN("🛡️ SLIDE StallGuard: " + String(cfg[3].stallguard ? "ACTIVÉ" : "DÉSACTIVÉ"));
  });

  // StallGuard Threshold
  OscWiFi.subscribe(OSC_PORT,"/tmc/pan/stallguard_threshold",[](OscMessage&m){
    cfg[0].stallguard_threshold = m.arg<int>(0);
    drivers[0]->SGTHRS(cfg[0].stallguard_threshold);
    OSC_DEBUGLN("🎯 PAN StallGuard Threshold: " + String(cfg[0].stallguard_threshold));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/tilt/stallguard_threshold",[](OscMessage&m){
    cfg[1].stallguard_threshold = m.arg<int>(0);
    drivers[1]->SGTHRS(cfg[1].stallguard_threshold);
    OSC_DEBUGLN("🎯 TILT StallGuard Threshold: " + String(cfg[1].stallguard_threshold));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/zoom/stallguard_threshold",[](OscMessage&m){
    cfg[2].stallguard_threshold = m.arg<int>(0);
    drivers[2]->SGTHRS(cfg[2].stallguard_threshold);
    OSC_DEBUGLN("🎯 ZOOM StallGuard Threshold: " + String(cfg[2].stallguard_threshold));
  });
  OscWiFi.subscribe(OSC_PORT,"/tmc/slide/stallguard_threshold",[](OscMessage&m){
    cfg[3].stallguard_threshold = m.arg<int>(0);
    drivers[3]->SGTHRS(cfg[3].stallguard_threshold);
    OSC_DEBUGLN("🎯 SLIDE StallGuard Threshold: " + String(cfg[3].stallguard_threshold));
  });

  // Save / Load / Status
  OscWiFi.subscribe(OSC_PORT,"/save",[](OscMessage&m){
    OSC_DEBUGLN("💾 OSC /save reçu - sauvegarde config");
    saveConfig();
  });
  OscWiFi.subscribe(OSC_PORT,"/status",[](OscMessage&m){
    OSC_DEBUGLN("📊 OSC /status reçu - affichage config");
    for(int i=0;i<NUM_MOTORS;i++){
      const char* names[] = {"PAN","TILT","ZOOM","SLIDE"};
      OSC_DEBUGLN(String(names[i]) + ": pos=" + String(cfg[i].position) + 
                  " speed=" + String(cfg[i].maxSpeed) + "Hz" +
                  " accel=" + String(cfg[i].maxAcceleration) + 
                  " current=" + String(cfg[i].current_mA) + "mA" +
                  " microsteps=" + String(cfg[i].microsteps));
      OSC_DEBUGLN(String(names[i]) + " TMC: CoolStep=" + String(cfg[i].coolstep?"ON":"OFF") + 
                  " SpreadCycle=" + String(cfg[i].spreadcycle?"ON":"OFF") + 
                  " StealthChop=" + String(cfg[i].stealthchop?"ON":"OFF") + 
                  " StallGuard=" + String(cfg[i].stallguard?"ON":"OFF") + 
                  " SG_THR=" + String(cfg[i].stallguard_threshold));
    }
  });
  OscWiFi.subscribe(OSC_PORT,"/load",[](OscMessage&m){
    OSC_DEBUGLN("📂 OSC /load reçu - chargement config");
    loadConfig();
    for(int i=0;i<NUM_MOTORS;i++){
      drivers[i]->rms_current(cfg[i].current_mA);
      drivers[i]->microsteps(cfg[i].microsteps);
      steppers[i]->setCurrentPosition(cfg[i].position);
    }
  });

  // Homing manuel slide
  if(ENABLE_HOMING) {
    OscWiFi.subscribe(OSC_PORT,"/home/slide",[](OscMessage&m){
      OSC_DEBUGLN("🏠 OSC /home/slide reçu - homing du slide");
      homeSlide(-1);
    });
  } else {
    OSC_DEBUGLN("⚠️ Handler /home/slide désactivé");
  }
  
  OSC_DEBUGLN("✅ Tous les handlers OSC configurés");
}

// ===== LOOP =====
void loop(){
  // Parse les messages OSC entrants
  OscWiFi.parse();
  
  // Appliquer les offsets joystick en temps réel par-dessus les presets
  bool hasJoystickOffset = false;
  for(int i=0; i<NUM_MOTORS; i++) {
    if(joystickOffset[i] != 0.0f) {
      hasJoystickOffset = true;
      break;
    }
  }
  
  if(hasJoystickOffset) {
    updateTargets();
  }
  
  if(moving){
    bool allDone=true;
    for(int i=0;i<NUM_MOTORS;i++) if(steppers[i]->isRunning()) allDone=false;
    if(allDone){
      OSC_DEBUG("🏁 Mouvement terminé - positions finales: ");
      for(int i=0;i<NUM_MOTORS;i++){
        cfg[i].position=steppers[i]->getCurrentPosition();
        OSC_DEBUG(cfg[i].position);
        if(i<NUM_MOTORS-1) OSC_DEBUG(", ");
      }
      OSC_DEBUGLN();
      moving=false;
    }
  }
  
  // Heartbeat toutes les 10 secondes
  static unsigned long lastHeartbeat = 0;
  if(millis() - lastHeartbeat > 10000){
    Serial.println("💓 Heartbeat - ESP32 actif, IP: " + WiFi.localIP().toString());
    lastHeartbeat = millis();
  }
}
