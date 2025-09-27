# SliderRoo

Système de contrôle de slider motorisé 4 axes basé sur ESP32 avec communication OSC.

## 🎯 Fonctionnalités

- **4 axes motorisés** : PAN, TILT, ZOOM, SLIDE
- **Contrôle OSC** via WiFi
- **Drivers TMC2209** avec détection de fin de course
- **Configuration persistante** en flash
- **Homing automatique** du slide
- **Presets programmables** avec durée

## 🔧 Hardware

- **MCU** : ESP32
- **Moteurs** : 4x Stepper avec drivers TMC2209
- **Communication** : WiFi + OSC (port 8000)

### Pinout

| Axe | STEP | DIR | ENA |
|-----|------|-----|-----|
| PAN | 25   | 26  | 33  |
| TILT| 27   | 28  | 34  |
| ZOOM| 29   | 30  | 35  |
| SLIDE| 31  | 32  | 36  |

## 📡 Commandes OSC

### Mouvements
- `/preset <pan> <tilt> <zoom> <slide> <duration>` - Mouvement vers position
- `/joystick <pan> <tilt> <zoom> <slide>` - Contrôle temps réel
- `/jog <pan> <tilt> <zoom> <slide>` - Ajustements fins

### Configuration
- `/limit/pan <min> <max>` - Limites PAN
- `/limit/tilt <min> <max>` - Limites TILT  
- `/limit/zoom <min> <max>` - Limites ZOOM
- `/limit/slide <min> <max>` - Limites SLIDE

### Moteurs
- `/config/pan/current <mA>` - Courant PAN
- `/config/pan/microstep <steps>` - Microstepping PAN

### Système
- `/save` - Sauvegarder configuration
- `/load` - Charger configuration
- `/home/slide` - Homing manuel slide

## 🚀 Installation

1. Installer les bibliothèques Arduino :
   - WiFi
   - ArduinoOSC
   - FastAccelStepper
   - TMCStepper
   - Preferences

2. Configurer le WiFi dans `main.cpp` :
   ```cpp
   const char* ssid = "TonSSID";
   const char* password = "TonMdp";
   ```

3. Compiler et uploader sur ESP32

## 📋 Configuration par défaut

| Axe | Min | Max | Courant | Microsteps |
|-----|-----|-----|---------|------------|
| PAN | -5000 | 5000 | 800mA | 16 |
| TILT| -3000 | 3000 | 800mA | 16 |
| ZOOM| 0 | 20000 | 800mA | 16 |
| SLIDE| 0 | 100000 | 800mA | 16 |

## 🔄 État du projet

- ✅ Code principal fonctionnel
- ✅ Communication OSC
- ✅ Configuration persistante
- ✅ Homing automatique
- 🔄 Tests hardware en cours
