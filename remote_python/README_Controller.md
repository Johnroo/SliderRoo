# SliderRoo Controller - Interface Web Flask

Interface web moderne pour contrôler le slider ESP32 via OSC.

## 🚀 Installation

```bash
# Installer les dépendances Python
pip install -r requirements.txt

# Lancer le serveur
python slider_controller.py
```

## 🌐 Interface Web

Accédez à l'interface : **http://localhost:5000**

### Fonctionnalités

#### 🎯 Contrôle des Axes
- **Sliders interactifs** pour PAN, TILT, ZOOM, SLIDE
- **Valeurs en temps réel** avec limites par axe
- **Bouton "Aller à Position"** pour exécuter le mouvement
- **Homing du slide** avec confirmation

#### 💾 Presets
- **Presets prédéfinis** : Home, Wide, Close, Left, Right
- **Sauvegarde personnalisée** de positions
- **Chargement instantané** des presets

#### ⚙️ Configuration Moteurs
- **Courant par axe** (100-3000 mA)
- **Microsteps configurables** (1-256)
- **Application en temps réel** des paramètres

#### 🔧 Système
- **Sauvegarde/Chargement** de la configuration ESP32
- **Statut de connexion** OSC en temps réel
- **Positions actuelles** des moteurs

## 📡 Communication OSC

Le contrôleur envoie les commandes OSC suivantes à l'ESP32 :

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
- (idem pour tilt/zoom/slide)

### Système
- `/save` - Sauvegarder configuration
- `/load` - Charger configuration
- `/home/slide` - Homing manuel slide

## ⚙️ Configuration

### Adresse ESP32
Modifiez dans `slider_controller.py` :
```python
ESP32_IP = "192.168.1.100"  # IP de votre ESP32
ESP32_PORT = 8000           # Port OSC
```

### Presets par défaut
```python
presets = {
    "home": [0, 0, 0, 0],
    "wide": [0, 0, 0, 50000],
    "close": [0, 0, 20000, 0],
    "left": [-3000, 0, 0, 0],
    "right": [3000, 0, 0, 0]
}
```

## 🎨 Interface

- **Design moderne** avec dégradés et ombres
- **Responsive** pour mobile et desktop
- **Temps réel** avec mise à jour automatique
- **Feedback visuel** pour toutes les actions

## 🔧 API REST

### Endpoints disponibles

- `GET /` - Interface web
- `POST /api/preset` - Envoyer preset
- `POST /api/joystick` - Contrôle temps réel
- `POST /api/jog` - Ajustements fins
- `POST /api/limits/<axis>` - Configurer limites
- `POST /api/config/<axis>/<param>` - Configurer moteur
- `POST /api/save` - Sauvegarder config
- `POST /api/load` - Charger config
- `POST /api/home/slide` - Homing slide
- `GET /api/status` - État du système

## 🚨 Dépannage

### ESP32 non accessible
1. Vérifiez l'IP dans `slider_controller.py`
2. Vérifiez que l'ESP32 est sur le même réseau
3. Testez la connexion : `ping 192.168.1.100`

### OSC ne fonctionne pas
1. Vérifiez le port (8000 par défaut)
2. Vérifiez que l'ESP32 écoute sur ce port
3. Regardez les logs dans la console

### Interface ne se charge pas
1. Vérifiez que Flask est installé
2. Vérifiez le port 5000
3. Regardez les erreurs dans la console
