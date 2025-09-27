#!/usr/bin/env python3
"""
SliderRoo Controller - Interface Flask pour contrôler le slider ESP32
Communication OSC avec l'ESP32 pour contrôler les 4 axes (PAN, TILT, ZOOM, SLIDE)
"""

from flask import Flask, render_template, request, jsonify, send_from_directory
import socket
import json
import time
import threading
from datetime import datetime
import os
import struct
import math

app = Flask(__name__)

# Configuration OSC
ESP32_IP = "192.168.1.22"  # IP de l'ESP32 esproo.local
ESP32_PORT = 8000
OSC_CLIENT = None

# État des moteurs
motor_positions = [0, 0, 0, 0]  # PAN, TILT, ZOOM, SLIDE
motor_limits = [
    {"min": -5000, "max": 5000},   # PAN
    {"min": -3000, "max": 3000},   # TILT
    {"min": 0, "max": 20000},      # ZOOM
    {"min": 0, "max": 100000}      # SLIDE
]

# Presets sauvegardés (positions + durée en secondes)
presets = {
    "home": [0, 0, 0, 0, 3.0],
    "wide": [0, 0, 0, 50000, 5.0],
    "close": [0, 0, 20000, 0, 4.0],
    "left": [-3000, 0, 0, 0, 3.0],
    "right": [3000, 0, 0, 0, 3.0]
}

# Configuration moteurs
motor_config = {
    "current": [2000, 2000, 211, 2000],  # mA
    "microsteps": [16, 32, 4, 8],
    "speed": [16000, 8000, 4000, 20000],  # Vitesses max par défaut (Hz)
    "acceleration": [5000, 3000, 2000, 8000],  # Accélérations max par défaut
    # Options TMC2209 avancées
    "coolstep": [True, True, True, True],
    "spreadcycle": [True, True, True, True], 
    "stealthchop": [True, True, True, True],
    "stallguard": [True, True, True, True],
    "stallguard_threshold": [64, 64, 64, 64]
}

class OSCClient:
    """Client OSC simple pour communiquer avec l'ESP32"""
    
    def __init__(self, ip, port):
        self.ip = ip
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    
    def _pad_string(self, s):
        """Padd une string pour OSC (multiple de 4)"""
        return s + b'\x00' * (4 - (len(s) % 4))
    
    def send_osc(self, address, *args):
        """Envoie un message OSC à l'ESP32"""
        try:
            # Vérifier et corriger les valeurs NaN
            clean_args = []
            for arg in args:
                if isinstance(arg, (int, float)):
                    if math.isnan(arg):
                        print(f"⚠️ NaN détecté dans OSC {address}, correction à 0: {arg}")
                        clean_args.append(0)
                    else:
                        clean_args.append(arg)
                else:
                    clean_args.append(arg)
            
            # Adresse OSC
            addr_bytes = self._pad_string(address.encode('utf-8'))
            
            # Types OSC
            type_tag = ',' + ''.join('i' if isinstance(arg, int) else 'f' for arg in clean_args)
            type_bytes = self._pad_string(type_tag.encode('utf-8'))
            
            # Arguments
            args_bytes = b''
            for arg in clean_args:
                if isinstance(arg, int):
                    args_bytes += struct.pack('>i', arg)
                elif isinstance(arg, float):
                    args_bytes += struct.pack('>f', arg)
            
            # Message complet
            message = addr_bytes + type_bytes + args_bytes
            
            self.sock.sendto(message, (self.ip, self.port))
            # Debug réduit pour éviter le spam
            if address != '/joystick' or not all(arg == 0 for arg in clean_args):
                print(f"OSC envoyé: {address} {clean_args}")
            return True
        except Exception as e:
            print(f"Erreur OSC: {e}")
            return False
    
    def close(self):
        self.sock.close()

def init_osc_client():
    """Initialise le client OSC"""
    global OSC_CLIENT
    OSC_CLIENT = OSCClient(ESP32_IP, ESP32_PORT)
    print(f"Client OSC initialisé: {ESP32_IP}:{ESP32_PORT}")

# Routes Flask
@app.route('/')
def index():
    """Page principale avec interface de contrôle"""
    return render_template('index.html', 
                         motor_positions=motor_positions,
                         motor_limits=motor_limits,
                         presets=presets,
                         motor_config=motor_config)

@app.route('/api/preset', methods=['POST'])
def send_preset():
    """Envoie un preset à l'ESP32"""
    data = request.json
    positions = data.get('positions', [0, 0, 0, 0])
    duration = data.get('duration', 5.0)
    
    if OSC_CLIENT:
        OSC_CLIENT.send_osc('/preset', *positions, duration)
        motor_positions[:] = positions
        return jsonify({"status": "success", "positions": positions})
    return jsonify({"status": "error", "message": "OSC client not initialized"})

@app.route('/api/joystick', methods=['POST'])
def send_joystick():
    """Contrôle temps réel via joystick"""
    data = request.json
    pan = data.get('pan', 0.0)
    tilt = data.get('tilt', 0.0)
    zoom = data.get('zoom', 0.0)
    slide = data.get('slide', 0.0)
    
    # Log des valeurs reçues
    print(f"🎮 Joystick reçu - PAN:{pan}, TILT:{tilt}, ZOOM:{zoom}, SLIDE:{slide}")
    
    # Valider les valeurs (éviter NaN)
    try:
        pan = float(pan)
        tilt = float(tilt)
        zoom = float(zoom)
        slide = float(slide)
        
        if not (pan == pan): pan = 0.0  # Check for NaN
        if not (tilt == tilt): tilt = 0.0
        if not (zoom == zoom): zoom = 0.0
        if not (slide == slide): slide = 0.0
    except (ValueError, TypeError):
        print(f"⚠️ Erreur validation joystick: {data}")
        pan = tilt = zoom = slide = 0.0
    
    # Ne pas envoyer si toutes les valeurs sont à 0 (éviter le spam)
    if all(val == 0.0 for val in [pan, tilt, zoom, slide]):
        print("⏭️ Joystick skipped (all zeros)")
        return jsonify({"status": "success", "message": "skipped (all zeros)"})
    
    if OSC_CLIENT:
        # Envoyer comme offsets joystick (-1 à +1)
        print(f"📡 Envoi OSC /joystick: PAN:{pan}, TILT:{tilt}, ZOOM:{zoom}, SLIDE:{slide}")
        OSC_CLIENT.send_osc('/joystick', pan, tilt, zoom, slide)
        return jsonify({"status": "success"})
    return jsonify({"status": "error", "message": "OSC client not initialized"})

@app.route('/api/jog', methods=['POST'])
def send_jog():
    """Ajustements fins"""
    data = request.json
    offsets = data.get('offsets', [0, 0, 0, 0])
    
    if OSC_CLIENT:
        OSC_CLIENT.send_osc('/jog', *offsets)
        return jsonify({"status": "success"})
    return jsonify({"status": "error", "message": "OSC client not initialized"})

@app.route('/api/limits/<axis>', methods=['POST'])
def set_limits(axis):
    """Configure les limites d'un axe"""
    data = request.json
    min_limit = data.get('min')
    max_limit = data.get('max')
    
    axis_map = {'pan': 0, 'tilt': 1, 'zoom': 2, 'slide': 3}
    if axis in axis_map:
        axis_idx = axis_map[axis]
        if OSC_CLIENT:
            OSC_CLIENT.send_osc(f'/limit/{axis}', min_limit, max_limit)
            motor_limits[axis_idx] = {"min": min_limit, "max": max_limit}
            return jsonify({"status": "success"})
    
    return jsonify({"status": "error", "message": "Invalid axis"})

@app.route('/api/config/<axis>/<param>', methods=['POST'])
def set_motor_config(axis, param):
    """Configure les paramètres moteur"""
    data = request.json
    value = data.get('value')
    
    axis_map = {'pan': 0, 'tilt': 1, 'zoom': 2, 'slide': 3}
    valid_params = ['current', 'microstep', 'maxspeed', 'maxaccel']
    
    if axis in axis_map and param in valid_params:
        axis_idx = axis_map[axis]
        if OSC_CLIENT:
            # Envoyer le message OSC
            OSC_CLIENT.send_osc(f'/config/{axis}/{param}', value)
            
            # Mettre à jour la configuration locale
            if param == 'current':
                motor_config['current'][axis_idx] = value
            elif param == 'microstep':
                motor_config['microsteps'][axis_idx] = value
            elif param == 'maxspeed':
                motor_config['speed'][axis_idx] = value
            elif param == 'maxaccel':
                motor_config['acceleration'][axis_idx] = value
            
            return jsonify({"status": "success"})
    
    return jsonify({"status": "error", "message": "Invalid axis or parameter"})

@app.route('/api/save', methods=['POST'])
def save_config():
    """Sauvegarde la configuration sur l'ESP32"""
    if OSC_CLIENT:
        OSC_CLIENT.send_osc('/save')
        return jsonify({"status": "success"})
    return jsonify({"status": "error", "message": "OSC client not initialized"})

@app.route('/api/load', methods=['POST'])
def load_config():
    """Charge la configuration depuis l'ESP32"""
    if OSC_CLIENT:
        OSC_CLIENT.send_osc('/load')
        return jsonify({"status": "success"})
    return jsonify({"status": "error", "message": "OSC client not initialized"})

@app.route('/api/home/slide', methods=['POST'])
def home_slide():
    """Homing manuel du slide"""
    if OSC_CLIENT:
        OSC_CLIENT.send_osc('/home/slide')
        return jsonify({"status": "success"})
    return jsonify({"status": "error", "message": "OSC client not initialized"})

@app.route('/api/presets', methods=['GET', 'POST', 'DELETE'])
def manage_presets():
    """Gestion des presets"""
    if request.method == 'GET':
        return jsonify(presets)
    
    elif request.method == 'POST':
        data = request.json
        name = data.get('name')
        positions = data.get('positions')
        duration = data.get('duration', 5.0)  # Durée par défaut
        
        if name and positions:
            # Ajouter la durée comme 5ème paramètre
            preset_data = positions + [duration]
            presets[name] = preset_data
            return jsonify({"status": "success", "presets": presets})
    
    elif request.method == 'DELETE':
        data = request.json
        name = data.get('name')
        
        if name and name in presets:
            # Ne pas supprimer les presets par défaut
            default_presets = ['home', 'wide', 'close', 'left', 'right']
            if name in default_presets:
                return jsonify({"status": "error", "message": "Cannot delete default preset"})
            
            del presets[name]
            return jsonify({"status": "success", "presets": presets})
        else:
            return jsonify({"status": "error", "message": "Preset not found"})
    
    return jsonify({"status": "error", "message": "Invalid data"})

@app.route('/api/status')
def get_status():
    """Retourne l'état actuel du système"""
    return jsonify({
        "motor_positions": motor_positions,
        "motor_limits": motor_limits,
        "motor_config": motor_config,
        "presets": presets,
        "osc_connected": OSC_CLIENT is not None,
        "esp32_ip": ESP32_IP,
        "esp32_port": ESP32_PORT
    })

@app.route('/api/esp32/status', methods=['POST'])
def get_esp32_status():
    """Demande le statut détaillé de l'ESP32"""
    if OSC_CLIENT:
        OSC_CLIENT.send_osc('/status')
        return jsonify({"status": "success", "message": "Status request sent to ESP32"})
    return jsonify({"status": "error", "message": "OSC client not initialized"})

@app.route('/api/config/batch', methods=['POST'])
def set_batch_config():
    """Configure plusieurs paramètres moteur en une fois"""
    data = request.json
    axis = data.get('axis')  # pan, tilt, zoom, slide
    config = data.get('config', {})  # dict avec current, microstep, maxspeed, maxaccel
    
    axis_map = {'pan': 0, 'tilt': 1, 'zoom': 2, 'slide': 3}
    
    if axis not in axis_map:
        return jsonify({"status": "error", "message": "Invalid axis"})
    
    if not OSC_CLIENT:
        return jsonify({"status": "error", "message": "OSC client not initialized"})
    
    axis_idx = axis_map[axis]
    results = []
    
    # Appliquer chaque paramètre
    for param, value in config.items():
        if param in ['current', 'microstep', 'maxspeed', 'maxaccel']:
            OSC_CLIENT.send_osc(f'/config/{axis}/{param}', value)
            
            # Mettre à jour la configuration locale
            if param == 'current':
                motor_config['current'][axis_idx] = value
            elif param == 'microstep':
                motor_config['microsteps'][axis_idx] = value
            elif param == 'maxspeed':
                motor_config['speed'][axis_idx] = value
            elif param == 'maxaccel':
                motor_config['acceleration'][axis_idx] = value
            
            results.append({"param": param, "value": value, "status": "success"})
    
    return jsonify({"status": "success", "results": results})

# === Endpoints TMC2209 ===

@app.route('/api/tmc/<axis>/<option>', methods=['POST'])
def set_tmc_option(axis, option):
    """Configure les options TMC2209 avancées"""
    data = request.json
    value = data.get('value')
    
    axis_map = {'pan': 0, 'tilt': 1, 'zoom': 2, 'slide': 3}
    valid_options = ['coolstep', 'spreadcycle', 'stealthchop', 'stallguard', 'stallguard_threshold']
    
    if axis not in axis_map or option not in valid_options:
        return jsonify({"status": "error", "message": "Invalid axis or option"})
    
    if not OSC_CLIENT:
        return jsonify({"status": "error", "message": "OSC client not initialized"})
    
    axis_idx = axis_map[axis]
    
    # Envoyer le message OSC
    OSC_CLIENT.send_osc(f'/tmc/{axis}/{option}', value)
    
    # Mettre à jour la configuration locale
    if option in motor_config:
        motor_config[option][axis_idx] = value
    
    return jsonify({"status": "success"})

@app.route('/api/tmc/batch', methods=['POST'])
def set_tmc_batch():
    """Configure plusieurs options TMC2209 en une fois"""
    data = request.json
    axis = data.get('axis')  # pan, tilt, zoom, slide
    options = data.get('options', {})  # dict avec les options TMC
    
    axis_map = {'pan': 0, 'tilt': 1, 'zoom': 2, 'slide': 3}
    valid_options = ['coolstep', 'spreadcycle', 'stealthchop', 'stallguard', 'stallguard_threshold']
    
    if axis not in axis_map:
        return jsonify({"status": "error", "message": "Invalid axis"})
    
    if not OSC_CLIENT:
        return jsonify({"status": "error", "message": "OSC client not initialized"})
    
    axis_idx = axis_map[axis]
    results = []
    
    # Appliquer chaque option
    for option, value in options.items():
        if option in valid_options:
            OSC_CLIENT.send_osc(f'/tmc/{axis}/{option}', value)
            
            # Mettre à jour la configuration locale
            if option in motor_config:
                motor_config[option][axis_idx] = value
            
            results.append({"option": option, "value": value, "status": "success"})
    
    return jsonify({"status": "success", "results": results})

# Initialisation
if __name__ == '__main__':
    # Créer le dossier templates s'il n'existe pas
    os.makedirs('templates', exist_ok=True)
    os.makedirs('static', exist_ok=True)
    
    # Initialiser le client OSC
    init_osc_client()
    
    print("🎬 SliderRoo Controller démarré")
    print(f"📡 Communication OSC: {ESP32_IP}:{ESP32_PORT}")
    print("🌐 Interface web: http://localhost:8080")
    
    app.run(debug=True, host='0.0.0.0', port=8080)
