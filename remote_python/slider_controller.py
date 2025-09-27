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

app = Flask(__name__)

# Configuration OSC
ESP32_IP = "192.168.1.100"  # À modifier selon votre réseau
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
    "speed": [15000, 15000, 15000, 15000],
    "acceleration": [10000, 10000, 10000, 10000]
}

class OSCClient:
    """Client OSC simple pour communiquer avec l'ESP32"""
    
    def __init__(self, ip, port):
        self.ip = ip
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    
    def send_osc(self, address, *args):
        """Envoie un message OSC à l'ESP32"""
        try:
            # Format OSC simple : adresse + types + valeurs
            message = address.encode('utf-8')
            for arg in args:
                if isinstance(arg, int):
                    message += b'\x00\x00\x00\x00,i' + arg.to_bytes(4, 'big')
                elif isinstance(arg, float):
                    message += b'\x00\x00\x00\x00,f' + arg.to_bytes(4, 'big')
            
            self.sock.sendto(message, (self.ip, self.port))
            print(f"OSC envoyé: {address} {args}")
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
    offsets = data.get('offsets', [0, 0, 0, 0])
    
    if OSC_CLIENT:
        OSC_CLIENT.send_osc('/joystick', *offsets)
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
    if axis in axis_map and param in ['current', 'microstep']:
        axis_idx = axis_map[axis]
        if OSC_CLIENT:
            OSC_CLIENT.send_osc(f'/config/{axis}/{param}', value)
            if param == 'current':
                motor_config['current'][axis_idx] = value
            elif param == 'microstep':
                motor_config['microsteps'][axis_idx] = value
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
