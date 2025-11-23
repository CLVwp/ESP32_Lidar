// ESP32 Lidar LD06 - Architecture Multithread Core 0/1
// Compatible avec LD06 (PWM/Data) sur ESP32 Standard

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <HTTPClient.h> // Ajout pour envoyer des commandes au Rover
#include <ArduinoJson.h>
#include <HardwareSerial.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

// ============================================
// CONFIGURATION WIFI (DHCP)
// ============================================
const char* ssid = "RoArm";
const char* password = "12345678";

// IP du Rover pour l'arrêt d'urgence
const char* roverIP = "192.168.4.1"; 

// Variable globale pour l'état d'urgence
bool emergencyStopActive = false;
unsigned long lastEmergencySend = 0;

// ============================================
// CONFIGURATION LIDAR & HARDWARE
// ============================================
#define LIDAR_RX_PIN 16  // Data (TX du Lidar)
#define LIDAR_CTL_PIN 17 // PWM (Control du Lidar)

#define LIDAR_BAUDRATE 230400
#define LIDAR_PWM_FREQ 50000 
#define LIDAR_PWM_DUTY 120   // Augmenté légèrement pour assurer la vitesse

// Gestion des tâches
TaskHandle_t TaskLidarHandle;
TaskHandle_t TaskWebHandle;

// ============================================
// STRUCTURES
// ============================================
struct LidarPoint {
  float angle;
  uint16_t distance;
  uint8_t quality;
  bool valid;
  unsigned long lastUpdate; // Pour le timeout
};

// Structure paquet LD06 (Identique Datasheet)
struct __attribute__((packed)) LidarPacket {
  uint8_t header;         
  uint8_t ver_len;        
  uint16_t speed;         
  uint16_t start_angle;   
  uint8_t data[36];       
  uint16_t end_angle;     
  uint16_t timestamp;     
  uint8_t crc8;           
};

// ============================================
// VARIABLES GLOBALES
// ============================================
HardwareSerial lidarSerial(2);
WebServer server(80);
WebSocketsServer webSocket = WebSocketsServer(81);
SemaphoreHandle_t pointsMutex;

// Buffer circulaire naturel (0-359 degrés)
LidarPoint points[360]; 

uint8_t serialBuffer[1024];
int bufferIndex = 0;
unsigned long totalPacketsProcessed = 0;

// Table CRC8 (Identique Datasheet/Python)
static const uint8_t CrcTable[256] = {
    0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae, 0xf2, 0xbf, 0x68, 0x25, 0x8b, 0xc6, 0x11, 0x5c,
    0xa9, 0xe4, 0x33, 0x7e, 0xd0, 0x9d, 0x4a, 0x07, 0x5b, 0x16, 0xc1, 0x8c, 0x22, 0x6f, 0xb8, 0xf5,
    0x1f, 0x52, 0x85, 0xc8, 0x66, 0x2b, 0xfc, 0xb1, 0xed, 0xa0, 0x77, 0x3a, 0x94, 0xd9, 0x0e, 0x43,
    0xb6, 0xfb, 0x2c, 0x61, 0xcf, 0x82, 0x55, 0x18, 0x44, 0x09, 0xde, 0x93, 0x3d, 0x70, 0xa7, 0xea,
    0x3e, 0x73, 0xa4, 0xe9, 0x47, 0x0a, 0xdd, 0x90, 0xcc, 0x81, 0x56, 0x1b, 0xb5, 0xf8, 0x2f, 0x62,
    0x97, 0xda, 0x0d, 0x40, 0xee, 0xa3, 0x74, 0x39, 0x65, 0x28, 0xff, 0xb2, 0x1c, 0x51, 0x86, 0xcb,
    0x21, 0x6c, 0xbb, 0xf6, 0x58, 0x15, 0xc2, 0x8f, 0xd3, 0x9e, 0x49, 0x04, 0xaa, 0xe7, 0x30, 0x7d,
    0x88, 0xc5, 0x12, 0x5f, 0xf1, 0xbc, 0x6b, 0x26, 0x7a, 0x37, 0xe0, 0xad, 0x03, 0x4e, 0x99, 0xd4,
    0x7c, 0x31, 0xe6, 0xab, 0x05, 0x48, 0x9f, 0xd2, 0x8e, 0xc3, 0x14, 0x59, 0xf7, 0xba, 0x6d, 0x20,
    0xd5, 0x98, 0x4f, 0x02, 0xac, 0xe1, 0x36, 0x7b, 0x27, 0x6a, 0xbd, 0xf0, 0x5e, 0x13, 0xc4, 0x89,
    0x63, 0x2e, 0xf9, 0xb4, 0x1a, 0x57, 0x80, 0xcd, 0x91, 0xdc, 0x0b, 0x46, 0xe8, 0xa5, 0x72, 0x3f,
    0xca, 0x87, 0x50, 0x1d, 0xb3, 0xfe, 0x29, 0x64, 0x38, 0x75, 0xa2, 0xef, 0x41, 0x0c, 0xdb, 0x96,
    0x42, 0x0f, 0xd8, 0x95, 0x3b, 0x76, 0xa1, 0xec, 0xb0, 0xfd, 0x2a, 0x67, 0xc9, 0x84, 0x53, 0x1e,
    0xeb, 0xa6, 0x71, 0x3c, 0x92, 0xdf, 0x08, 0x45, 0x19, 0x54, 0x83, 0xce, 0x60, 0x2d, 0xfa, 0xb7,
    0x5d, 0x10, 0xc7, 0x8a, 0x24, 0x69, 0xbe, 0xf3, 0xaf, 0xe2, 0x35, 0x78, 0xd6, 0x9b, 0x4c, 0x01,
    0xf4, 0xb9, 0x6e, 0x23, 0x8d, 0xc0, 0x17, 0x5a, 0x06, 0x4b, 0x9c, 0xd1, 0x7f, 0x32, 0xe5, 0xa8
};

// ============================================
// INTERFACE WEB (HTML/JS/CSS)
// ============================================
const char* htmlPage = R"(
<!DOCTYPE html>
<html lang="fr">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
    <title>LD06 Radar 360°</title>
    <style>
        body { margin: 0; background: #020617; color: #e2e8f0; font-family: sans-serif; overflow: hidden; height: 100vh; display: flex; flex-direction: column; transition: border 0.2s; }
        
        #header { 
            background: rgba(15, 23, 42, 0.9); 
            padding: 10px 15px; 
            display: flex; 
            justify-content: space-between; 
            align-items: center; 
            border-bottom: 1px solid #334155;
            z-index: 10;
        }
        
        .status-dot { height: 10px; width: 10px; background: #ef4444; border-radius: 50%; display: inline-block; margin-right: 5px; }
        .connected { background: #22c55e; box-shadow: 0 0 10px #22c55e; }
        
        #main { flex: 1; position: relative; display: flex; justify-content: center; align-items: center; background: #000; }
        canvas { max-width: 100%; max-height: 100%; }
        
        #controls {
            position: absolute;
            bottom: 20px;
            left: 50%;
            transform: translateX(-50%);
            background: rgba(15, 23, 42, 0.95);
            padding: 15px 25px;
            border-radius: 30px;
            display: flex;
            flex-direction: column;
            align-items: center;
            gap: 10px;
            border: 1px solid #334155;
            backdrop-filter: blur(5px);
            width: 80%;
            max-width: 400px;
        }

        .control-group { width: 100%; display: flex; align-items: center; gap: 15px; }
        label { white-space: nowrap; font-weight: bold; color: #38bdf8; min-width: 60px; }
        
        input[type=range] {
            width: 100%;
            height: 6px;
            background: #334155;
            border-radius: 5px;
            outline: none;
            -webkit-appearance: none;
        }
        
        input[type=range]::-webkit-slider-thumb {
            -webkit-appearance: none;
            width: 20px;
            height: 20px;
            border-radius: 50%;
            background: #38bdf8;
            cursor: pointer;
            box-shadow: 0 0 10px rgba(56, 189, 248, 0.5);
        }

        .stats-overlay {
            position: absolute;
            top: 10px;
            left: 10px;
            font-family: monospace;
            font-size: 12px;
            color: #64748b;
            pointer-events: none;
        }
    </style>
</head>
<body>
    <div id="header">
        <div style="font-weight: bold; color: #fff;">LD06 RADAR</div>
        <div style="display: flex; align-items: center;">
            <div id="ws-dot" class="status-dot"></div>
            <span id="ws-text" style="font-size: 12px;">Déconnecté</span>
        </div>
    </div>
    
    <div id="main">
        <canvas id="radar"></canvas>
        <div class="stats-overlay">
            PTS: <span id="pt-count">0</span><br>
            FPS: <span id="fps-count">0</span>
        </div>
        
        <div id="controls">
            <div class="control-group">
                <label>Zoom</label>
                <input type="range" id="range-slider" min="1" max="12" value="6" step="0.5">
                <span id="range-val" style="width: 40px; text-align: right;">6m</span>
            </div>
        </div>
    </div>

    <script>
        const canvas = document.getElementById('radar');
        const ctx = canvas.getContext('2d');
        const rangeSlider = document.getElementById('range-slider');
        const rangeVal = document.getElementById('range-val');
        
        let maxDist = 6000; // 6m par défaut
        let points = [];
        let frames = 0;
        let lastTime = performance.now();

        // Gestionnaire du Slider
        rangeSlider.oninput = function() {
            maxDist = this.value * 1000;
            rangeVal.textContent = this.value + 'm';
        }

        function resize() {
            const s = Math.min(window.innerWidth, window.innerHeight - 120); // -120 pour header/controls
            canvas.width = s;
            canvas.height = s;
        }
        window.onresize = resize;
        resize();

        // WebSocket
        function connect() {
            const ws = new WebSocket('ws://' + window.location.hostname + ':81');
            
            ws.onopen = () => {
                document.getElementById('ws-dot').classList.add('connected');
                document.getElementById('ws-text').textContent = "En ligne";
            };
            
            ws.onclose = () => {
                document.getElementById('ws-dot').classList.remove('connected');
                document.getElementById('ws-text').textContent = "Reconnexion...";
                setTimeout(connect, 1000);
            };

            ws.onmessage = (e) => {
                try {
                    const data = JSON.parse(e.data);
                    
                    // Gestion Alerte Stop
                    if(data.emergency) {
                        document.body.style.border = "5px solid red";
                        document.getElementById('ws-text').textContent = "⚠️ STOP OBSTACLE";
                        document.getElementById('ws-text').style.color = "red";
                    } else {
                        document.body.style.border = "none";
                        document.getElementById('ws-text').textContent = "En ligne";
                        document.getElementById('ws-text').style.color = "#e2e8f0";
                    }

                    if(data.points) processPoints(data.points);
                } catch(err) {}
            };
        }

        function processPoints(raw) {
            // Reçoit [angle, dist, angle, dist, ...] (Optimisé)
            let newPoints = [];
            for(let i=0; i<raw.length; i+=2) {
                // On ne reçoit que les points valides
                newPoints.push({
                    a: raw[i],     // Angle
                    d: raw[i+1]    // Distance
                });
            }
            points = newPoints;
            document.getElementById('pt-count').innerText = points.length;
        }

        function draw() {
            // FPS
            frames++;
            const now = performance.now();
            if(now - lastTime >= 1000) {
                document.getElementById('fps-count').innerText = frames;
                frames = 0;
                lastTime = now;
            }

            const w = canvas.width;
            const h = canvas.height;
            const cx = w/2;
            const cy = h/2;
            const scale = (w/2) / maxDist; // px par mm

            // Effacer
            ctx.fillStyle = 'black';
            ctx.fillRect(0, 0, w, h);

            // Grille
            ctx.strokeStyle = '#1e293b';
            ctx.lineWidth = 1;
            ctx.beginPath();
            
            // Cercles (tous les mètres)
            const step = 1000; // 1m
            for(let d=step; d<=maxDist; d+=step) {
                const r = d * scale;
                ctx.moveTo(cx + r, cy);
                ctx.arc(cx, cy, r, 0, Math.PI*2);
            }
            
            // Lignes radiales
            for(let a=0; a<360; a+=45) {
                const rad = a * Math.PI/180;
                ctx.moveTo(cx, cy);
                ctx.lineTo(cx + Math.cos(rad)*w, cy + Math.sin(rad)*w);
            }
            ctx.stroke();
            
            // Zone de sécurité (Arc rouge devant)
            // 0.5m = 500mm
            const safeR = 500 * scale;
            ctx.beginPath();
            ctx.strokeStyle = 'rgba(239, 68, 68, 0.5)'; // Rouge semi-transparent
            ctx.lineWidth = 2;
            // Arc de -30° (330°) à +30° (30°)
            ctx.arc(cx, cy, safeR, -Math.PI/2 - Math.PI/6, -Math.PI/2 + Math.PI/6);
            ctx.stroke();
            
            // Lignes cone sécurité
            ctx.beginPath();
            ctx.moveTo(cx, cy);
            ctx.lineTo(cx + Math.cos(-Math.PI/2 - Math.PI/6)*safeR, cy + Math.sin(-Math.PI/2 - Math.PI/6)*safeR);
            ctx.moveTo(cx, cy);
            ctx.lineTo(cx + Math.cos(-Math.PI/2 + Math.PI/6)*safeR, cy + Math.sin(-Math.PI/2 + Math.PI/6)*safeR);
            ctx.stroke();

            // Points Lidar
            ctx.fillStyle = '#22d3ee'; // Cyan
            
            for(let p of points) {
                if(p.d > maxDist) continue;

                // Rotation -90 pour avoir 0° en haut
                const rad = (p.a - 90) * Math.PI/180;
                const r = p.d * scale;
                
                const x = cx + Math.cos(rad) * r;
                const y = cy + Math.sin(rad) * r;

                // Dessin du point (taille fixe pour netteté)
                ctx.beginPath();
                ctx.arc(x, y, 2, 0, Math.PI*2);
                ctx.fill();
            }

            // Robot au centre
            ctx.fillStyle = '#ef4444';
            ctx.beginPath();
            ctx.arc(cx, cy, 5, 0, Math.PI*2);
            ctx.fill();
            
            // Direction avant (flèche)
            ctx.strokeStyle = '#ef4444';
            ctx.lineWidth = 2;
            ctx.beginPath();
            ctx.moveTo(cx, cy);
            ctx.lineTo(cx, cy - 20);
            ctx.stroke();

            requestAnimationFrame(draw);
        }

        connect();
        draw();
    </script>
</body>
</html>
)";

// ============================================
// LOGIQUE METIER
// ============================================

// Calcul CRC8 (Polynôme 0x4D)
uint8_t calculateCRC8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    crc = CrcTable[crc ^ data[i]];
  }
  return crc;
}

void processLidarPacket(const uint8_t *data) {
  LidarPacket *pkt = (LidarPacket *)data;

  if (calculateCRC8(data, 46) != pkt->crc8) return; // Erreur CRC

  // Extraction (Math identique au Python)
  float startAngle = pkt->start_angle / 100.0f;
  float endAngle = pkt->end_angle / 100.0f;
  
  // Normalisation
  if (startAngle >= 360.0f) startAngle -= 360.0f;
  if (endAngle >= 360.0f) endAngle -= 360.0f;

  // Calcul du pas (Step)
  float angleStep;
  if (endAngle >= startAngle) {
    angleStep = (endAngle - startAngle) / 12.0f;
  } else {
    angleStep = (360.0f + endAngle - startAngle) / 12.0f;
  }

  // Verrouillage Mutex (Protection Thread)
  if (xSemaphoreTake(pointsMutex, 5) == pdTRUE) {
    unsigned long now = millis();
    totalPacketsProcessed++;

    for (int i = 0; i < 12; i++) {
      uint16_t dist = (pkt->data[i * 3 + 1] << 8) | pkt->data[i * 3];
      
      if (dist > 0) {
        float angle = startAngle + (angleStep * i);
        if (angle >= 360.0f) angle -= 360.0f;
        
        // Mapping direct dans le tableau [0..359]
        int idx = (int)(angle + 0.5f) % 360;
        
        points[idx].angle = angle;
        points[idx].distance = dist;
        points[idx].quality = pkt->data[i * 3 + 2];
        points[idx].valid = true;
        points[idx].lastUpdate = now;
      }
    }
    xSemaphoreGive(pointsMutex);
  }
}

void readLidarData() {
  // Synchro sur header 0x54
  if (bufferIndex == 0) {
    while (lidarSerial.available()) {
      if (lidarSerial.read() == 0x54) {
        serialBuffer[0] = 0x54;
        bufferIndex = 1;
        break;
      }
    }
  }

  // Lecture du reste du paquet
  while (lidarSerial.available() && bufferIndex < 47) {
    serialBuffer[bufferIndex++] = lidarSerial.read();
  }

  // Traitement si complet
  if (bufferIndex == 47) {
    processLidarPacket(serialBuffer);
    bufferIndex = 0;
  }
}

// ============================================
// TASKS FREERTOS
// ============================================

// Core 0: Lidar (Priorité Haute)
void lidarTask(void *parameter) {
  while (true) {
    // Lit tout ce qui est disponible pour vider le buffer hardware
    unsigned long start = millis();
    while (lidarSerial.available() && (millis() - start < 10)) {
      readLidarData();
    }
    vTaskDelay(1); // Yield minimal
  }
}

// Fonction pour envoyer le STOP d'urgence
void sendEmergencyStop() {
  if (WiFi.status() == WL_CONNECTED) {
    WiFiClient client;
    HTTPClient http;
    
    // Commande JSON STOP: {"T":1,"L":0,"R":0} -> URL Encoded: %7B%22T%22%3A1%2C%22L%22%3A0%2C%22R%22%3A0%7D
    String url = "http://";
    url += roverIP;
    url += "/js?json=%7B%22T%22%3A1%2C%22L%22%3A0%2C%22R%22%3A0%7D";
    
    http.begin(client, url);
    http.setTimeout(100); // Timeout très court pour ne pas bloquer
    http.GET();
    http.end();
    // Serial.println("!!! STOP D'URGENCE ENVOYÉ !!!");
  }
}

// Core 1: WebSocket (Priorité Basse)
void websocketTask(void *parameter) {
  static unsigned long lastSend = 0;
  static DynamicJsonDocument doc(20000); 

  while (true) {
    webSocket.loop();
    
    unsigned long now = millis();
    
    bool obstacleDetected = false;
    int obstacleCount = 0;

    // Nettoyage et ANALYSE D'OBSTACLE
    if (now % 50 == 0) { // Check rapide (20Hz)
        if (xSemaphoreTake(pointsMutex, 50) == pdTRUE) {
            for(int i=0; i<360; i++) {
                // 1. Nettoyage
                if (now - points[i].lastUpdate > 2000) { 
                    points[i].valid = false;
                }

                // 2. Détection Obstacle (Zone de sécurité)
                // Angle: De 330° (-30°) à 360° OU de 0° à 30° (+30°) -> Cône de 60° devant
                // Distance: < 500mm (0.5m)
                if (points[i].valid) {
                    bool inFront = (points[i].angle > 330 || points[i].angle < 30);
                    if (inFront && points[i].distance > 0 && points[i].distance < 500) {
                        obstacleCount++;
                    }
                }
            }
            xSemaphoreGive(pointsMutex);
        }

        // Si plus de 5 points détectés (pour éviter le bruit), on active l'urgence
        if (obstacleCount > 5) {
            emergencyStopActive = true;
            // Envoi du STOP toutes les 50ms pour écraser les commandes d'avance
            if (now - lastEmergencySend > 50) {
                sendEmergencyStop();
                lastEmergencySend = now;
            }
        } else {
            emergencyStopActive = false;
        }
    }

    // Envoi Client (20 FPS pour plus de fluidité, paquet allégé)
    if (now - lastSend > 50 && webSocket.connectedClients() > 0) {
      doc.clear(); 
      JsonArray pts = doc.createNestedArray("points");
      
      // On ajoute l'info d'urgence dans le JSON
      doc["emergency"] = emergencyStopActive; 
      
      if (xSemaphoreTake(pointsMutex, 50) == pdTRUE) {
        for (int i = 0; i < 360; i++) {
          if (points[i].valid) {
            // Format ultra-compact: [Angle, Dist, Angle, Dist...]
            pts.add((int)points[i].angle);
            pts.add(points[i].distance);
          }
        }
        xSemaphoreGive(pointsMutex);
      }
      
      String output;
      serializeJson(doc, output);
      webSocket.broadcastTXT(output);
      lastSend = now;
    }
    vTaskDelay(5); // Pause plus courte pour plus de réactivité
  }
}

// ============================================
// MAIN SETUP & LOOP
// ============================================
void setup() {
  Serial.begin(115200);
  
  // LED Debug
  pinMode(2, OUTPUT);
  digitalWrite(2, LOW);

  // Lidar UART
  lidarSerial.begin(LIDAR_BAUDRATE, SERIAL_8N1, LIDAR_RX_PIN, -1);
  lidarSerial.setRxBufferSize(2048); // Grand buffer RX

  // PWM Control
  ledcSetup(0, LIDAR_PWM_FREQ, 8);
  ledcAttachPin(LIDAR_CTL_PIN, 0);
  ledcWrite(0, LIDAR_PWM_DUTY);

  // WiFi
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connexion WiFi...");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nIP: " + WiFi.localIP().toString());

  // WebServer
  server.on("/", []() {
    digitalWrite(2, HIGH);
    server.send(200, "text/html", htmlPage);
    digitalWrite(2, LOW);
  });
  server.begin();

  // WebSocket
  webSocket.begin();

  // Mutex & Tasks
  pointsMutex = xSemaphoreCreateMutex();
  
  // TASK LIDAR -> CORE 0, PRIORITY 3
  xTaskCreatePinnedToCore(lidarTask, "Lidar", 4096, NULL, 3, &TaskLidarHandle, 0);
  
  // TASK WEB -> CORE 1, PRIORITY 1
  xTaskCreatePinnedToCore(websocketTask, "Web", 8192, NULL, 1, &TaskWebHandle, 1);
}

void loop() {
  // Le WebServer d'Arduino DOIT tourner dans le loop principal (Core 1 par défaut)
  server.handleClient();
  delay(10);
}
