#include <WiFi.h>
#include <WebServer.h>

// --- Wi-Fi Credentials ---
const char* ssid = "ESP32_Robot_AP";
const char* password = "password123";

WebServer server(80); 

// --- Define Pins for Ultrasonic Sensor ---
const int trigPin = 5;
const int echoPin = 18;

// --- Define Pins for L298N Motor Driver ---
const int in1 = 19; // Left motor forward
const int in2 = 21; // Left motor backward
const int in3 = 22; // Right motor forward
const int in4 = 23; // Right motor backward

// --- Control State Variables ---
// 0 = MANUAL Control, 1 = AUTO Obstacle Avoidance, 2 = BEHAVIORAL CLONING (AI Mode)
int currentMode = 1; 

// Non-blocking state machine variables for Obstacle Safety Override
unsigned long obstacleTimer = 0;
int overrideState = 0; // 0: Normal, 1: Stopping, 2: Backing up, 3: Turning

// --- FUNCTION PROTOTYPES (Fixes scope/declaration errors) ---
void handleCommand();
long getDistance();
void moveForward();
void moveBackward();
void turnRight();
void turnLeft();
void stopCar();

// HTML Dashboard Interface with Video Stream and Enhanced Mode Switch
const char webPage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>ESP32 Advanced Robot Controller</title>
  <style>
    body { font-family: Arial, sans-serif; text-align: center; background-color: #f4f4f9; margin: 0; padding: 15px; }
    h1 { color: #333; font-size: 22px; }
    .btn { background-color: #007BFF; color: white; border: none; padding: 12px 20px; font-size: 16px; margin: 6px; cursor: pointer; border-radius: 8px; box-shadow: 0 4px #999; }
    .btn:active { background-color: #0056b3; box-shadow: 0 2px #666; transform: translateY(2px); }
    .mode-btn { background-color: #17a2b8; font-weight: bold; }
    .stop-btn { background-color: #dc3545; }
    .container { max-width: 420px; margin: auto; background: white; padding: 15px; border-radius: 12px; box-shadow: 0px 0px 10px rgba(0,0,0,0.1); }
    #status { font-size: 16px; font-weight: bold; margin-bottom: 10px; color: #333; background: #e9ecef; padding: 8px; border-radius: 5px; }
    .pad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; max-width: 260px; margin: auto; }
    .pad button { width: 100%; height: 55px; font-size: 18px; }
    .video-container { margin-bottom: 15px; background: #000; border-radius: 8px; overflow: hidden; height: 180px; display: flex; align-items: center; justify-content: center; color: white; }
    img { width: 100%; height: auto; }
  </style>
</head>
<body>
  <div class="container">
    <h1>System Architecture Dashboard</h1>
    
    <!-- Live Camera / Autonomous Visualization Feed -->
    <div class="video-container" id="videoBox">
      <span id="videoPlaceholder">Live Camera / Telemetry Feed</span>
    </div>

    <div id="status">Mode: Loading...</div>
    
    <!-- Mode Switcher (Manual / Auto / Behavioral Cloning AI) -->
    <button class="btn mode-btn" onclick="sendCommand('next_mode')">Switch Control Mode</button>
    <hr>
    
    <!-- Manual Drive Pad -->
    <h3>Manual Drive & Override Pad</h3>
    <div class="pad">
      <div></div>
      <button class="btn" onclick="sendCommand('forward')">&#9650;</button>
      <div></div>
      <button class="btn" onclick="sendCommand('left')">&#9664;</button>
      <button class="btn stop-btn" onclick="sendCommand('stop')">&#9632;</button>
      <button class="btn" onclick="sendCommand('right')">&#9658;</button>
      <div></div>
      <button class="btn" onclick="sendCommand('backward')">&#9660;</button>
      <div></div>
    </div>
  </div>

  <script>
    function sendCommand(cmd) {
      fetch('/cmd?action=' + cmd)
        .then(response => response.text())
        .then(data => {
          document.getElementById('status').innerText = data;
        });
    }

    // Periodically fetch status and telemetry
    setInterval(() => {
      fetch('/status')
        .then(res => res.text())
        .then(data => {
          document.getElementById('status').innerText = data;
        });
    }, 1000);
  </script>
</body>
</html>
)rawliteral";

void setup() {
  Serial.begin(115200);

  // Initialize motor and sensor pins
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  // Set up Wi-Fi Access Point
  WiFi.softAP(ssid, password);
  Serial.println();
  Serial.print("Access Point Started. IP Address: ");
  Serial.println(WiFi.softAPIP());

  // Define Web Server Routes
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", webPage);
  });

  server.on("/cmd", HTTP_GET, handleCommand);
  server.on("/status", HTTP_GET, []() {
    String stateStr = "";
    if (currentMode == 0) stateStr = "Mode: MANUAL Control";
    else if (currentMode == 1) stateStr = "Mode: AUTO (Obstacle Avoidance + Safety Override)";
    else if (currentMode == 2) stateStr = "Mode: BEHAVIORAL CLONING (AI Model Active)";
    
    long dist = getDistance();
    stateStr += " | Dist: " + String(dist) + "cm";
    server.send(200, "text/plain", stateStr);
  });

  server.begin();
  Serial.println("HTTP server started");
}

void loop() {
  server.handleClient(); // Handle incoming web requests

  // --- Mode 1: Autonomous Obstacle Avoidance & Safety Override ---
  if (currentMode == 1) {
    long distance = getDistance();

    // Non-blocking override state machine
    unsigned long currentMillis = millis();

    if (overrideState == 0) {
      if (distance > 0 && distance < 25) {
        // Obstacle detected! Trigger Safety Override Sequence
        stopCar();
        obstacleTimer = currentMillis;
        overrideState = 1; // Start stopping phase
      } else {
        moveForward();
      }
    } 
    else if (overrideState == 1) { // Stop phase
      stopCar();
      if (currentMillis - obstacleTimer >= 300) {
        obstacleTimer = currentMillis;
        overrideState = 2; // Move to backup phase
      }
    } 
    else if (overrideState == 2) { // Backward phase
      moveBackward();
      if (currentMillis - obstacleTimer >= 500) {
        obstacleTimer = currentMillis;
        overrideState = 3; // Move to turn phase
      }
    } 
    else if (overrideState == 3) { // Turn right phase
      turnRight();
      if (currentMillis - obstacleTimer >= 600) {
        stopCar();
        overrideState = 0; // Return to normal autonomous forward driving
      }
    }
  } 
  // --- Mode 2: Behavioral Cloning / AI Inference Simulation ---
  else if (currentMode == 2) {
    stopCar(); 
  }
}

// Handle incoming commands from the web dashboard
void handleCommand() {
  String action = server.arg("action");

  if (action == "next_mode") {
    currentMode = (currentMode + 1) % 3; // Cycles through 0, 1, 2
    stopCar();
    overrideState = 0;
  } else if (currentMode == 0) {
    // Manual control actions only allowed in Manual Mode
    if (action == "forward") moveForward();
    else if (action == "backward") moveBackward();
    else if (action == "left") turnLeft();
    else if (action == "right") turnRight();
    else if (action == "stop") stopCar();
  }

  String reply = "";
  if (currentMode == 0) reply = "Mode: MANUAL Control";
  else if (currentMode == 1) reply = "Mode: AUTO (Obstacle Avoidance + Safety Override)";
  else if (currentMode == 2) reply = "Mode: BEHAVIORAL CLONING (AI Model Active)";
  
  server.send(200, "text/plain", reply);
}

long getDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  
  long duration = pulseIn(echoPin, HIGH, 20000); 
  long cm = duration * 0.034 / 2;
  return cm;
}

void moveForward() {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void moveBackward() {
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}

void turnRight() {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}

void turnLeft() {
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void stopCar() {
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
}
