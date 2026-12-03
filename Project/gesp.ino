#include "esp_camera.h"
#include <WiFi.h>

// Select camera model
#define CAMERA_MODEL_AI_THINKER // Has PSRAM
#include "camera_pins.h"
#define port 5005       // line follower laptop script sends CTE here
#define CMD_PORT 5006   // ball_detect sends "DELIVER:3,7" here; forwarded to the Arduino

const char *ssid_STA = "ENGR100-400";      // Enter the router name
const char *password_STA = "notapwd777";   // Enter the router password

IPAddress local_IP(192, 168, 50, 217); // Set the IP address of ESP32 itself
IPAddress gateway(192, 168, 50, 1);    // Gateway for this device is the AP/Object Detection ESP32's IP Address
IPAddress subnet(255, 255, 255, 0);

WiFiServer server(port);
WiFiServer cmdServer(CMD_PORT);
WiFiClient lineClient;   // line-following laptop script
WiFiClient cmdClient;    // ball_detect script
bool lineWasConnected = false;
bool deliveringStop = false;

// Lines coming back from the Arduino (e.g. "DONE") are relayed to ball_detect
char arduinoBuf[96];
size_t arduinoLen = 0;

void startCameraServer(); // keep your camera HTTP server definition linked in your sketch

// define PID control constants
#define K_P 0.50
#define K_I 0.00
#define K_D 0.00
#define BASE_SPEED 100
#define TOP_SPEED 255
#define INFLECTION_POINT 30.0

float integralTerm = 0.0f;
float lastError = 0.0f;
unsigned long lastPidMs = 0;

void resetPid() {
  integralTerm = 0.0f;
  lastError = 0.0f;
  lastPidMs = 0;
}

void cameraServerSetup() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  // Use QVGA resolution for higher frame rate and lower memory usage
  config.frame_size = FRAMESIZE_QVGA;
  config.jpeg_quality = 12;
  config.fb_count = 1;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  // Use PSRAM if available
  if (psramFound()) {
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  // Camera init
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return;
  }
  Serial.println("Camera initialized successfully.");

  // Drop down frame size for higher initial frame rate
  sensor_t *s = esp_camera_sensor_get();
  s->set_framesize(s, FRAMESIZE_QVGA);
  s->set_vflip(s, 0);        // 1-Upside down, 0-No operation
  s->set_hmirror(s, 0);      // 1-Reverse left and right, 0-No operation
}

void WiFiSetup() {
  Serial.println("Connecting as station with static IP...");
  WiFi.disconnect();
  WiFi.mode(WIFI_STA);
  Serial.println(WiFi.config(local_IP, gateway, subnet) ? "Ready" : "Failed!");
  WiFi.begin(ssid_STA, password_STA);

  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("");
  Serial.println("WiFi connected.");

  Serial.print("Station IP address = ");
  Serial.println(WiFi.localIP());

  Serial.print("MAC address = ");
  Serial.println(WiFi.macAddress());

  server.begin(port);
  cmdServer.begin(CMD_PORT);
  WiFi.setAutoReconnect(true);
}

float pid_control(float error, float dt) {
  integralTerm += error * dt;
  float derivative = (error - lastError) / dt;
  float output = K_P * error + K_I * integralTerm + derivative * K_D;

  lastError = error;
  return output;
}

char determine_direction(float cte) {
  if (cte >= INFLECTION_POINT) {
    return 'a'; // turn left
  } else if (cte <= -INFLECTION_POINT) {
    return 'd'; // turn right
  } else {
    return 'w'; // go forward
  }
}

// ---------- Accept new connections (a new one replaces the old) ----------
void acceptClients() {
  WiFiClient c = server.available();
  if (c) {
    if (lineClient) lineClient.stop();
    lineClient = c;
    lineWasConnected = true;
    resetPid();
    Serial.println("Line client connected.");
  }
  WiFiClient d = cmdServer.available();
  if (d) {
    if (cmdClient) cmdClient.stop();
    cmdClient = d;
    Serial.println("Delivery client connected.");
  }
}

// ---------- Line follower: CTE in, PID command out ----------
void handleLineClient() {
  if (lineClient && lineClient.connected()) {
    while (lineClient.available()) {
      String raw_input = lineClient.readStringUntil('\n');
      raw_input.trim();
      if (raw_input.length() == 0) continue;

      if (deliveringStop) continue; // ignore drive commands while dispensing

      if (raw_input == "STOP") {
        resetPid();
        Serial.println(raw_input); // send STOP command to the Arduino
        continue;
      }

      float cte = raw_input.toFloat();
      unsigned long now = millis();
      float dt = (lastPidMs == 0) ? 0.20f : constrain((now - lastPidMs) / 1000.0f, 0.02f, 0.50f);
      lastPidMs = now;

      float left_factor = 1.0f;  // if robot leans right, increase left factor
      float right_factor = 1.0f; // if robot leans left, increase right factor

      float speed_correction = pid_control(cte, dt);
      float left_side_speed = constrain(BASE_SPEED - speed_correction * left_factor, 0.0f, (float)TOP_SPEED);
      float right_side_speed = constrain(BASE_SPEED + speed_correction * right_factor, 0.0f, (float)TOP_SPEED);

      char direction = determine_direction(cte);

      String pid_cmd = String(left_side_speed) + "," + String(right_side_speed) + "," + String(direction);
      Serial.println(pid_cmd);    // send PID values to Arduino
      lineClient.println(pid_cmd); // send PID values back to laptop for debugging
    }
  } else if (lineWasConnected) {
    lineWasConnected = false;
    lineClient.stop();
    resetPid();
    Serial.println("STOP");
    Serial.println("Client Disconnected.");
  }
}

// ---------- Delivery commands: laptop -> Arduino ----------
void handleCmdClient() {
  if (!(cmdClient && cmdClient.connected())) return;
  while (cmdClient.available()) {
    String cmd = cmdClient.readStringUntil('\n');
    cmd.trim();
    if (cmd.startsWith("DELIVER:")) {
      deliveringStop = true;
      resetPid();
      Serial.println("STOP");
      Serial.println(cmd);                       // to the Arduino
      cmdClient.println("FORWARDED " + cmd);     // so the laptop knows it got here
    }
  }
}

// ---------- Arduino replies (e.g. DONE) -> laptop ----------
// Needs Arduino TX -> ESP32 U0RXD (GPIO3) through a 5V->3.3V divider.
void relayArduino() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      arduinoBuf[arduinoLen] = '\0';
      if (arduinoLen > 0) {
        if (strcmp(arduinoBuf, "DONE") == 0) {
          deliveringStop = false;
          resetPid();
        }
        if (cmdClient && cmdClient.connected()) {
          cmdClient.println(arduinoBuf);
        }
      }
      arduinoLen = 0;
    } else if (arduinoLen < sizeof(arduinoBuf) - 1) {
      arduinoBuf[arduinoLen++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  cameraServerSetup();   // camera BEFORE WiFi
  WiFiSetup();
  Serial.println("Starting camera server...");
  startCameraServer();
  Serial.println("Camera server started.");
}

void loop() {
  acceptClients();
  handleLineClient();
  handleCmdClient();
  relayArduino();
}
