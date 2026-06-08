#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "ESP32_NOW.h"
//#include "WiFi.h"
#include <WiFi.h>
#include <HTTPClient.h> 
#include <ArduinoJson.h>
#include <esp_mac.h>  // For the MAC2STR and MACSTR macros
#include <vector>

//button stuff
  #define ARM_MODE_BUTTON_PIN 2 //

  enum ArmMode {
    LEARNING_MODE,
    DEMO_MODE
  };

  volatile ArmMode currentMode = LEARNING_MODE;

  unsigned long lastDebounceTime = 0;
  const unsigned long DEBOUNCE_MS = 50;
  bool lastButtonState = HIGH;


#define HTTP_DEBUG false
#define POWER_LED 8
#define CALIB_INDICATOR_LED 9
volatile unsigned long time_last_sent_msg = 0;

#define ESPNOW_WIFI_CHANNEL 1
#define SDA_PIN 5
#define SCL_PIN 6 

#define SERVO_MIN 150
#define SERVO_MAX 600

#define servo_min_wrist 102
#define servo_max_wrist 512

#define servo_min_finger 123
#define servo_max_finger 491


//const char* SSID = "MonaConnect";
//const char* PASS = "";

//const char* ENDPOINT = "http://10.22.16.156:8000";//uwi

typedef struct {
  uint16_t flex_ADC[5];
} FlexData;

typedef struct{
  int servoRoll;
  int servoPitch; 
  int servoYaw;
} IMUData;

enum GestureType : uint8_t {
  GESTURE_NEUTRAL    = 0,
  GESTURE_FLEXION    = 1,
  GESTURE_EXTENSION  = 2,
  GESTURE_RADIAL     = 3,
  GESTURE_ULNAR      = 4,
  GESTURE_PRONATION  = 5,
  GESTURE_SUPINATION = 6
};

typedef struct {
  FlexData flex;
  IMUData imu;
  GestureType gesture; 
  bool calib_rating;
  uint8_t calib_clock;
  uint32_t time_stamp_ms; 
} ControlPacket;

ControlPacket incomingData;
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

volatile bool newADC = false; 
const int flex1Max = 2540; //when flex is bent full
const int flex1Min = 1710; // when flex is straight 

const int flex2Max = 1960;
const int flex2Min = 1430;

const int flex3Max = 1950;
const int flex3Min = 1540;

const int flex4Max = 2110;
const int flex4Min = 1550;

const int flex5Max = 2075;
const int flex5Min = 1560;

//flex Min - flex sensor not bent
const int flexMin[5] = {flex1Min, flex2Min, flex3Min, flex4Min, flex5Min};
//flex Max - flex sensor fully bent
const int flexMax[5] = {flex1Max, flex2Max, flex3Max, flex4Max, flex5Max};

int servo_val[5];
int servo_wrist_val[3];

int mode_demo_finger_angles[5] = {20, 20, 20, 20, 20};
int mode_demo_wrist_angles[3] = {90, 90, 90};
bool demo_command_ok = false; 

unsigned long lastSendTime = 0; //glove data 
unsigned long last_DPoll_Time = 0; //for website command polling 
unsigned long last_MPoll_Time = 0; //for website mode polling
const unsigned long SEND_INTERVAL_MS = 100;  

volatile uint32_t receiver_trig_time = 0; 
volatile uint32_t esp_now_lat = 0; 
volatile uint32_t total_lat = 0;
volatile uint32_t rx_tx_latency = 0; 

TaskHandle_t httpTaskHandle = NULL;
struct SendPayload{
  uint16_t flex_ADC[5];
  int servo_wrist_val[3];
};

struct LatencyData {
  uint32_t espnow_latency_ms = 0;
  uint32_t processing_latency_ms = 0;
  uint32_t servo_latency_ms = 0;
  uint32_t total_latency_ms = 0;
};

LatencyData latency;

void check_website_mode_btn();
void checkModeButton();
void checkModeSerial();
void call_learning_mode();
void arm_mode_task(void *param);
void send_sensor_data(uint16_t flex_ADC[5], int servo_wrist_val[3]);
void arm_mode_update(ArmMode mode);
void http_task(void *param);
void poll_for_demo_mode_command();
void move_demo_mode_servos();

/* Classes */
// Creating a new class that inherits from the ESP_NOW_Peer class is required.
class ESP_NOW_Peer_Class : public ESP_NOW_Peer {
public:
  // Constructor of the class
  ESP_NOW_Peer_Class(const uint8_t *mac_addr, uint8_t channel, wifi_interface_t iface, const uint8_t *lmk) : ESP_NOW_Peer(mac_addr, channel, iface, lmk) {}

  // Destructor of the class
  ~ESP_NOW_Peer_Class() {}

  // Function to register the master peer
  bool add_peer() {
    if (!add()) {
      log_e("Failed to register the broadcast peer");
      return false;
    }
    return true;
  }

  // Function to print the received messages from the master
  void onReceive(const uint8_t *data, size_t len, bool broadcast) {

    if(len != sizeof(ControlPacket)){
      Serial.println("Received unknown data length");
      return;
    }

    ControlPacket temp;
    memcpy(&temp, data, sizeof(temp));

    uint32_t rx_time = millis();

    static uint32_t last_rx_time = 0;
    if (last_rx_time != 0) {
      latency.espnow_latency_ms = rx_time - last_rx_time;
    } else {
      latency.espnow_latency_ms = 0;
    }
    last_rx_time = rx_time;

    incomingData = temp;


    if(temp.calib_rating || temp.calib_clock != incomingData.calib_clock){
      memcpy(&incomingData, &temp, sizeof(incomingData));
      SendPayload *payload = new SendPayload();
      memcpy(payload->flex_ADC, incomingData.flex.flex_ADC, sizeof(payload->flex_ADC));
      memcpy(payload->servo_wrist_val, servo_wrist_val, sizeof(payload->servo_wrist_val));

      xTaskCreate(http_task, "http_calib_task", 8192, payload, 2, NULL);
      return;
    }

    memcpy(&incomingData, data, sizeof(incomingData));

    if(currentMode == LEARNING_MODE){
      newADC = true; 
    }
    /*Serial.println("Received Flex Sensor ADC value: ");
    for(int i = 0; i < 5; i++){
      Serial.print("Flex Sensor "); 
      Serial.print(i + 1);
      Serial.print(": ");
      Serial.println(incomingData.flex.flex_ADC[i]);

    }
    Serial.println(incomingData.imu.servoRoll);
    Serial.println(incomingData.imu.servoPitch);
    Serial.println(incomingData.imu.servoYaw);*/

  }
};
/* Global Variables */
// List of all the masters. It will be populated when a new master is registered
std::vector<ESP_NOW_Peer_Class> masters;
/* Callbacks */
// Callback called when an unknown peer sends a message
void register_new_master(const esp_now_recv_info_t *info, const uint8_t *data, int len, void *arg) {
  if (memcmp(info->des_addr, ESP_NOW.BROADCAST_ADDR, 6) == 0) {
    Serial.printf("Unknown peer " MACSTR " sent a broadcast message\n", MAC2STR(info->src_addr));
    Serial.println("Registering the peer as a master");

    ESP_NOW_Peer_Class new_master(info->src_addr, ESPNOW_WIFI_CHANNEL, WIFI_IF_STA, NULL);

    masters.push_back(new_master);
    if (!masters.back().add_peer()) {
      Serial.println("Failed to register the new master");
      return;
    }
  } else {
    // The slave will only receive broadcast messages
    log_v("Received a unicast message from " MACSTR, MAC2STR(info->src_addr));
    log_v("Igorning the message");
  }
}
void setup() {
  Serial.begin(115200);
  delay(1000);
  pinMode(POWER_LED, OUTPUT);
  digitalWrite(POWER_LED, HIGH);

  Wire.begin(SDA_PIN,SCL_PIN);

  pwm.begin();
  pwm.setPWMFreq(50);

  // Initialize the Wi-Fi module
  WiFi.mode(WIFI_STA);
  WiFi.begin(SSID, PASS);
  while(WiFi.status() != WL_CONNECTED){
    delay(500);
    Serial.print(".");
  }
  Serial.print("WiFi connected. IP address is: ");
  Serial.println(WiFi.localIP());
  Serial.print("Router channel: ");
  Serial.println(WiFi.channel());

  WiFi.setChannel(ESPNOW_WIFI_CHANNEL);
  while (!WiFi.STA.started()) {
    delay(100);
  }
   // Initialize the ESP-NOW protocol
  if (!ESP_NOW.begin()) {
    Serial.println("Failed to initialize ESP-NOW");
    Serial.println("Reeboting in 5 seconds...");
    delay(5000);
    ESP.restart();
  }

   // Register the new peer callback
  ESP_NOW.onNewPeer(register_new_master, NULL);
 
  delay(1000);
  //pinMode(LED_BUILTIN, OUTPUT);
  pinMode(CALIB_INDICATOR_LED, OUTPUT);
  pinMode(ARM_MODE_BUTTON_PIN, INPUT_PULLUP); 
  
  //digitalWrite(LED_BUILTIN, LOW);
  digitalWrite(CALIB_INDICATOR_LED, LOW);

  // Put this at the very end of your setup() function
  xTaskCreate([](void* p) {
      for(;;) {
        // Only hit the web server if we are actively in Demo Mode
        if(currentMode == DEMO_MODE) {
          poll_for_demo_mode_command();
        }
        // Take a mandatory 100ms break to yield CPU power and let other tasks breathe
        vTaskDelay(pdMS_TO_TICKS(100)); 
      }
    }, "demo_network_task", 8192, NULL, 1, NULL
  );

  xTaskCreate([](void* p){
    for(;;) {
      check_website_mode_btn();
      vTaskDelay(pdMS_TO_TICKS(500));
    }
  }, "mode_poll_task", 8192, NULL, 1, NULL);

  Serial.println("Setup complete. Network worker spawned!");
  Serial.println("ESP-NOW Example - Broadcast Slave");
  Serial.println("Wi-Fi parameters:");
  Serial.println("  Mode: STA");
  Serial.println("  MAC Address: " + WiFi.macAddress());
  Serial.printf("  Channel: %d\n", ESPNOW_WIFI_CHANNEL);
  Serial.println("Setup complete. Waiting for a master to broadcast a message...");
  Serial.println("Flex1,Flex2,Flex3,Flex4,Flex5,ServoRoll,ServoPitch,ServoYaw");
  Serial.println("ESP_NOW,PROCESS,SERVO,TOTAL,GESTURE");
}

void loop() {
  checkModeButton();
  checkModeSerial();
  //check_website_mode_btn();

  // put your main code here, to run repeatedly:
  if (newADC){
    newADC = false;
    time_last_sent_msg = millis();
    if(currentMode == LEARNING_MODE){
      call_learning_mode();
    }
    //digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    digitalWrite(CALIB_INDICATOR_LED, !digitalRead(CALIB_INDICATOR_LED));
  }

  if((millis() - time_last_sent_msg) > 500){
    digitalWrite(CALIB_INDICATOR_LED, HIGH);
  }

    //switch(currentMode) {
      //case LEARNING_MODE:
      // glove control logic already 
      //call_learning_mode();
      //break;

      //case DEMO_MODE:
      //esp-now data is being ignored, website user control now
      //call_demo_mode();
      //break;
    //}

    //digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));

    if(currentMode == DEMO_MODE){
      //poll_for_demo_mode_command();
      move_demo_mode_servos();
    }
    
    
  }

void send_sensor_data(uint16_t flex_ADC[5], int servo_wrist_val[3]){
  HTTPClient http;
  http.begin(String(ENDPOINT) + "/sensor_data");
  http.addHeader("Content-Type", "application/json");

  JsonDocument sensor_object;

  JsonArray flexArray = sensor_object["flex_adc"].to<JsonArray>();
  for(int i = 0; i < 5; i++){
    flexArray.add(flex_ADC[i]);
  }

  JsonArray wristArray = sensor_object["servo_wrist_ang"].to<JsonArray>();
  for(int i = 0; i < 3; i++){
    wristArray.add(servo_wrist_val[i]);
  }

  sensor_object["gesture"] = (int)incomingData.gesture;
  sensor_object["calib_rating"] = incomingData.calib_rating;
  sensor_object["calib_clock"] = incomingData.calib_clock;

  String request_body;
  serializeJson(sensor_object, request_body);

  if(HTTP_DEBUG){
    Serial.print("Sending JSON: ");
    Serial.println(request_body);
  }

  int responseCode = http.POST(request_body);
  if(responseCode == HTTP_CODE_OK){
    String response = http.getString();
    if(HTTP_DEBUG) Serial.println("API Response: " + response);

    JsonDocument doc;
    deserializeJson(doc, response);
    
    
  } else {
    if(HTTP_DEBUG){
      Serial.print("HTTP POST failed. Code: ");
      Serial.println(responseCode);
    }
  }
  http.end();
}

void http_task(void *param){
  SendPayload *payload = (SendPayload *)param;
  send_sensor_data(payload->flex_ADC, payload->servo_wrist_val);
  delete payload;
  vTaskDelete(NULL);
}

void arm_mode_task(void *param) {
  if (param != NULL){
    ArmMode mode = *(ArmMode*)param;
    free(param);
    arm_mode_update(mode);
  }
  vTaskDelete(NULL);
}

void checkModeButton() {
  static bool buttonState = HIGH;
  static bool lastStableButtonState = HIGH;

  bool reading = digitalRead(ARM_MODE_BUTTON_PIN);
  
  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }

  if ((millis() - lastDebounceTime) > DEBOUNCE_MS) {

    if (reading != buttonState) {
      buttonState = reading; 
    }

    if (buttonState == LOW && lastStableButtonState == HIGH) { 
       // button pressed (assuming active LOW)
      currentMode = (currentMode == LEARNING_MODE) ? DEMO_MODE : LEARNING_MODE;
      Serial.print("Switched to: ");
      Serial.println(currentMode == LEARNING_MODE ? "LEARNING" : "DEMO"); ////*********************

      ArmMode* m = (ArmMode*)malloc(sizeof(ArmMode));
      if (m != NULL) {
        *m = currentMode;
        xTaskCreate(arm_mode_task,"mode_task",4096,m,1,NULL);
      }
    }
    lastStableButtonState = buttonState;
  }

  lastButtonState = reading;
}

void call_learning_mode(){

  uint32_t process_start = millis();

  uint32_t servo_start = millis();
  //Serial.println("LEARNING MODE CALLED");
    // // DEBUG BLOCK
    // Serial.print("RAW ADC: ");
    // for(int i = 0; i < 5; i++){
    //     Serial.print(incomingData.flex.flex_ADC[i]);
    //     Serial.print(" ");
    // }
    // Serial.print("| MAPPED: ");
    // for(int i = 0; i < 5; i++){
    //     int adc = constrain(incomingData.flex.flex_ADC[i], flexMin[i], flexMax[i]);
    //     int mapped = map(adc, flexMin[i], flexMax[i], 0, 180);
    //     Serial.print(mapped);
    //     Serial.print(" ");
    // }
    // Serial.println();
    // // END DEBUG BLOCK

    for (int i=0; i < 5; i++){
    int adc = incomingData.flex.flex_ADC[i];
    adc = constrain(adc, flexMin[i], flexMax[i]);

    //servo mapping 
    servo_val[i] = map(adc, flexMin[i], flexMax[i], 0, 180);
    servo_val[i] = constrain(servo_val[i], 0, 180);
    uint16_t pulse = map(servo_val[i], 0, 180, SERVO_MIN, SERVO_MAX);
    pwm.setPWM(i, 0, pulse); 
    }

    servo_wrist_val[0] = constrain(incomingData.imu.servoRoll, 0, 180);
    servo_wrist_val[1] = constrain(incomingData.imu.servoPitch, 0, 180);
    servo_wrist_val[2] = constrain(incomingData.imu.servoYaw, 0, 180);

    uint16_t pulseRoll = map(servo_wrist_val[0], 0, 180, SERVO_MIN, SERVO_MAX);
    uint16_t pulsePitch = map(servo_wrist_val[1], 0, 180, SERVO_MIN, SERVO_MAX);
    uint16_t pulseYaw = map(servo_wrist_val[2], 0, 180, SERVO_MIN, SERVO_MAX);

    pwm.setPWM(5, 0, pulseRoll); //roll servo 1
    pwm.setPWM(6, 0, pulsePitch); //pitch servo 2
    pwm.setPWM(7, 0, pulseYaw);  //yaw servo 3

    latency.servo_latency_ms = millis() - servo_start;
    latency.processing_latency_ms = millis() - process_start;

    latency.total_latency_ms = latency.espnow_latency_ms + latency.processing_latency_ms;

    Serial.printf("%lu,%lu,%lu,%lu,%d\n",
    latency.espnow_latency_ms,
    latency.processing_latency_ms,
    latency.servo_latency_ms,
    latency.total_latency_ms,
    incomingData.gesture);

     unsigned long now = millis();
    if(WiFi.status() == WL_CONNECTED && (now - lastSendTime >= SEND_INTERVAL_MS)) {
      lastSendTime = now; 

        SendPayload *payload = new SendPayload();
        memcpy(payload->flex_ADC, incomingData.flex.flex_ADC, sizeof(payload->flex_ADC));
        memcpy(payload->servo_wrist_val, servo_wrist_val, sizeof(payload->servo_wrist_val));

        xTaskCreate(http_task, "http_task", 8192, payload, 1, &httpTaskHandle);

    
    }else if (WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi Connection Lost");
      WiFi.reconnect();
    }
}
void poll_for_demo_mode_command(){
 // ESP-NOW data ignored here
  // website/HTTP commands will drive servos instea

  unsigned long now = millis();
  if (now - last_DPoll_Time < 150) return; //polling every 200ms
  last_DPoll_Time = now; 
  Serial.println("DEMO MODE - awaiting website commands");

  if(WiFi.status() != WL_CONNECTED){
    Serial.println("WiFi not connected");
    return;
  }

  HTTPClient http;
  http.begin(String(ENDPOINT) + "/demo_command");
  int responseCode = http.GET();

  if(responseCode == HTTP_CODE_OK){
  String payload = http.getString();
  Serial.println("User command received: " + payload);
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload);

  if(err){
  Serial.println("Parsing of JSON failed");
  http.end();
  return;
  }

  if(doc.containsKey("finger_movement") && doc.containsKey("wrist_movement")){
    JsonArray fingers = doc["finger_movement"];
    JsonArray wrist = doc["wrist_movement"];

    if(fingers.size() >= 5 && wrist.size() >= 3){

      for (int i = 0; i < 5; i++)
        mode_demo_finger_angles[i] = constrain(fingers[i].as<int>(), 20, 160);

      for (int i = 0; i < 3; i++)
        mode_demo_wrist_angles[i] = constrain(wrist[i].as<int>(), 0, 180);

      demo_command_ok = true;
    }            // closes if fingers.size
  }              // closes if containsKey
  }              // closes if HTTP_CODE_OK
  http.end();

}

void move_demo_mode_servos(){
  if(!demo_command_ok) return;

  for (int i = 0; i < 5; i++){
    uint16_t pulse = map(mode_demo_finger_angles[i], 20, 160, servo_min_finger, servo_max_finger);
    pwm.setPWM(i, 0, pulse);
    Serial.printf("Finger %d: angle=%d pulse=%d\n", i, mode_demo_finger_angles[i], pulse);
  }

  uint16_t pulseRoll = map(mode_demo_wrist_angles[0], 0, 180, SERVO_MIN, SERVO_MAX);
  uint16_t pulsePitch = map(mode_demo_wrist_angles[1], 0, 180, SERVO_MIN, SERVO_MAX);
  uint16_t pulseYaw = map(mode_demo_wrist_angles[2], 0, 180, SERVO_MIN, SERVO_MAX);

  pwm.setPWM(5, 0, pulseRoll);
  pwm.setPWM(6, 0, pulsePitch);
  pwm.setPWM(7, 0, pulseYaw);
  Serial.printf("Wrist: roll=%d pitch=%d yaw=%d\n", mode_demo_wrist_angles[0],mode_demo_wrist_angles[1],mode_demo_wrist_angles[2]);
  

}

void arm_mode_update(ArmMode mode){
  HTTPClient http;
  http.begin(String (ENDPOINT) + "/mode");
  http.addHeader("Content-Type", "application/json");

  JsonDocument doc;
  doc["arm_mode"] = (mode == LEARNING_MODE) ? "LEARNING" : "DEMO";

  String body; 
  serializeJson(doc, body);
  http.POST(body);
  http.end();
}

void check_website_mode_btn(){
 if(WiFi.status() != WL_CONNECTED) return; 

  HTTPClient http;
  http.begin(String(ENDPOINT) + "/mode");
  int responseCode = http.GET();
  if(responseCode == HTTP_CODE_OK){
    String message = http.getString();
    JsonDocument doc;
    deserializeJson(doc, message);
    String user_mode = doc["mode"].as<String>();

    if(user_mode == "DEMO"){
      currentMode = DEMO_MODE;
      Serial.println("Mode activated from website: DEMO");
    }else if (user_mode == "LEARNING"){
      currentMode = LEARNING_MODE;
      Serial.println("Mode activated from website: LEARNING");
    }
  }
  http.end();
}

void checkModeSerial() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == '1') {
      currentMode = LEARNING_MODE;
      Serial.println("Switched to: LEARNING");
      ArmMode* m = new ArmMode(LEARNING_MODE);
      //arm_mode_update(LEARNING_MODE);
      xTaskCreate(arm_mode_task, "mode_task", 4096, m, 1, NULL);

    } else if (cmd == '0') {
      currentMode = DEMO_MODE;
      Serial.println("Switched to: DEMO");
      ArmMode* m = new ArmMode(DEMO_MODE);
      //arm_mode_update(DEMO_MODE);
      xTaskCreate(arm_mode_task, "mode_task", 4096, m, 1, NULL);
    }
  }
}

