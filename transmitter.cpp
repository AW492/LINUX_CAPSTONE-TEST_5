#include <Wire.h>
#include "MPU9250_asukiaaa.h" 
#include <MadgwickAHRS.h>  
#include "ESP32_NOW.h"
#include "WiFi.h"

MPU9250_asukiaaa imu;
Madgwick filter;

#define ESPNOW_WIFI_CHANNEL 1

#define FLEX1_PIN 1
#define FLEX2_PIN 2
#define FLEX3_PIN 3
#define FLEX4_PIN 4 
#define FLEX5_PIN 8
#define SDA_PIN 5
#define SCL_PIN 6

#define POWER_LED 7 

enum GestureType : uint8_t {
   GESTURE_NEUTRAL    = 0,
  GESTURE_FLEXION    = 1,
  GESTURE_EXTENSION  = 2,
  GESTURE_RADIAL     = 3,
  GESTURE_ULNAR      = 4,
  GESTURE_PRONATION  = 5,
  GESTURE_SUPINATION = 6
};

enum GestureState : uint8_t {
  STATE_IDLE      = 0,
  STATE_LOCKED    = 1,
  STATE_RETURNING = 2
};

typedef struct {
  uint16_t flex_ADC[5];
} FlexData;

typedef struct {
  int servoRoll;
  int servoPitch;
  int servoYaw; 
} IMUData; 

typedef struct {
  FlexData    flex;
  IMUData     imu;
  GestureType gesture;   // gesture  sent to receiver
  bool calib_rating;
  uint8_t      calib_clock;
  uint32_t time_stamp_ms; 
} ControlPacket;

ControlPacket sentoutData; 

// Neutral quaternion — for calibration
float qn0 = 1.0f, qn1 = 0.0f, qn2 = 0.0f, qn3 = 0.0f;

// MOTION LIMITS (degrees from neutral)

const float FLEXION_FORWARD  =  15.0f;
const float FLEXION_BACK     = -15.0f;
//const float DEVIATION_LEFT   =  15.0f;
const float DEVIATION_LEFT   =  20.0f; //edit 
const float DEVIATION_RIGHT  = -15.0f;
//const float YAW_LEFT         = -15.0f;
const float YAW_LEFT         = -35.0f; //edit
//const float YAW_RIGHT        =  15.0f;
const float YAW_RIGHT        =  35.0f; //edit

//SERVO setting
const int SERVO_NEUTRAL = 90;
const int SERVO_MIN     = 0;
const int SERVO_MAX     = 180;

// AXIS THRESHOLDS
//const float ACTIVATE_FLEXION   = 4.0f;
//const float ACTIVATE_FLEXION   = 5.5f; //edit
//const float ACTIVATE_FLEXION   = 7.0f; //edit Monday
const float ACTIVATE_FLEXION   = 12.0f; //edit Monday
//const float RELEASE_FLEXION    = 1.5f;
//const float RELEASE_FLEXION    = 2.0f; //edit
//const float RELEASE_FLEXION    = 2.5f; //edit Monday
const float RELEASE_FLEXION    = 4.0f; //edit Monday

//const float ACTIVATE_DEVIATION = 4.0f;
//const float ACTIVATE_DEVIATION = 6.0f; //edit
//const float ACTIVATE_DEVIATION = 5.5f; //edit
//const float ACTIVATE_DEVIATION = 6.5f; //edit
//const float ACTIVATE_DEVIATION = 8.0f; //edit Monday
const float ACTIVATE_DEVIATION = 14.0f; //edit Monday

//const float RELEASE_DEVIATION  = 1.5f;
//const float RELEASE_DEVIATION  = 2.5f; //edit 
//const float RELEASE_DEVIATION  = 3.0f; //edit 
//const float RELEASE_DEVIATION  = 3.5f; //edit Monday
const float RELEASE_DEVIATION  = 5.0f; //edit Monday

//const float ACTIVATE_YAW       = 7.0f;
//const float ACTIVATE_YAW       = 9.0f; //edit
//const float ACTIVATE_YAW       = 11.0f; //edit Monday
const float ACTIVATE_YAW       = 18.0f; //edit Monday
//const float RELEASE_YAW        = 3.0f;
//const float RELEASE_YAW      = 4.0f; //edit
//const float RELEASE_YAW      = 4.5f; //edit Monday
const float RELEASE_YAW      = 7.0f; //edit Monday

// Per-axis active state
bool flexionActive   = false;
bool deviationActive = false;
bool yawActive       = false;

GestureState gestureState   = STATE_IDLE;
GestureType  lockedGesture  = GESTURE_NEUTRAL;
unsigned long lockTimer      = 0;
unsigned long returnTimer    = 0;

//const unsigned long CONFIRM_MS = 100;  // gesture must hold this long before locking
//const unsigned long CONFIRM_MS = 150; //edit  // gesture must hold this long before locking
const unsigned long CONFIRM_MS = 400; //Monday edit  // gesture must hold this long before locking
const unsigned long RETURN_MS  = 300; // how long to sit in RETURNING before going IDLE

// ADAPTIVE SMOOTHING
const float ALPHA_SLOW     = 0.45f;
const float ALPHA_FAST     = 0.85f;
const float FAST_THRESHOLD = 2.0f;

float smoothedFlexion   = 90.0f;
float smoothedDeviation = 90.0f;
float smoothedYaw       = 90.0f;

// Gyro bias
float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;

// Timing
unsigned long startTime;
unsigned long last_time_blink = 0;
bool ledState = false; 
unsigned long lastUpdate    = 0;
unsigned long lastSend      = 0;
unsigned long lastAutoRecal = 0;

const int updateInterval          = 100;
const unsigned long SEND_INTERVAL_MS  = 20;
bool start_sending_data = false;
//const unsigned long RECAL_INTERVAL_MS = 60000;
//const unsigned long RECAL_INTERVAL_MS = 30000; //edit 
const unsigned long RECAL_INTERVAL_MS = 12000; //edit Wednesday 

float accumulated_drift_OT = 0.0f;
int count_drift_samples = 0;

//const float drift_trigger_threshold = 3.5f;
const float drift_trigger_threshold = 8.0f;
const int avg_sampling_window = 60; 

const unsigned long recal_trigger_minimum = 15000; //15s minimum before recal is allowed again based on drift 

// GESTURE CLASSIFICATION
// Uses raw (pre-hysteresis) angles so the gesture reflects 
// Dominant axis: largest wins.
// If no active threshold = NEUTRAL.
GestureType classifyGesture(float flexion, float deviation, float yawAngle) {
  float absFlex = fabsf(flexion);
  float absDev  = fabsf(deviation);
  float absYaw  = fabsf(yawAngle);

  // All below their respective thresholds → neutral
  bool flexSig = absFlex >= ACTIVATE_FLEXION;
  bool devSig  = absDev  >= ACTIVATE_DEVIATION;
  bool yawSig  = absYaw  >= ACTIVATE_YAW;

  if (!flexSig && !devSig && !yawSig) {
    return GESTURE_NEUTRAL;
  }

  // Dominant axis = largest absolute angle
  if (absFlex >= absDev && absFlex >= absYaw) {
    // Pitch axis
    // extension < 0 → flexion (90→0), extension > 0 → extension (90→180)
    return (flexion > 0.0f) ? GESTURE_EXTENSION : GESTURE_FLEXION;
    //return (flexion > 0.0f) ? GESTURE_FLEXION : GESTURE_NEUTRAL;
  }
  else if (absDev >= absFlex && absDev >= absYaw) {
    // Roll axis
    // deviation < 0 → ulnar (90→0), deviation > 0 → radial (90→180)
    return (deviation > 0.0f) ? GESTURE_ULNAR : GESTURE_RADIAL;
  }
  else {
    // Yaw axis
    // yawAngle < 0 → supination (90→0), yawAngle > 0 → pronation (90→180)
    return (yawAngle > 0.0f) ? GESTURE_SUPINATION : GESTURE_PRONATION;
  }
}

// Helper for serial debug printing
const char* gestureName(GestureType g) {
  switch (g) {
    case GESTURE_NEUTRAL:    return "NEUTRAL";
    case GESTURE_FLEXION:    return "FLEXION";
    case GESTURE_EXTENSION:  return "EXTENSION";
    case GESTURE_RADIAL:     return "RADIAL";
    case GESTURE_ULNAR:      return "ULNAR";
    case GESTURE_PRONATION:  return "PRONATION";
    case GESTURE_SUPINATION: return "SUPINATION";
    default:                 return "UNKNOWN";
  }
}
GestureType applyGestureStateMachine(GestureType raw);

// ---------- QUATERNION MULTIPLY ----------
void qMul(float aw, float ax, float ay, float az,
          float bw, float bx, float by, float bz,
          float &rw, float &rx, float &ry, float &rz) {
  rw = aw*bw - ax*bx - ay*by - az*bz;
  rx = aw*bx + ax*bw + ay*bz - az*by;
  ry = aw*by - ax*bz + ay*bw + az*bx;
  rz = aw*bz + ax*by - ay*bx + az*bw;
}  

/* ESP-NOW */
class ESP_NOW_Broadcast_Peer : public ESP_NOW_Peer {
public:
  ESP_NOW_Broadcast_Peer(uint8_t channel, wifi_interface_t iface, const uint8_t *lmk)
    : ESP_NOW_Peer(ESP_NOW.BROADCAST_ADDR, channel, iface, lmk) {}
  ~ESP_NOW_Broadcast_Peer() { remove(); }
  bool begin() {
    if (!ESP_NOW.begin() || !add()) { log_e("Failed to init ESP-NOW"); return false; }
    return true;
  }
  bool send_message(const uint8_t *data, size_t len) {
    if (!send(data, len)) { log_e("Failed to broadcast"); return false; }
    return true;
  }
};

ESP_NOW_Broadcast_Peer broadcast_peer(ESPNOW_WIFI_CHANNEL, WIFI_IF_STA, NULL);


// ---------- CALIBRATE ----------
//void calibrateZero(int samples = 200) {
void calibrateZero(int samples = 300) {  //edit
  sentoutData.calib_rating = true;
  sentoutData.calib_clock = (samples * 5) / 1000 + 2;
  broadcast_peer.send_message((uint8_t *)&sentoutData, sizeof(sentoutData));
  Serial.println("Calibrating... Keep wrist in NEUTRAL position!");
  //delay(2000);
  //delay(3500); //edit
  //edit Saturday 
  unsigned long calibration_wait_end = millis() + 4000;
  while (millis() < calibration_wait_end){
    digitalWrite(POWER_LED, HIGH);
    delay(100);
    digitalWrite(POWER_LED, LOW);
    delay(100);
  }
  //delay(4000); //edit Saturday 
  gestureState  = STATE_IDLE;
  lockedGesture = GESTURE_NEUTRAL;
  lockTimer     = 0;
  returnTimer   = 0;

  float sq0 = 0, sq1 = 0, sq2 = 0, sq3 = 0;
  for (int i = 0; i < samples; i++) {
    imu.accelUpdate(); imu.gyroUpdate(); imu.magUpdate();
    float Ax = imu.accelX(), Ay = imu.accelY(), Az = imu.accelZ();
    float Gx = (imu.gyroX() - gyroOffsetX) * PI / 180.0f;
    float Gy = (imu.gyroY() - gyroOffsetY) * PI / 180.0f;
    float Gz = (imu.gyroZ() - gyroOffsetZ) * PI / 180.0f;
    float Mx = imu.magX(), My = imu.magY(), Mz = imu.magZ();
    filter.update(Gx, Gy, Gz, Ax, Ay, Az, Mx, My, Mz);

    float w = filter.q0, x = filter.q1, y = filter.q2, z = filter.q3;
    if (i > 0 && (w*sq0 + x*sq1 + y*sq2 + z*sq3) < 0) {
      w = -w; x = -x; y = -y; z = -z;
    }
    sq0 += w; sq1 += x; sq2 += y; sq3 += z;
    delay(5);
  }

  digitalWrite(POWER_LED, HIGH);

  float norm = sqrtf(sq0*sq0 + sq1*sq1 + sq2*sq2 + sq3*sq3);
  qn0 = sq0/norm; qn1 = sq1/norm; qn2 = sq2/norm; qn3 = sq3/norm;

  smoothedFlexion   = 90.0f;
  smoothedDeviation = 90.0f;
  smoothedYaw       = 90.0f;
  flexionActive     = false;
  deviationActive   = false;
  yawActive         = false;
  sentoutData.gesture = GESTURE_NEUTRAL;

  sentoutData.calib_rating = false;
  sentoutData.calib_clock = 0;
  Serial.println("Calibration complete!");
  Serial.print("Neutral q: ");
  Serial.print(qn0,4); Serial.print(", ");
  Serial.print(qn1,4); Serial.print(", ");
  Serial.print(qn2,4); Serial.print(", ");
  Serial.println(qn3,4);
}

// ---------- HYSTERESIS PER AXIS ----------
float applyHysteresis(float angle, bool &active,
                      float activateThresh, float releaseThresh) {
  float absAngle = fabsf(angle);

  if (!active) {
    if (absAngle >= activateThresh) {
      active = true;
      return angle;
    }
    return 0.0f;
  } else {
    if (absAngle < releaseThresh) {
      active = false;
      return 0.0f;
    }
    return angle;
  }
}

// ---------- SERVO MAPPING HELPERS ----------
int mapFlexionToServo(float flexion) {
  if (flexion == 0.0f) return SERVO_NEUTRAL;
  float c = constrain(flexion, FLEXION_BACK, FLEXION_FORWARD);
  return (int)map((long)(c * 100),
                  (long)(FLEXION_BACK    * 100),
                  (long)(FLEXION_FORWARD * 100),
                  SERVO_MIN, SERVO_MAX);
}

int mapDeviationToServo(float deviation) {
  if (deviation == 0.0f) return SERVO_NEUTRAL;
  float c = constrain(deviation, DEVIATION_RIGHT, DEVIATION_LEFT);
  return (int)map((long)(c * 100),
                  (long)(DEVIATION_RIGHT * 100),
                  (long)(DEVIATION_LEFT  * 100),
                  SERVO_MIN, SERVO_MAX);
}

int mapYawToServo(float yawAngle) {
  if (yawAngle == 0.0f) return SERVO_NEUTRAL;
  float c = constrain(yawAngle, YAW_LEFT, YAW_RIGHT);
  return (int)map((long)(c * 100),
                  (long)(YAW_LEFT  * 100),
                  (long)(YAW_RIGHT * 100),
                  SERVO_MIN, SERVO_MAX);
}


/* SETUP */
void setup() {

  Serial.begin(115200);
  //while (!Serial) delay(10);
  delay(1000);
  pinMode(POWER_LED, OUTPUT);
  digitalWrite(POWER_LED, HIGH);

  Wire.begin(); 
  imu.setWire(&Wire);
  imu.beginAccel();
  imu.beginGyro();

  Serial.println("Calibrating gyro... Keep IMU STILL!");
  delay(2000);
  for (int i = 0; i < 200; i++) {
    imu.gyroUpdate();
    gyroOffsetX += imu.gyroX();
    gyroOffsetY += imu.gyroY();
    gyroOffsetZ += imu.gyroZ();
    delay(5);
  }
  gyroOffsetX /= 200; gyroOffsetY /= 200; gyroOffsetZ /= 200;
  Serial.println("Gyro calibration complete!");

  imu.beginMag();
  filter.begin(50.0f);
  
  Serial.println("Warming up sensor fusion...");
  for (int i = 0; i < 1000; i++) {   //edit changed time from 500 to 1000
    imu.accelUpdate(); imu.gyroUpdate(); imu.magUpdate();
    float Ax = imu.accelX(), Ay = imu.accelY(), Az = imu.accelZ();
    float Gx = (imu.gyroX() - gyroOffsetX) * PI / 180.0f;
    float Gy = (imu.gyroY() - gyroOffsetY) * PI / 180.0f;
    float Gz = (imu.gyroZ() - gyroOffsetZ) * PI / 180.0f;
    float Mx = imu.magX(), My = imu.magY(), Mz = imu.magZ();
    filter.update(Gx, Gy, Gz, Ax, Ay, Az, Mx, My, Mz);
    delay(5);
  }

  Serial.println("Hold IMU in neutral pose for 1st calibration");
  delay(3000);  //edit changed delay from 3000 to 5000
  calibrateZero();

  Serial.println("Hold IMU in neutral pose for 2nd calibration");
  delay(3000);  //edit changed delay from 3000 to 5000
  calibrateZero();
  start_sending_data = true; 
  Serial.println("Number of calibrations passed: 2. Data transmission has begun");

  sentoutData.gesture = GESTURE_NEUTRAL;
  startTime     = millis();
  lastAutoRecal = millis();

  Serial.println("\n=== Starting ===");
  Serial.println("Time(s),Flexion,Deviation,Yaw,F_active,D_active,Y_active,ServoFlex,ServoDev,ServoYaw,Gesture,Flex1,Flex2,Flex3,Flex4,Flex5");

  WiFi.mode(WIFI_STA);
  WiFi.setChannel(ESPNOW_WIFI_CHANNEL);
  while (!WiFi.STA.started()) delay(100);

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);



  analogReadResolution(12);
  pinMode(FLEX1_PIN, INPUT); pinMode(FLEX2_PIN, INPUT);
  pinMode(FLEX3_PIN, INPUT); pinMode(FLEX4_PIN, INPUT);
  pinMode(FLEX5_PIN, INPUT);

  Serial.println("MAC: " + WiFi.macAddress());
  Serial.printf("Channel: %d\n", ESPNOW_WIFI_CHANNEL);

  if (!broadcast_peer.begin()) {
    Serial.println("Failed to init broadcast peer. Rebooting...");
    delay(5000); ESP.restart();
  }
  Serial.println("Setup complete.");
}

/* LOOP */
void loop() {

  /*if (millis() - lastAutoRecal >= RECAL_INTERVAL_MS) {
    lastAutoRecal = millis();
    Serial.println("Auto calibration triggered!");
    calibrateZero();

  }*/

  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'C' || cmd == 'c') {
      Serial.println("Manual calibration triggered!");
      calibrateZero();
    }
  }

  blinkLED(250);

  Flex_function();
  IMU_function();
  //Flex_function();

  if (start_sending_data && millis() - lastSend >= SEND_INTERVAL_MS) {
    lastSend = millis();
    sentoutData.time_stamp_ms = millis(); 
    broadcast_peer.send_message((uint8_t *)&sentoutData, sizeof(sentoutData));
  }
}

GestureType applyGestureStateMachine(GestureType raw) {
  unsigned long now = millis();

  switch (gestureState) {

    case STATE_IDLE:
      if (raw != GESTURE_NEUTRAL) {
        // Start confirmation window
        if (lockTimer == 0) lockTimer = now;
        if (now - lockTimer >= CONFIRM_MS) {
          // Confirmed — lock it in
          lockedGesture = raw;
          gestureState  = STATE_LOCKED;
          lockTimer     = 0;
        }
      } else {
        lockTimer = 0; // reset if gesture disappears before confirming
      }
      return GESTURE_NEUTRAL;

    case STATE_LOCKED:
      if (raw == GESTURE_NEUTRAL) {
        // Wrist returned to neutral — start return timer
        gestureState  = STATE_RETURNING;
        returnTimer   = now;
      }
      return lockedGesture; // keep broadcasting locked gesture

    case STATE_RETURNING:
      if (now - returnTimer >= RETURN_MS) {
        // Done returning — go back to idle, ready for next gesture
        gestureState  = STATE_IDLE;
        lockedGesture = GESTURE_NEUTRAL;
        lockTimer     = 0;
      }
      return GESTURE_NEUTRAL; // broadcast neutral during return window
  }

  return GESTURE_NEUTRAL;
}

/* IMU FUNCTION */
void IMU_function() {

  imu.accelUpdate(); imu.gyroUpdate(); imu.magUpdate();

  float Ax = imu.accelX(), Ay = imu.accelY(), Az = imu.accelZ();
  float Gx = (imu.gyroX() - gyroOffsetX) * PI / 180.0f;
  float Gy = (imu.gyroY() - gyroOffsetY) * PI / 180.0f;
  float Gz = (imu.gyroZ() - gyroOffsetZ) * PI / 180.0f;
  float Mx = imu.magX(), My = imu.magY(), Mz = imu.magZ();

  filter.update(Gx, Gy, Gz, Ax, Ay, Az, Mx, My, Mz);

  float qw = filter.q0, qx = filter.q1, qy = filter.q2, qz = filter.q3;

  // Relative quaternion from neutral
  float rw, rx, ry, rz;
  qMul(qn0, -qn1, -qn2, -qn3,
       qw,   qx,   qy,   qz,
       rw,   rx,   ry,   rz);

  // Extract raw angles
  float flexion   = atan2f(2.0f*(rw*rx + ry*rz), 1.0f - 2.0f*(rx*rx + ry*ry)) * 57.29578f;
  float yawAngle = asinf(constrain(2.0f*(rw*ry - rz*rx), -1.0f, 1.0f))        * 57.29578f;
  float deviation  = atan2f(2.0f*(rw*rz + rx*ry), 1.0f - 2.0f*(ry*ry + rz*rz)) * 57.29578f;

  //bool hand_stationary = (fabsf(flexion) < ACTIVATE_FLEXION * 0.5f) && (fabsf(deviation) < ACTIVATE_DEVIATION * 0.5f) && (fabsf(yawAngle) < ACTIVATE_YAW * 0.5f);
  bool hand_stationary = (fabsf(flexion) < ACTIVATE_FLEXION * 0.4f) && (fabsf(deviation) < ACTIVATE_DEVIATION * 0.4f) && (fabsf(yawAngle) < ACTIVATE_YAW * 0.4f);

  bool settled_recal_passed = (millis() - lastAutoRecal) > recal_trigger_minimum;

  //if(hand_stationary){
  if(hand_stationary && settled_recal_passed){
    float angle_sum = fabsf(flexion) + fabsf(deviation) + fabsf(yawAngle);
    accumulated_drift_OT += angle_sum; 
    count_drift_samples++;

    if (count_drift_samples >= avg_sampling_window){
      float average_drift = accumulated_drift_OT / count_drift_samples;
      if (average_drift > drift_trigger_threshold) {
        Serial.println("Note: IMU Drifting detected, recalibration has started");
        lastAutoRecal = millis();
        calibrateZero();
      }

      accumulated_drift_OT = 0.0f;
      count_drift_samples =0;
    }
  } else {
      accumulated_drift_OT = 0.0f;
      count_drift_samples =0;
  }

  GestureType rawGesture      = classifyGesture(flexion, deviation, yawAngle);
  static uint32_t gesture_detect_time = 0; 
  static GestureType last_raw = GESTURE_NEUTRAL;
  static GestureState last_state = STATE_IDLE; 

  if (rawGesture != GESTURE_NEUTRAL && last_raw == GESTURE_NEUTRAL){
    gesture_detect_time = millis();
  }

  sentoutData.gesture         = applyGestureStateMachine(rawGesture);

  if (gestureState == STATE_LOCKED && last_state != STATE_LOCKED){
    uint32_t recognition_time = millis() - gesture_detect_time;
    Serial.printf("GESTURE_RECOGNITION,%s,%lums\n", gestureName(lockedGesture), recognition_time);
  }

  last_raw = rawGesture;
  last_state = gestureState; 

  /*************/

  // Only drive the servo for the locked gesture axis — zero out the others
float flexionInput   = flexion;
float deviationInput = deviation;
float yawInput       = yawAngle;

if (gestureState == STATE_LOCKED) {
  if (lockedGesture != GESTURE_FLEXION && lockedGesture != GESTURE_EXTENSION)
    flexionInput = 0.0f;
  if (lockedGesture != GESTURE_RADIAL && lockedGesture != GESTURE_ULNAR)
    deviationInput = 0.0f;
  if (lockedGesture != GESTURE_PRONATION && lockedGesture != GESTURE_SUPINATION)
    yawInput = 0.0f;
}

float hFlex = applyHysteresis(flexionInput,   flexionActive, ACTIVATE_FLEXION,   RELEASE_FLEXION);
float hDev  = applyHysteresis(deviationInput, deviationActive, ACTIVATE_DEVIATION, RELEASE_DEVIATION);
float hYaw  = applyHysteresis(yawInput,       yawActive, ACTIVATE_YAW,       RELEASE_YAW);

  // Map to raw servo values
  int rawServoFlex = mapFlexionToServo(hFlex);
  int rawServoDev  = mapDeviationToServo(hDev);
  int rawServoYaw  = mapYawToServo(hYaw);

  // Adaptive smoothing
  float deltaFlex = fabsf(rawServoFlex  - smoothedFlexion);
  float deltaDev  = fabsf(rawServoDev   - smoothedDeviation);
  float deltaYaw  = fabsf(rawServoYaw   - smoothedYaw);

  float alphaFlex = (deltaFlex > FAST_THRESHOLD) ? ALPHA_FAST : ALPHA_SLOW;
  float alphaDev  = (deltaDev  > FAST_THRESHOLD) ? ALPHA_FAST : ALPHA_SLOW;
  float alphaYaw  = (deltaYaw  > FAST_THRESHOLD) ? ALPHA_FAST : ALPHA_SLOW;

  smoothedFlexion   = alphaFlex * rawServoFlex + (1.0f - alphaFlex) * smoothedFlexion;
  smoothedDeviation = alphaDev  * rawServoDev  + (1.0f - alphaDev)  * smoothedDeviation;
  smoothedYaw       = alphaYaw  * rawServoYaw  + (1.0f - alphaYaw)  * smoothedYaw;

  sentoutData.imu.servoRoll  = (int)roundf(smoothedFlexion);
  sentoutData.imu.servoPitch = (int)roundf(smoothedDeviation);
  sentoutData.imu.servoYaw   = (int)roundf(smoothedYaw);

  // Serial debug — now includes gesture label
  if (millis() - lastUpdate >= updateInterval) {
    lastUpdate = millis();
    float timeSec = (millis() - startTime) / 1000.0f;
    Serial.print(timeSec, 2);                        Serial.print(",");
    Serial.print(flexion, 2);                        Serial.print(",");
    Serial.print(deviation, 2);                      Serial.print(",");
    Serial.print(yawAngle, 2);                       Serial.print(",");
    Serial.print(flexionActive   ? "1" : "0");       Serial.print(",");
    Serial.print(deviationActive ? "1" : "0");       Serial.print(",");
    Serial.print(yawActive       ? "1" : "0");       Serial.print(",");
    Serial.print(sentoutData.imu.servoRoll);         Serial.print(",");
    Serial.print(sentoutData.imu.servoPitch);        Serial.print(",");
    Serial.print(sentoutData.imu.servoYaw);          Serial.print(",");
    Serial.print(gestureName(sentoutData.gesture));  Serial.print(",");
    Serial.print(sentoutData.flex.flex_ADC[0]);      Serial.print(",");
    Serial.print(sentoutData.flex.flex_ADC[1]);      Serial.print(",");
    Serial.print(sentoutData.flex.flex_ADC[2]);      Serial.print(",");
    Serial.print(sentoutData.flex.flex_ADC[3]);      Serial.print(",");
    Serial.println(sentoutData.flex.flex_ADC[4]);      
  }
}

void Flex_function() {
  sentoutData.flex.flex_ADC[0] = readFlexSensor(FLEX1_PIN); // finger 0 thumb 
  sentoutData.flex.flex_ADC[1] = readFlexSensor(FLEX2_PIN); // finger 1 index 
  sentoutData.flex.flex_ADC[2] = readFlexSensor(FLEX3_PIN); // finger 2 middle 
  sentoutData.flex.flex_ADC[3] = readFlexSensor(FLEX4_PIN); // finger 3 ring 
  sentoutData.flex.flex_ADC[4] = readFlexSensor(FLEX5_PIN); // finger 4 pinky 
}


void blinkLED(unsigned long intervalMs) {
  unsigned long now = millis();
  if (now - last_time_blink >= intervalMs) {
    last_time_blink = now;
    ledState = !ledState;
    digitalWrite(LED_BUILTIN, ledState);
  }
}

uint16_t readFlexSensor(uint8_t ADC_PIN) {
  uint32_t sum = 0;
  for (int i = 0; i < 10; i++) sum += analogRead(ADC_PIN);
  return sum / 10;
}
