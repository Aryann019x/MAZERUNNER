#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_GFX.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_NeoPixel.h>
#include <VL53L0X.h>
#include <math.h>
#include "pitches.h"
#include "nn_policy.h"
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <esp_system.h>
#include <driver/i2s.h>

// Local creds live in include/wifi_config.h (untracked). Empty = AP only.
#if __has_include("wifi_config.h")
#include "wifi_config.h"
#else
#define WIFI_SSID ""
#define WIFI_PASS ""
#define AP_SSID "MazeRunner"
#define AP_PASS "mazerunner123"
#endif
#ifndef OTA_PASS
#define OTA_PASS "mazerunner"
#endif
#ifndef WIFI_CHANNEL
#define WIFI_CHANNEL 0
#endif

// IP of the laptop running server.py. Can be changed from the web page.
#ifndef LAPTOP_HOST
#define LAPTOP_HOST ""
#endif

// Pin definitions
#define AIN1 2
#define AIN2 3
#define PWMA 38
#define BIN1 14
#define BIN2 13
#define PWMB 39
#define STBY 1
#define BUZZER_PIN 8
#define BTN1_PIN 0
#define BTN2_PIN 9
#define SDA_PIN 21
#define SCL_PIN 20
#define NEOPIXEL_PIN 48
#define NEOPIXEL_NUM 1
#define ULTRASONIC_TRIG_PIN 19
#define ULTRASONIC_ECHO_PIN 4
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C
#define XSHUT_PIN1 16
#define XSHUT_PIN2 17
#define LOX1_ADDR 0x30
#define LOX2_ADDR 0x31

// INMP441 mic (same wiring as the MIC test board): VDD->3V3, GND->GND,
// SD->12, WS->11, SCK->10, L/R->GND. 10/11/12 are free on this bot.
#define I2S_WS 11
#define I2S_SCK 10
#define I2S_SD 12
#define I2S_PORT I2S_NUM_0
#define I2S_SAMPLE_RATE 16000
#define I2S_READ_SAMPLES 128

const int pwmChannelA = 0, pwmChannelB = 1, buzzerChannel = 2;
const int pwmFreq = 5000, pwmRes = 8;

// Both motor leads are wired opposite to the TB6612's usual "forward"
// combination: IN1=HIGH, IN2=LOW drives the wheels backwards on this robot.
// These are the levels that actually move the robot toward the HC-SR04 end.
// If the motor plugs are ever swapped, flip FWD1/FWD2 and REV1/REV2.
const int MOTOR_FWD1 = LOW;
const int MOTOR_FWD2 = HIGH;
const int MOTOR_REV1 = HIGH;
const int MOTOR_REV2 = LOW;

// Direction flag, saved in NVS. INV=1 matches this chassis' reversed motor
// leads. All wheel commands (translation, pivots, RC mixing and gyro spins)
// go through motorLevelForward(), so flipping this reverses the whole drive
// consistently instead of leaving turns half-broken.
bool driveInvert = false;

// Maps a request for "physically forward" to the TB6612 levels. driveInvert
// records the fact that this chassis' motor leads are reversed, so every
// caller that knows which way it wants a wheel to turn goes through here.
inline bool motorLevelForward(bool forward) {
  return forward != driveInvert;
}

inline void setTranslateDir(bool forward) {
  bool f = motorLevelForward(forward);
  digitalWrite(AIN1, f ? MOTOR_FWD1 : MOTOR_REV1);
  digitalWrite(AIN2, f ? MOTOR_FWD2 : MOTOR_REV2);
  digitalWrite(BIN1, f ? MOTOR_FWD1 : MOTOR_REV1);
  digitalWrite(BIN2, f ? MOTOR_FWD2 : MOTOR_REV2);
}

int ref_eye_height = 40, ref_eye_width = 40, ref_space_between_eye = 10, ref_corner_radius = 10;
int baseLeftEyeX, baseLeftEyeY, baseRightEyeX, baseRightEyeY;
int left_eye_x, left_eye_y, right_eye_x, right_eye_y;
int left_eye_height, left_eye_width, right_eye_height, right_eye_width;
const int eyeOffsetMax = 14;
const float easingFactor = 0.12;
float smoothLeftX, smoothLeftY, smoothRightX, smoothRightY;
unsigned long lastEyeTime = 0;
int eyeState = 0;
const int eyeInterval = 1400;

int melody[] = {NOTE_E4, NOTE_FS4, NOTE_G4, 0, NOTE_G4, NOTE_B4, NOTE_A4, 0,
                NOTE_G4, NOTE_FS4, NOTE_D4, 0, NOTE_E4, NOTE_FS4, NOTE_G4, 0,
                NOTE_G4, NOTE_B4, NOTE_A4, 0, NOTE_D5, NOTE_B4, NOTE_A4, 0};
int noteDurations[] = {4,4,4,8,4,4,2,8,4,4,2,8,4,4,4,8,4,4,2,8,4,4,2,8};
bool melodyPlaying = true;
int melodyIndex = 0;
unsigned long noteStart = 0;
int noteLength = 0;

// Page 0 = Welcome, 1 = Greeting, 2 = Eyes, 3 = Autonomous Drive,
// 4 = Pose Telemetry, 5 = Neural Drive, 6 = Laptop, 7 = Voice
const uint8_t totalPages = 8;
const char* pageNames[totalPages - 1] = {"Greet", "Eyes", "Drive", "Pose", "Neural", "Laptop", "Voice"};
const uint8_t NEURAL_PAGE = 5;
const uint8_t LAPTOP_PAGE = 6;
const uint8_t VOICE_PAGE = 7;
uint8_t currentPage = 0;

VL53L0X sensorLeft;
VL53L0X sensorRight;
float distanceFront = -1;
uint16_t distLeft = 65535;
uint16_t distRight = 65535;
unsigned long frontEchoUs = 0;
bool frontEchoValid = false;
float lastAx = 0, lastAy = 0, lastAz = 0;
float lastGx = 0, lastGy = 0, lastGz = 0;

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
Adafruit_NeoPixel pixels(NEOPIXEL_NUM, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);
Adafruit_MPU6050 mpu;
WebServer webServer(80);

// -------------------- Web control state --------------------
int webSpeed = 130; // 0..255, manual drive speed
char webHoldDir = 'S'; // F/B/L/R while a page button is held, S = stopped
unsigned long webHoldLast = 0;
bool rcActive = false; // analog /rc stream is driving the wheels
unsigned long rcLast = 0; // last /rc packet, watchdog below
int rcTargetL = 0, rcTargetR = 0; // mixed wheel PWM requested by /rc
int rcOutL = 0, rcOutR = 0;       // ramped PWM actually applied
unsigned long rcApplyAt = 0;
int rcRampPwmPerSec = 800;  // full stick in ~160 ms
int rcSteerPct = 65;        // how much of the throttle a full turn steals
unsigned long rcWatchdogMs = 800;
bool otaReady = false;
bool netServicesStarted = false;
unsigned long wifiRetryAt = 0;
String apIP = "192.168.4.1";
String wifiSsid = WIFI_SSID;
String wifiPass = WIFI_PASS;
String lastVoiceText = ""; // last YOU/AI text from the PC script, shown on site + voice page
String botIP = "no wifi";
String laptopHost = LAPTOP_HOST; // server.py machine, settable from the web page
String lastAIAnswer = "";
String lastLaptopAction = "idle";
String lastLaptopThought = "";
Preferences prefs;

// -------------------- Voice page state --------------------
static bool micOk = false; // I2S mic installed? (lazy: only while on voice page)
static uint8_t *voiceBufAlloc = nullptr; // 44 byte wav header + pcm
static int16_t *voiceBuf = nullptr;      // points past the header
static size_t voiceCap = 0; // samples
static size_t voiceLen = 0;
static bool voiceRec = false;
static unsigned long voiceRecStart = 0;
// PSRAM (if the board has it) allows long holds, otherwise cap at 8s (256KB).
static size_t voiceMaxSec() { return psramFound() ? 30 : 8; }
enum VoiceStatus { V_IDLE, V_RECORDING, V_WAITING, V_RESULT, V_NOLINK };
VoiceStatus voiceStatus = V_IDLE;
unsigned long voiceWaitStart = 0;
String voiceHeard = ""; // what Vosk heard
String voiceReply = ""; // what ollama answered

// -------------------- Non-blocking turn state --------------------
// Spins are closed-loop on the gyro so a 90 degree turn is actually 90
// degrees instead of "however far the wheels got in 190 ms".
bool turnActive = false;
bool turnCcw = true;
bool turnPolarityChecked = false;
bool turnFault = false; // gyro says the spin went the wrong way -> stop, don't flip
uint8_t turnSpeedPwm = 0;
float turnStartHeading = 0;
float turnTargetDeg = 90;
unsigned long turnStartTime = 0;
const unsigned long TURN_MAX_MS = 3200; // stuck against something -> give up

// -------------------- Dead-reckoning pose state --------------------
// NOTE: with no wheel encoders, x/y are rough estimates based on an assumed
// constant speed at a given PWM value. Heading (from gyro) is far more
// trustworthy than position. Treat x/y as "roughly where I've gone", not GPS-grade.
struct RobotPose {
  float x = 0;        // mm, relative to power-on position
  float y = 0;        // mm
  float heading = 0;  // degrees, 0 = initial forward direction
};
RobotPose pose;

float gyroZBiasDegPerSec = 0;
float gyroYawRate = 0; // deg/s, filtered gyro z, used by the neural page
unsigned long lastPoseMicros = 0;

// Left-wheel scale learned from the gyro. 1.0 = no correction. The motors
// are never perfectly matched, so straight commands slowly drift; this trims
// the faster side until the yaw rate sits near zero. Saved in NVS.
float motorBalance = 1.0f;
bool balanceDirty = false;
unsigned long lastBalanceSave = 0;
bool straightCmd = false;
float trimYawSum = 0, trimRunTime = 0;
int pwmLeft = 0, pwmRight = 0; // last commanded wheel PWM, used for rough odometry

// Bench straight-line test (!S): drives at a fixed PWM for 2 s without any
// steering, so the heading change shows the raw wheel imbalance.
bool straightTestActive = false;
unsigned long straightTestStart = 0;
float straightTestHeading = 0;
int straightTestPwm = 100;

// One-wheel test (!1..!4): isolates motor vs driver vs traction.
int wheelTestId = 0;
unsigned long wheelTestStart = 0;
float wheelTestHeading = 0;
const int WHEEL_TEST_PWM = 120;

// TUNE THESE: run moveForward(forwardSpeed,forwardSpeed) for exactly 2s on a
// known-length straight run, measure distance traveled in mm, divide by 2.
// Repeat for backward. These placeholders are almost certainly wrong for your robot.
const float FORWARD_SPEED_MM_S = 250.0;
const float BACKWARD_SPEED_MM_S = 250.0;
const float SPEED_CAL_PWM = 150.0; // speed constants were measured at this PWM

enum DriveState { DRIVE_STOPPED, DRIVE_FORWARD, DRIVE_BACKWARD, DRIVE_TURNING };
DriveState driveState = DRIVE_STOPPED;

const char* driveStateName() {
  switch (driveState) {
    case DRIVE_STOPPED: return "stop";
    case DRIVE_FORWARD: return "fwd";
    case DRIVE_BACKWARD: return "back";
    case DRIVE_TURNING: return "turn";
  }
  return "?";
}

const char* resetReasonName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_EXT: return "external";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT: return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO: return "sdio";
    default: return "unknown";
  }
}

// Neural page state
static float nnOutL = 0, nnOutR = 0;
static float nnPrevL = 800, nnPrevR = 800;

// Debounce the front readings: a single echo dropout should not start a turn.
int frontObstacleStreak = 0;

// Function declarations
void beep(uint8_t times=1);
void startMelody();
void updateMelody();
void moveForward(uint8_t left, uint8_t right);
void moveBackward(uint8_t left, uint8_t right);
void startTurn(bool ccw, uint8_t speed, float degrees);
void spinCCW(uint8_t speed, unsigned long ms);
void spinCW(uint8_t speed, unsigned long ms);
void brakeMotors(uint16_t ms);
bool turnUpdate();
void stopMotors();
void draw_eyes();
void center_eyes();
void blink(int speed=5);
void look_up();
void wink();
void updateEyeAnimation();
void updateEyesWithMPU();
void showWelcomePage();
void showGreetingPage();
void showPosePage();
void showNeuralPage();
void neuralDrive();
void setWheels(int left, int right);
void showLaptopPage();
void laptopDrive();
void loadLaptopSettings();
String httpPostJson(const String& url, const String& body, int* code);
String httpPostWav(const String& url, const uint8_t* data, size_t len, int* code);
String jsonField(const String& js, const char* key);
String escJson(const String& s);
void ultrasonicHybridDrive();
void autoReset();
void startStraightTest(int pwm, bool forward = true);
void straightTestUpdate();
void startWheelTest(int id);
void wheelTestUpdate();
void saveDriveInvert();
void sensorPowerDown(int pin);
void sensorPowerUp(int pin);
void initSensors();
void readUltrasonic();
void updateOLEDVL53(float front, uint16_t left, uint16_t right, const char* motorState);
void calibrateGyroBias();
void updatePose();
void predictPosition(float secondsAhead, float &predX, float &predY);
void loadMotorBalance();
void saveMotorBalance();
int balancedLeft(int pwm);
void calibrateMotorBalance();
void handleWebTrim();
void showVoicePage();
void setupWifi();
void setupWeb();
void handleWebRoot();
void handleWebCmd();
void handleWebSpeed();
void handleWebSensors();
void handleWebAsk();
void handleWebTarget();
void webBurst(const String& dir);
bool initMic();
void ensureMic();
void deinitMic();
void advancePage();
void voiceStart();
void voiceCapture();
void voiceCancel();
void voiceFinishSend();
void voiceSendWifi();
void pollSerialReply();
void handleSerialCmd(char c);
void showWrapped(const String& title, const String& body);
void webDriveApply();
void wifiLoop();

void setup() {
  Serial.begin(115200);

  // Both ToF sensors come up at the same address and can hold the shared
  // I2C bus low. Park them in shutdown before the OLED or MPU talk, or the
  // whole bus looks dead and setup() stops at "MPU6050 not found".
  sensorPowerDown(XSHUT_PIN1);
  sensorPowerDown(XSHUT_PIN2);
  delay(20);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, HIGH);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(BTN1_PIN, INPUT_PULLUP);
  pinMode(BTN2_PIN, INPUT_PULLUP);
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);

  ledcSetup(pwmChannelA, pwmFreq, pwmRes);
  ledcSetup(pwmChannelB, pwmFreq, pwmRes);
  ledcSetup(buzzerChannel, 3000, pwmRes);
  ledcAttachPin(BUZZER_PIN, buzzerChannel);
  ledcAttachPin(PWMA, pwmChannelA);
  ledcAttachPin(PWMB, pwmChannelB);

  Wire.begin(SDA_PIN, SCL_PIN);
  if(!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED init failed");
    while(1);
  }
  display.clearDisplay();

  pixels.begin();
  pixels.setBrightness(90);
  pixels.setPixelColor(0, pixels.Color(128,0,128));
  pixels.show();

  if(!mpu.begin()) {
    Serial.println("MPU6050 not found");
    while(1);
  }

  baseLeftEyeX = SCREEN_WIDTH/2 - ref_eye_width/2 - ref_space_between_eye/2;
  baseLeftEyeY = SCREEN_HEIGHT/2;
  baseRightEyeX = SCREEN_WIDTH/2 + ref_eye_width/2 + ref_space_between_eye/2;
  baseRightEyeY = SCREEN_HEIGHT/2;

  left_eye_x = baseLeftEyeX; left_eye_y = baseLeftEyeY;
  right_eye_x = baseRightEyeX; right_eye_y = baseRightEyeY;

  left_eye_height = right_eye_height = ref_eye_height;
  left_eye_width = right_eye_width = ref_eye_width;

  smoothLeftX = left_eye_x;
  smoothLeftY = left_eye_y;
  smoothRightX = right_eye_x;
  smoothRightY = right_eye_y;

  initSensors();

  // Keep the robot still while this runs — takes ~1 second
  calibrateGyroBias();
  lastPoseMicros = micros();

  // NOTE: mic is NOT started here. i2s_driver_install wedges BTN1/GPIO0
  // while installed, so the mic is started lazily on Voice-page entry
  // (ensureMic) and stopped on exit (deinitMic). BTN1 works everywhere else.
  setupWifi(); // STA first, own AP if that fails
  loadLaptopSettings();
  loadMotorBalance();
  setupWeb();

  beep(2);
  currentPage=0;
  showWelcomePage();
}

// /rc only sets target speeds. The loop ramps the actual PWM toward them so
// a full-stick press or a sudden steering change doesn't kick the gearboxes.
// A stop packet bypasses this and cuts the motors immediately.
void rcApply() {
  unsigned long now = millis();
  if (now - rcApplyAt < 15) return;
  float dt = (now - rcApplyAt) / 1000.0f;
  rcApplyAt = now;
  if (dt > 0.1f) dt = 0.1f;
  int step = (int)(rcRampPwmPerSec * dt);
  if (step < 1) step = 1;
  rcOutL += constrain(rcTargetL - rcOutL, -step, step);
  rcOutR += constrain(rcTargetR - rcOutR, -step, step);
  if (rcOutL || rcOutR) setWheels(rcOutL, rcOutR);
  else stopMotors();
}

void loop() {
  static uint8_t prevBtn1 = HIGH, prevBtn2 = HIGH;
  static bool btn1Armed = false; // ignore BTN1 until seen HIGH once (kills reset-pulse phantom press)
  static unsigned long btn2DownAt = 0; // BTN2 press time: tap vs hold on voice page
  uint8_t btn1 = digitalRead(BTN1_PIN);
  uint8_t btn2 = digitalRead(BTN2_PIN);

  if (btn1 == HIGH) btn1Armed = true;

  // Pose integration runs every cycle regardless of page, so heading
  // doesn't get stale gaps when you're on the Eyes or Greeting page.
  updatePose();

  // Either button advances pages (BTN1/GPIO0 can wedge LOW when USB-serial
  // holds the auto-reset line or while the I2S mic runs, so BTN2 is a backup).
  // On the Voice page BTN2 is hold-to-talk / tap-to-exit (see below).
  bool advPress = false;
  if (btn1Armed && btn1 == LOW && prevBtn1 == HIGH) advPress = true;
  if (currentPage != VOICE_PAGE && btn2 == LOW && prevBtn2 == HIGH) advPress = true;

  if(advPress) {
    advancePage();
  }

  prevBtn1 = btn1;
  prevBtn2 = btn2;

  if (rcActive && millis() - rcLast > rcWatchdogMs) {
    // The remote page stopped sending (screen locked, WiFi drop, browser
    // killed). Coasting for more than a moment is how robots hit walls.
    rcActive = false;
    rcTargetL = rcTargetR = rcOutL = rcOutR = 0;
    brakeMotors(40);
  } else if (rcActive) {
    rcApply();
  }

  if (webHoldDir != 'S') {
    webDriveApply();
  } else if (wheelTestId) {
    wheelTestUpdate();
  } else if (straightTestActive) {
    straightTestUpdate();
  } else if(currentPage == 1) {
    stopMotors();
  } else if(currentPage == 2) {
    updateEyesWithMPU();
    updateEyeAnimation();
    display.clearDisplay();
    draw_eyes();
    display.display();
    stopMotors();
  } else if(currentPage == 3) {
    ultrasonicHybridDrive();
  } else if(currentPage == 4) {
    showPosePage();
  } else if(currentPage == NEURAL_PAGE) {
    neuralDrive();
  } else if(currentPage == LAPTOP_PAGE) {
    laptopDrive();
  } else if(currentPage == VOICE_PAGE) {
    // BTN2 hold-to-talk: record while held, send on release.
    // A quick tap (<400ms) exits to the next page instead — BTN1/GPIO0
    // reads dead while the I2S mic driver is installed, so BTN2 is the exit.
    if (btn2 == LOW && prevBtn2 == HIGH) btn2DownAt = millis();
    if (micOk && btn2 == LOW && !voiceRec && voiceStatus != V_WAITING) {
      voiceStart();
    }
    if (voiceRec) {
      voiceCapture();
      if (btn2 == HIGH) {
        if (millis() - btn2DownAt < 400) { voiceCancel(); advancePage(); } // tap → exit
        else voiceFinishSend(); // hold → send
      }
    } else if (btn2 == HIGH && prevBtn2 == LOW) {
      if (millis() - btn2DownAt < 400) advancePage(); // tap → exit
    }
    if (voiceStatus == V_WAITING && millis() - voiceWaitStart > 30000) {
      voiceStatus = V_NOLINK; // PC script not running
    }
    if (!voiceRec) showVoicePage();
  } else if (!rcActive) {
    // Idle on the welcome page. Do not stomp on the RC ramp, which applied
    // its PWM earlier in this same loop.
    stopMotors();
  }
  webServer.handleClient(); // control site, cheap to poll
  wifiLoop(); // background hotspot join / retry
  if (otaReady) ArduinoOTA.handle();
  pollSerialReply(); // TXTHDR answers from the PC script, any page
}

// -------------------- Page navigation --------------------
void advancePage() {
  beep(1);
  stopMotors(); // don't leave the last PWM running on a non-driving page
  if (voiceRec) voiceCancel(); // leaving the page mid-record drops it
  if (currentPage == VOICE_PAGE) deinitMic(); // free I2S: restores BTN1/GPIO0
  currentPage = (currentPage + 1) % totalPages;
  display.clearDisplay();

  switch(currentPage) {
    case 0: showWelcomePage(); break;
    case 1: showGreetingPage(); break;
    case 2:
      center_eyes();
      draw_eyes();
      display.display();
      break;
    case 3: autoReset(); break; // Autonomous Drive renders itself continuously below
    case 4: showPosePage(); break;
    case 5:
      nnOutL = nnOutR = 0;
      nnPrevL = nnPrevR = 800;
      showNeuralPage();
      break;
    case 6:
      stopMotors();
      showLaptopPage();
      break;
    case 7: voiceStatus = V_IDLE; ensureMic(); showVoicePage(); break;
  }
  delay(250);
}

// -------------------- Eyes functions --------------------
void draw_eyes() {
  display.fillRoundRect(left_eye_x - left_eye_width / 2, left_eye_y - left_eye_height / 2,
                        left_eye_width, left_eye_height, ref_corner_radius, SSD1306_WHITE);
  display.fillRoundRect(right_eye_x - right_eye_width / 2, right_eye_y - right_eye_height / 2,
                        right_eye_width, right_eye_height, ref_corner_radius, SSD1306_WHITE);
}

void center_eyes() {
  left_eye_x = baseLeftEyeX;
  left_eye_y = baseLeftEyeY;
  right_eye_x = baseRightEyeX;
  right_eye_y = baseRightEyeY;
  left_eye_height = right_eye_height = ref_eye_height;
  left_eye_width = right_eye_width = ref_eye_width;
}

void blink(int speed) {
  int lh = ref_eye_height;
  for (int i = 0; i < ref_eye_height / 2; i += speed) {
    left_eye_height = right_eye_height = ref_eye_height - i;
    display.clearDisplay();
    draw_eyes();
    display.display();
    delay(24);
  }
  for (int i = 0; i < ref_eye_height / 2; i += speed) {
    left_eye_height = right_eye_height = lh - ref_eye_height / 2 + i;
    display.clearDisplay();
    draw_eyes();
    display.display();
    delay(24);
  }
  left_eye_height = right_eye_height = ref_eye_height;
}

void look_up() {
  left_eye_y = baseLeftEyeY - 5;
  right_eye_y = baseRightEyeY - 5;
}

void wink() {
  center_eyes();
  left_eye_height = 2;
  display.clearDisplay();
  draw_eyes();
  display.display();
  delay(500);
  left_eye_height = ref_eye_height;
}

void updateEyeAnimation() {
  if (millis() - lastEyeTime > eyeInterval) {
    lastEyeTime = millis();
    int action = random(0,4); // 0=blink,1=look up,2=wink,3=subtle idle
    switch(action) {
      case 0: blink(3); break;
      case 1: look_up(); break;
      case 2: wink(); break;
      case 3:
        left_eye_x = constrain(left_eye_x + random(-2, 3), baseLeftEyeX - eyeOffsetMax, baseLeftEyeX + eyeOffsetMax);
        left_eye_y = constrain(left_eye_y + random(-2, 3), baseLeftEyeY - eyeOffsetMax, baseLeftEyeY + eyeOffsetMax);
        right_eye_x = constrain(right_eye_x + random(-2, 3), baseRightEyeX - eyeOffsetMax, baseRightEyeX + eyeOffsetMax);
        right_eye_y = constrain(right_eye_y + random(-2, 3), baseRightEyeY - eyeOffsetMax, baseRightEyeY + eyeOffsetMax);
        break;
    }
  }
}

void updateEyesWithMPU() {
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;
  float roll = atan2(ay, az) * 180.0 / PI;
  float pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
  int targetX = constrain(map((int)pitch, -30, 30, -eyeOffsetMax, eyeOffsetMax), -eyeOffsetMax, eyeOffsetMax);
  int targetY = constrain(map((int)roll, -30, 30, -eyeOffsetMax, eyeOffsetMax), -eyeOffsetMax, eyeOffsetMax);
  smoothLeftX += (baseLeftEyeX + targetX - smoothLeftX) * easingFactor;
  smoothLeftY += (baseLeftEyeY + targetY - smoothLeftY) * easingFactor;
  smoothRightX += (baseRightEyeX + targetX - smoothRightX) * easingFactor;
  smoothRightY += (baseRightEyeY + targetY - smoothRightY) * easingFactor;
  left_eye_x = (int)smoothLeftX;
  left_eye_y = (int)smoothLeftY;
  right_eye_x = (int)smoothRightX;
  right_eye_y = (int)smoothRightY;
}

// -------------------- Motors --------------------
// Motor A is the physical RIGHT wheel, motor B is the LEFT one. The motor
// leads are also wired opposite to the TB6612 convention, so every direction
// write goes through the MOTOR_FWD* and MOTOR_REV* levels defined above. The
// learned trim scales the physical left (B) side; if the sides are ever
// swapped, the robot will curve away instead of straightening out.
int balancedLeft(int pwm) {
  return constrain((int)lroundf(pwm * motorBalance), 0, 255);
}

void moveForward(uint8_t left, uint8_t right) {
  digitalWrite(STBY, HIGH);
  setTranslateDir(true);
  ledcWrite(pwmChannelA, right);
  ledcWrite(pwmChannelB, balancedLeft(left));
  pwmLeft = balancedLeft(left);
  pwmRight = right;
  straightCmd = (left == right && left > 0);
  driveState = (left == 0 && right == 0) ? DRIVE_STOPPED : DRIVE_FORWARD;
}

void moveBackward(uint8_t left, uint8_t right) {
  digitalWrite(STBY, HIGH);
  setTranslateDir(false);
  ledcWrite(pwmChannelA, right);
  ledcWrite(pwmChannelB, balancedLeft(left));
  pwmLeft = balancedLeft(left);
  pwmRight = right;
  straightCmd = (left == right && left > 0);
  driveState = (left == 0 && right == 0) ? DRIVE_STOPPED : DRIVE_BACKWARD;
}

void setSpinPins(bool ccw, uint8_t speed) {
  digitalWrite(STBY, HIGH);
  bool fwd = motorLevelForward(true);
  bool rev = motorLevelForward(false);
  if (ccw) {
    // Nose left: right wheel (A) physically forward, left wheel (B) back.
    digitalWrite(AIN1, fwd ? MOTOR_FWD1 : MOTOR_REV1);
    digitalWrite(AIN2, fwd ? MOTOR_FWD2 : MOTOR_REV2);
    digitalWrite(BIN1, rev ? MOTOR_FWD1 : MOTOR_REV1);
    digitalWrite(BIN2, rev ? MOTOR_FWD2 : MOTOR_REV2);
  } else {
    // Nose right: right wheel (A) back, left wheel (B) forward.
    digitalWrite(AIN1, rev ? MOTOR_FWD1 : MOTOR_REV1);
    digitalWrite(AIN2, rev ? MOTOR_FWD2 : MOTOR_REV2);
    digitalWrite(BIN1, fwd ? MOTOR_FWD1 : MOTOR_REV1);
    digitalWrite(BIN2, fwd ? MOTOR_FWD2 : MOTOR_REV2);
  }
  ledcWrite(pwmChannelA, speed);
  ledcWrite(pwmChannelB, speed);
  pwmLeft = pwmRight = speed;
}

// Starts a gyro-closed-loop spin. ccw = nose left (positive gyro yaw).
// A is the physical right wheel and B is the left one. CCW means the right
// wheel goes forward and the left goes backward; CW is the reverse. The
// MOTOR_FWD*/MOTOR_REV* levels already account for this robot's reversed
// motor leads. If the gyro ever sees the chassis rotating the wrong way,
// turnUpdate stops the spin and raises turnFault instead of flipping
// directions mid-turn.
void startTurn(bool ccw, uint8_t speed, float degrees) {
  setSpinPins(ccw, speed);
  straightCmd = false;
  turnCcw = ccw;
  turnTargetDeg = degrees;
  turnStartHeading = pose.heading;
  turnStartTime = millis();
  turnActive = true;
  turnPolarityChecked = false;
  turnFault = false;
  turnSpeedPwm = speed;
  driveState = DRIVE_TURNING;
}

// Short brake: both inputs high on the TB6612. Coasting after a spin is what
// made the old timed turns overshoot depending on the floor.
void brakeMotors(uint16_t ms) {
  digitalWrite(STBY, HIGH);
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH);
  ledcWrite(pwmChannelA, 255);
  ledcWrite(pwmChannelB, 255);
  delay(ms);
  stopMotors();
}

// Blocking manual spins for the web/laptop buttons. Auto mode uses startTurn
// plus turnUpdate so the loop keeps running.
void spinCCW(uint8_t speed, unsigned long ms) {
  startTurn(true, speed, 999);
  delay(ms);
  brakeMotors(30);
}

void spinCW(uint8_t speed, unsigned long ms) {
  startTurn(false, speed, 999);
  delay(ms);
  brakeMotors(30);
}

// Non-blocking: returns true while the spin is still in progress.
bool turnUpdate() {
  if (!turnActive) return false;
  float delta = pose.heading - turnStartHeading;
  while (delta > 180) delta -= 360;
  while (delta < -180) delta += 360;
  float progress = turnCcw ? delta : -delta;
  if (!turnPolarityChecked && millis() - turnStartTime > 300) {
    turnPolarityChecked = true;
    if (progress < -1.5f) {
      // A wrong-way spin in a 15 cm corridor can put a corner through the
      // wall. Stop and let auto halt instead of flipping the motor pins.
      Serial.println("turn polarity fault");
      brakeMotors(40);
      turnActive = false;
      turnFault = true;
      return false;
    }
  }
  if (progress >= turnTargetDeg || millis() - turnStartTime >= TURN_MAX_MS) {
    bool stuck = (millis() - turnStartTime >= TURN_MAX_MS);
    brakeMotors(45);
    turnActive = false;
    if (stuck) Serial.println("turn timeout");
    return false;
  }
  return true;
}

void stopMotors() {
  ledcWrite(pwmChannelA, 0);
  ledcWrite(pwmChannelB, 0);
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
  digitalWrite(STBY, HIGH);
  straightCmd = false;
  pwmLeft = pwmRight = 0;
  driveState = DRIVE_STOPPED;
  turnActive = false;
}

// Direct wheel speeds, negative = backwards. Used by the neural page, the RC
// page and the pivot buttons. A is the physical right motor and B is the left
// one. Positive means the wheel turns forward in the same sense as moveForward,
// so this must apply driveInvert exactly like setTranslateDir does.
void setWheels(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  int l = (left >= 0) ? balancedLeft(left) : -balancedLeft(-left);
  bool lFwd = motorLevelForward(left >= 0);
  bool rFwd = motorLevelForward(right >= 0);
  digitalWrite(STBY, HIGH);
  digitalWrite(AIN1, rFwd ? MOTOR_FWD1 : MOTOR_REV1);
  digitalWrite(AIN2, rFwd ? MOTOR_FWD2 : MOTOR_REV2);
  digitalWrite(BIN1, lFwd ? MOTOR_FWD1 : MOTOR_REV1);
  digitalWrite(BIN2, lFwd ? MOTOR_FWD2 : MOTOR_REV2);
  ledcWrite(pwmChannelA, abs(right));
  ledcWrite(pwmChannelB, abs(l));
  pwmLeft = abs(l);
  pwmRight = abs(right);
  straightCmd = (left == right && left != 0);
  turnActive = false;
  if (left > 0 && right > 0) driveState = DRIVE_FORWARD;
  else if (left < 0 && right < 0) driveState = DRIVE_BACKWARD;
  else if (left == 0 && right == 0) driveState = DRIVE_STOPPED;
  else driveState = DRIVE_TURNING;
}

// -------------------- Display --------------------
void showWelcomePage() {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  String robotName = "MAZERUNNER";
  int16_t xb,yb; uint16_t wb,hb;
  display.getTextBounds(robotName, 0,0, &xb,&yb,&wb,&hb);
  display.setCursor((SCREEN_WIDTH - wb) / 2, 7);
  display.println(robotName);

  display.setTextSize(1);
  display.setCursor(0, 24);
  display.print(botIP == "192.168.4.1" ? "AP " : "WiFi ");
  display.println(botIP);
  for(uint8_t i=0; i<totalPages-1; i++) {
    display.setCursor(2 + (i / 4) * 64, 32 + (i % 4) * 8);
    display.print(i+1);
    display.print(".");
    display.print(pageNames[i]);
  }
  display.display();
}

void showGreetingPage() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(20, 10);
  display.println("Heyya");
  display.setCursor(20, 30);
  display.println("User!");
  display.setCursor(90, 30);
  display.println("<3");
  display.display();
}

void showPosePage() {
  float predX, predY;
  predictPosition(1.0f, predX, predY);
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.printf("X:   %.0f mm\n", pose.x);
  display.printf("Y:   %.0f mm\n", pose.y);
  display.printf("Hdg: %.1f deg\n", pose.heading);
  display.printf("Trim L: %+.1f%%\n", (motorBalance - 1.0f) * 100.0f);
  display.println("Predicted +1s:");
  display.printf("(%.0f, %.0f)\n", predX, predY);
  display.display();
}

void showNeuralPage() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("NEURAL DRIVE");
  display.printf("F %4.0fmm L %u R %u\n",
                 distanceFront * 10.0f, distLeft == 65535 ? 0 : distLeft,
                 distRight == 65535 ? 0 : distRight);
  display.printf("NN L %+.2f R %+.2f\n", nnOutL, nnOutR);
  display.printf("PWM %d %d\n", (int)(nnOutL * 200), (int)(nnOutR * 200));
  display.println(gyroYawRate > 5 ? "turning left" : gyroYawRate < -5 ? "turning right" : "straight");
  display.display();
}

// -------------------- Sound --------------------
void beep(uint8_t times) {
  for (uint8_t i = 0; i < times; i++) {
    ledcWriteTone(buzzerChannel, 3000);
    delay(120);
    ledcWriteTone(buzzerChannel, 0);
    delay(120);
  }
}

void startMelody() {
  melodyPlaying = true;
  melodyIndex = 0;
  noteLength = 1000 / noteDurations[melodyIndex];
  noteStart = millis();
  ledcWriteTone(buzzerChannel, melody[melodyIndex]);
}

void updateMelody() {
  if (!melodyPlaying) return;
  if (millis() - noteStart >= (unsigned long)noteLength) {
    melodyIndex++;
    if (melodyIndex >= (int)(sizeof(melody)/sizeof(int))) {
      melodyPlaying = false;
      ledcWriteTone(buzzerChannel, 0);
    } else {
      noteLength = 1000 / noteDurations[melodyIndex];
      noteStart = millis();
      ledcWriteTone(buzzerChannel, melody[melodyIndex]);
    }
  }
}

// -------------------- Sensors --------------------
void sensorPowerDown(int pin) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}

void sensorPowerUp(int pin) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, HIGH);
  delay(10);
}

void initSensors() {
  sensorPowerDown(XSHUT_PIN1);
  sensorPowerDown(XSHUT_PIN2);
  delay(10);

  sensorPowerUp(XSHUT_PIN1);
  if (!sensorLeft.init()) {
    Serial.println("Left VL53 init failed");
    while(1);
  }
  sensorLeft.setAddress(LOX1_ADDR);

  sensorPowerUp(XSHUT_PIN2);
  if (!sensorRight.init()) {
    Serial.println("Right VL53 init failed");
    while(1);
  }
  sensorRight.setAddress(LOX2_ADDR);

  sensorLeft.startContinuous();
  sensorRight.startContinuous();
}

void readUltrasonic() {
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  // Timeout reduced from 30000us to 8000us (~1.7m range, plenty for obstacle
  // avoidance) so a "nothing in range" reading doesn't stall the loop for 30ms.
  unsigned long duration = pulseIn(ULTRASONIC_ECHO_PIN, HIGH, 8000);
  frontEchoUs = duration;
  frontEchoValid = (duration > 0);
  distanceFront = frontEchoValid ? (duration / 2.0) / 29.1 : -1;
}

// -------------------- Autonomous maze drive --------------------
// The cardboard maze uses 15 cm cells with a robot that is almost as wide as
// the corridor, plus a couple of 12 cm dead ends. There is no room to spin
// inside a cell, so this mode drives straight with a gyro heading hold and
// only spins in a side room (the 24/41/55 cm spaces) where the chassis can
// sweep. When the front is blocked and both sides are corridor-tight, it
// reverses to the last room instead of pivoting into a wall.
enum AutoState { AUTO_WAIT, AUTO_CRUISE, AUTO_TURN, AUTO_BACK, AUTO_HALT };

AutoState autoState = AUTO_WAIT;
unsigned long autoStateStart = 0;
unsigned long autoCruiseStart = 0; // when the current straight run began
unsigned long autoRoomSeenAt = 0;
float autoHeading = 0;         // heading to hold while cruising
bool autoTurnCcw = true;
bool autoBackSawRoom = false;
bool autoSawFront = false;
unsigned long autoNoFrontSince = 0;
unsigned long autoStuckSince = 0;
unsigned long autoTurnWindowStart = 0;
int autoTurnCount = 0;

// Live-tunable from the app settings sheet and saved in NVS.
int autoSpeedPwm = 125;        // forward PWM, above the motors' dead zone
int autoBackPwm = 110;
int autoTurnPwm = 90;
float autoFrontStopCm = 9.0f;
float autoFrontPanicCm = 5.5f;
float autoTurnDeg = 88.0f;
int autoSideRoomMm = 55;       // clearance that means a real side room
const float AUTO_TURN_CLEAR_CM = 4.0f; // below this after a spin = real collision
const unsigned long AUTO_BACK_MAX_MS = 3200;
const unsigned long AUTO_WAIT_MS = 900;
const unsigned long AUTO_BACK_ROOM_SETTLE_MS = 900;
const unsigned long AUTO_SOFT_START_MS = 300;

// Flip if a hand test shows the left reading move when the right wall is
// touched. The maze code is only safe when this matches the wiring.
const int AUTO_SIDE_SIGN = 1;

float wrap180(float a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

const char* autoStateName() {
  switch (autoState) {
    case AUTO_WAIT: return "wait";
    case AUTO_CRUISE: return "fwd";
    case AUTO_TURN: return autoTurnCcw ? "turn L" : "turn R";
    case AUTO_BACK: return "back";
    case AUTO_HALT: return "halt";
  }
  return "?";
}

void autoReset() {
  stopMotors();
  autoState = AUTO_WAIT;
  autoStateStart = millis();
  autoRoomSeenAt = 0;
  autoBackSawRoom = false;
  autoSawFront = false;
  autoHeading = pose.heading;
  autoCruiseStart = millis();
  frontObstacleStreak = 0;
  autoNoFrontSince = 0;
  autoStuckSince = 0;
  autoTurnCount = 0;
  autoTurnWindowStart = millis();
}

void startStraightTest(int pwm, bool forward) {
  stopMotors();
  straightTestPwm = constrain(pwm, 60, 160);
  currentPage = 0;
  straightTestActive = true;
  straightTestStart = millis();
  straightTestHeading = pose.heading;
  if (forward) moveForward(straightTestPwm, straightTestPwm);
  else moveBackward(straightTestPwm, straightTestPwm);
  straightCmd = false; // keep the trim learner out of the measurement
  Serial.printf("STRAIGHT start pwm=%d %s H=%.1f\n", straightTestPwm,
                forward ? "fwd" : "back", straightTestHeading);
}

void straightTestUpdate() {
  if (!straightTestActive) return;
  if (millis() - straightTestStart < 2000) return;
  stopMotors();
  straightTestActive = false;
  readUltrasonic();
  Serial.printf("STRAIGHT end dh=%.1f F=%.1f BAL=%.3f\n",
                wrap180(pose.heading - straightTestHeading), distanceFront, motorBalance);
}

void startWheelTest(int id) {
  stopMotors();
  currentPage = 0;
  wheelTestId = id;
  wheelTestStart = millis();
  wheelTestHeading = pose.heading;
  const char *label = "?";
  switch (id) {
    case 1: setWheels(WHEEL_TEST_PWM, 0); label = "left fwd"; break;
    case 2: setWheels(-WHEEL_TEST_PWM, 0); label = "left rev"; break;
    case 3: setWheels(0, WHEEL_TEST_PWM); label = "right fwd"; break;
    case 4: setWheels(0, -WHEEL_TEST_PWM); label = "right rev"; break;
    default: wheelTestId = 0; return;
  }
  showWrapped("WHEEL TEST", String(id) + " " + label);
  Serial.printf("WHEELTEST start %d %s\n", id, label);
}

void wheelTestUpdate() {
  if (!wheelTestId) return;
  if (millis() - wheelTestStart < 900) return;
  stopMotors();
  readUltrasonic();
  Serial.printf("WHEELTEST end %d dh=%.1f F=%.1f L=%u R=%u\n", wheelTestId,
                wrap180(pose.heading - wheelTestHeading), distanceFront, distLeft, distRight);
  wheelTestId = 0;
  showWelcomePage();
}

void startAutoTurn(bool ccw) {
  unsigned long now = millis();
  if (now - autoTurnWindowStart > 7000) {
    autoTurnWindowStart = now;
    autoTurnCount = 0;
  }
  autoTurnCount++;
  if (autoTurnCount > 3) {
    stopMotors();
    autoState = AUTO_HALT;
    beep(3);
    Serial.println("AUTO halt: turn loop");
    return;
  }
  stopMotors();
  autoTurnCcw = ccw;
  startTurn(ccw, autoTurnPwm, autoTurnDeg); // brake/coast finishes the last couple of degrees
  autoState = AUTO_TURN;
  autoStateStart = millis();
}

void showAutoStatus() {
  static unsigned long lastDraw = 0, lastLog = 0;
  unsigned long now = millis();
  if (now - lastDraw > 150) {
    lastDraw = now;
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.printf("AUTO %s\n", autoStateName());
    display.print("F ");
    if (distanceFront > 0) display.printf("%.0fcm\n", distanceFront);
    else display.println("out");
    display.print("L ");
    if (distLeft == 65535) display.print("out"); else display.printf("%dmm", distLeft);
    display.print("  R ");
    if (distRight == 65535) display.print("out"); else display.printf("%dmm", distRight);
    display.println();
    display.printf("Hdg %+.0f", pose.heading);
    display.display();
  }
  if (now - lastLog > 300) {
    lastLog = now;
    Serial.printf("AUTO %s F=%.1f L=%u R=%u H=%.1f st=%d\n",
                  autoStateName(), distanceFront, distLeft, distRight,
                  pose.heading, (int)autoState);
  }
}

void ultrasonicHybridDrive() {
  // A spin is gyro-owned: don't make new decisions until it finishes.
  if (autoState == AUTO_TURN) {
    if (turnUpdate()) {
      showAutoStatus();
      return;
    }
    if (turnFault) {
      stopMotors();
      autoState = AUTO_HALT;
      beep(2);
      Serial.println("AUTO halt: turn polarity fault");
      showAutoStatus();
      return;
    }
    // Re-read the front before trusting the new direction. A corridor wall
    // 7.5 cm from a freshly turned nose is normal, so only treat it as a
    // collision when it is closer than the chassis can recover from.
    readUltrasonic();
    if (distanceFront > 0 && distanceFront < AUTO_TURN_CLEAR_CM) { // fixed collision floor
      stopMotors();
      autoState = AUTO_BACK;
      autoStateStart = millis();
      autoBackSawRoom = false;
      autoRoomSeenAt = 0;
      Serial.println("AUTO turn hit wall");
    } else {
      autoHeading = wrap180(autoHeading + (autoTurnCcw ? 90.0f : -90.0f));
      autoCruiseStart = millis();
      autoState = AUTO_CRUISE;
    }
    showAutoStatus();
    return;
  }

  distLeft = sensorLeft.readRangeContinuousMillimeters();
  distRight = sensorRight.readRangeContinuousMillimeters();
  if (sensorLeft.timeoutOccurred()) distLeft = 65535;
  if (sensorRight.timeoutOccurred()) distRight = 65535;
  readUltrasonic();

  bool frontKnown = (distanceFront > 0);
  bool frontClose = (frontKnown && distanceFront < autoFrontStopCm);
  bool leftRoom  = (distLeft  != 65535 && distLeft  > autoSideRoomMm);
  bool rightRoom = (distRight != 65535 && distRight > autoSideRoomMm);

  // A dead or unplugged HC-SR04 would otherwise look like "wide open" and the
  // robot would drive into the first wall it met. The maze is never 1.7 m
  // clear in a straight line, so a long run of no echo is a fault.
  if (autoState == AUTO_CRUISE || autoState == AUTO_BACK) {
    if (!frontKnown) {
      if (autoNoFrontSince == 0) autoNoFrontSince = millis();
      if (millis() - autoNoFrontSince > 700) {
        stopMotors();
        autoState = AUTO_HALT;
        beep(2);
        Serial.println("AUTO halt: front sensor dead");
        showAutoStatus();
        return;
      }
    } else {
      autoNoFrontSince = 0;
    }
  } else {
    autoNoFrontSince = 0;
  }

  switch (autoState) {
    case AUTO_WAIT:
      stopMotors();
      if (frontKnown) autoSawFront = true;
      if (millis() - autoStateStart >= AUTO_WAIT_MS) {
        if (!autoSawFront) {
          autoState = AUTO_HALT;
          beep(2);
          Serial.println("AUTO halt: front sensor dead at start");
          break;
        }
        autoHeading = pose.heading;
        autoCruiseStart = millis();
        autoState = AUTO_CRUISE;
      }
      break;

    case AUTO_CRUISE: {
      if (frontClose) {
        frontObstacleStreak++;
      } else {
        frontObstacleStreak = 0;
      }

      if (frontObstacleStreak >= 2 || (frontKnown && distanceFront < autoFrontPanicCm)) {
        stopMotors();
        // The nose is already close to the wall, so a 90 degree sweep from
        // here drags a front corner through it even when a side room is
        // visible. Always back first; AUTO_BACK picks the room side and spins
        // only after the chassis centre is clear of the corridor mouth.
        autoState = AUTO_BACK;
        autoStateStart = millis();
        autoBackSawRoom = false;
        autoRoomSeenAt = 0;
        break;
      }

      // Gyro heading hold + gentle side centring. Both are small so a noisy
      // ToF sample cannot yank the wheel hard in a 15 cm corridor.
      float err = wrap180(autoHeading - pose.heading);
      int steer = constrain((int)(err * 1.4f), -22, 22);
      if (distLeft != 65535 && distRight != 65535 &&
          distLeft >= 15 && distRight >= 15 &&
          distLeft <= 250 && distRight <= 250 &&
          abs((int)distLeft - (int)distRight) < 80) {
        int centring = (int)(((int)distLeft - (int)distRight) * 0.12f) * AUTO_SIDE_SIGN;
        steer += constrain(centring, -10, 10);
      }
      steer = constrain(steer, -26, 26);
      // If the nose is badly off-heading and the gyro sees no rotation, the
      // chassis is wedged on a wall. Stop instead of grinding along it.
      if (fabsf(err) > 35.0f && fabsf(gyroYawRate) < 2.0f) {
        if (autoStuckSince == 0) autoStuckSince = millis();
        if (millis() - autoStuckSince > 1200) {
          stopMotors();
          autoState = AUTO_HALT;
          beep(3);
          Serial.println("AUTO halt: wedged");
          break;
        }
      } else {
        autoStuckSince = 0;
      }
      // Short soft start: the first PWM step is what breaks traction and
      // starts the old sideways lurch. Ramp 90 -> 125 over 300 ms.
      int base = autoSpeedPwm;
      unsigned long runFor = millis() - autoCruiseStart;
      if (runFor < AUTO_SOFT_START_MS) {
        base = 90 + (autoSpeedPwm - 90) * (int)runFor / (int)AUTO_SOFT_START_MS;
      }
      int l = constrain(base - steer, 50, 150);
      int r = constrain(base + steer, 50, 150);
      moveForward(l, r);
      break;
    }

    case AUTO_BACK: {
      moveBackward(autoBackPwm, autoBackPwm);
      unsigned long elapsed = millis() - autoStateStart;

      if (!autoBackSawRoom && elapsed > 150 && (leftRoom || rightRoom)) {
        autoBackSawRoom = true;
        autoRoomSeenAt = millis();
      }
      // Keep backing a little after the rear pod sees the room so the centre
      // of the chassis clears the corridor before the spin.
      if (autoBackSawRoom && millis() - autoRoomSeenAt >= AUTO_BACK_ROOM_SETTLE_MS) {
        stopMotors();
        bool goLeft = leftRoom && (!rightRoom || distLeft >= distRight);
        if (goLeft || rightRoom) startAutoTurn(goLeft);
        else { autoState = AUTO_HALT; beep(2); }
        break;
      }

      if (elapsed >= AUTO_BACK_MAX_MS) {
        stopMotors();
        autoState = AUTO_HALT;
        beep(2);
        Serial.println("AUTO halt: no room behind");
      }
      break;
    }

    case AUTO_HALT:
    default:
      stopMotors();
      break;
  }

  showAutoStatus();
}

// -------------------- Neural drive --------------------
// The net was trained offline (ml/train_policy.py) to copy a wall follower.
// It gets the three distances, the distance deltas, the gyro rate and its
// previous speed, and returns one wheel command per side.
static int netPwm(float v) {
  int p = (int)(v * 200.0f);
  if (p > 0 && p < 22) p = 22;
  if (p < 0 && p > -22) p = -22;
  return p;
}

void neuralDrive() {
  static unsigned long lastRead = 0, lastDraw = 0;
  if (millis() - lastRead < 40) return; // 25 Hz is plenty
  lastRead = millis();

  distLeft = sensorLeft.readRangeContinuousMillimeters();
  distRight = sensorRight.readRangeContinuousMillimeters();
  if (sensorLeft.timeoutOccurred()) distLeft = 65535;
  if (sensorRight.timeoutOccurred()) distRight = 65535;
  readUltrasonic();

  float f = (distanceFront > 0) ? distanceFront * 10.0f : 1200.0f;
  float l = (distLeft != 65535) ? (float)distLeft : 800.0f;
  float r = (distRight != 65535) ? (float)distRight : 800.0f;
  f = constrain(f, 0.0f, 1200.0f);
  l = constrain(l, 0.0f, 800.0f);
  r = constrain(r, 0.0f, 800.0f);

  float in[NN_IN] = {
    f / 1200.0f,
    l / 800.0f,
    r / 800.0f,
    constrain((r - l) / 800.0f, -1.0f, 1.0f),
    constrain((l - nnPrevL) / 150.0f, -1.0f, 1.0f),
    constrain((r - nnPrevR) / 150.0f, -1.0f, 1.0f),
    constrain(gyroYawRate / 120.0f, -1.0f, 1.0f),
    max(0.0f, (nnOutL + nnOutR) * 0.5f),
  };
  nnPrevL = l;
  nnPrevR = r;

  float out[NN_OUT];
  nnPolicy(in, out);

  nnOutL += (out[0] - nnOutL) * 0.5f;
  nnOutR += (out[1] - nnOutR) * 0.5f;

  if (distanceFront > 0 && distanceFront < 7.0f) {
    stopMotors(); // 70 mm, don't trust the net that close
  } else {
    setWheels(netPwm(nnOutL), netPwm(nnOutR));
  }

  if (millis() - lastDraw > 200) {
    lastDraw = millis();
    showNeuralPage();
  }
}

// -------------------- Pose Estimation (Dead Reckoning) --------------------
void calibrateGyroBias() {
  Serial.println("Calibrating gyro bias, keep robot still...");
  const int samples = 200;
  float sum = 0;
  for (int i = 0; i < samples; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sum += g.gyro.z * 180.0 / PI; // deg/s
    delay(5);
  }
  gyroZBiasDegPerSec = sum / samples;
  Serial.printf("Gyro Z bias: %.3f deg/s\n", gyroZBiasDegPerSec);
}

// 1.0 = left wheel untouched. The value is a multiplier, not an offset,
// so a motor that is 5% slow stays corrected at every speed.
void loadMotorBalance() {
  prefs.begin("maze", false);
  motorBalance = prefs.isKey("balance") ? prefs.getFloat("balance", 1.0f) : 1.0f;
  driveInvert = prefs.isKey("invert") ? prefs.getBool("invert", false) : true;
  webSpeed = prefs.getInt("speed", webSpeed);
  rcSteerPct = prefs.getInt("steer", rcSteerPct);
  rcRampPwmPerSec = prefs.getInt("ramp", rcRampPwmPerSec);
  rcWatchdogMs = prefs.getInt("wdog", rcWatchdogMs);
  autoSpeedPwm = prefs.getInt("aspd", autoSpeedPwm);
  autoBackPwm = prefs.getInt("abck", autoBackPwm);
  autoTurnPwm = prefs.getInt("atrn", autoTurnPwm);
  autoFrontStopCm = prefs.getFloat("astp", autoFrontStopCm);
  autoSideRoomMm = prefs.getInt("asid", autoSideRoomMm);
  autoTurnDeg = prefs.getFloat("atdg", autoTurnDeg);
  prefs.end();
  motorBalance = constrain(motorBalance, 0.50f, 1.60f);
  webSpeed = constrain(webSpeed, 0, 255);
  rcSteerPct = constrain(rcSteerPct, 0, 100);
  rcRampPwmPerSec = constrain(rcRampPwmPerSec, 100, 4000);
  rcWatchdogMs = constrain(rcWatchdogMs, 300, 5000);
  autoSpeedPwm = constrain(autoSpeedPwm, 70, 200);
  autoBackPwm = constrain(autoBackPwm, 70, 200);
  autoTurnPwm = constrain(autoTurnPwm, 60, 160);
  autoFrontStopCm = constrain(autoFrontStopCm, 5.0f, 40.0f);
  autoSideRoomMm = constrain(autoSideRoomMm, 30, 300);
  autoTurnDeg = constrain(autoTurnDeg, 45.0f, 180.0f);
  Serial.printf("motor balance: %.3f\n", motorBalance);
  Serial.printf("drive invert: %s\n", driveInvert ? "on" : "off");
}

// One NVS write for every tunable, used by the /config endpoint.
void saveTuning() {
  prefs.begin("maze", false);
  prefs.putInt("speed", webSpeed);
  prefs.putFloat("balance", motorBalance);
  prefs.putBool("invert", driveInvert);
  prefs.putInt("steer", rcSteerPct);
  prefs.putInt("ramp", rcRampPwmPerSec);
  prefs.putInt("wdog", (int)rcWatchdogMs);
  prefs.putInt("aspd", autoSpeedPwm);
  prefs.putInt("abck", autoBackPwm);
  prefs.putInt("atrn", autoTurnPwm);
  prefs.putFloat("astp", autoFrontStopCm);
  prefs.putInt("asid", autoSideRoomMm);
  prefs.putFloat("atdg", autoTurnDeg);
  prefs.end();
  balanceDirty = false;
  lastBalanceSave = millis();
}

void resetTuning() {
  webSpeed = 130;
  motorBalance = 1.0f;
  driveInvert = true;
  rcSteerPct = 65;
  rcRampPwmPerSec = 800;
  rcWatchdogMs = 800;
  autoSpeedPwm = 125;
  autoBackPwm = 110;
  autoTurnPwm = 90;
  autoFrontStopCm = 9.0f;
  autoSideRoomMm = 55;
  autoTurnDeg = 88.0f;
  saveTuning();
}

void saveDriveInvert() {
  prefs.begin("maze", false);
  prefs.putBool("invert", driveInvert);
  prefs.end();
}

void saveMotorBalance() {
  prefs.begin("maze", false);
  prefs.putFloat("balance", motorBalance);
  prefs.end();
  balanceDirty = false;
  lastBalanceSave = millis();
  Serial.printf("motor balance saved: %.3f\n", motorBalance);
}

// Five short straight bursts in open space. Each one measures the average yaw
// rate and nudges the left side until the robot stops turning on its own.
void calibrateMotorBalance() {
  stopMotors();
  readUltrasonic();
  if (distanceFront > 0 && distanceFront < 120) {
    if (voiceRec) voiceCancel();
    if (currentPage == VOICE_PAGE) deinitMic();
    currentPage = 4;
    showWrapped("TRIM", "need 1.2m clear ahead");
    return;
  }

  if (voiceRec) voiceCancel();
  if (currentPage == VOICE_PAGE) deinitMic();
  showWrapped("TRIM", "keep still...");
  calibrateGyroBias();
  beep(1);

  for (int run = 0; run < 5; run++) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.printf("TRIM RUN %d/5\n", run + 1);
    display.printf("L %+.1f%%\n", (motorBalance - 1.0f) * 100.0f);
    display.display();

    moveForward(130, 130);
    unsigned long start = millis();
    float yawSum = 0;
    int yawN = 0;
    while (millis() - start < 700) {
      sensors_event_t a, g, t;
      mpu.getEvent(&a, &g, &t);
      if (millis() - start > 150) {
        yawSum += (g.gyro.z * 180.0 / PI) - gyroZBiasDegPerSec;
        yawN++;
      }
      delay(20);
    }
    stopMotors();
    delay(300);

    float avgYaw = yawN ? (yawSum / yawN) : 0;
    float step = constrain(avgYaw * 0.0015f, -0.03f, 0.03f);
    motorBalance = constrain(motorBalance + step, 0.75f, 1.25f);
    Serial.printf("trim run %d: yaw %.1f -> %.3f\n", run + 1, avgYaw, motorBalance);
  }

  saveMotorBalance();
  currentPage = 4; // park on pose so nothing starts driving again
  showPosePage();
  beep(2);
  Serial.printf("trim done: L %+.1f%%\n", (motorBalance - 1.0f) * 100.0f);
}

// Rough translation speed from the last wheel command. The two speed
// constants were measured at SPEED_CAL_PWM, so a faster web/laptop burst
// doesn't pretend the robot is still crawling.
float driveSpeedEstimate() {
  if (driveState != DRIVE_FORWARD && driveState != DRIVE_BACKWARD) return 0;
  float avgPwm = (pwmLeft + pwmRight) * 0.5f;
  float speed = (driveState == DRIVE_FORWARD) ? FORWARD_SPEED_MM_S : -BACKWARD_SPEED_MM_S;
  return speed * (avgPwm / SPEED_CAL_PWM);
}

// Integrates gyro yaw rate into heading, and (very roughly) advances x/y
// based on which drive state is active and the calibrated speed constants.
// Call every loop() iteration, unconditionally.
void updatePose() {
  unsigned long nowMicros = micros();
  if (lastPoseMicros == 0) { lastPoseMicros = nowMicros; return; }
  // Throttle MPU reads to 50Hz: every-loop reads hammer a flaky I2C bus
  // (error flood) and 50Hz is plenty for gyro integration. dt is measured
  // between actual reads so no rotation is lost.
  if (nowMicros - lastPoseMicros < 20000) return;
  float dt = (nowMicros - lastPoseMicros) / 1000000.0f; // seconds
  lastPoseMicros = nowMicros;
  if (dt <= 0 || dt > 1.0f) return; // guard against overflow/first-run glitches

  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  lastAx = a.acceleration.x;
  lastAy = a.acceleration.y;
  lastAz = a.acceleration.z;
  lastGx = g.gyro.x * 180.0f / PI;
  lastGy = g.gyro.y * 180.0f / PI;
  lastGz = g.gyro.z * 180.0f / PI;
  float yawRateDegPerSec = (g.gyro.z * 180.0 / PI) - gyroZBiasDegPerSec;
  gyroYawRate = yawRateDegPerSec;
  pose.heading += yawRateDegPerSec * dt;
  if (pose.heading > 180) pose.heading -= 360;
  if (pose.heading < -180) pose.heading += 360;

  // Straight command + non-zero yaw = the wheels are not matched. Integrate
  // the error over a second and trim the left side a little. Slow on
  // purpose: a bump or a single bad gyro sample shouldn't move the value.
  if (straightCmd && driveState == DRIVE_FORWARD &&
      webHoldDir == 'S' && !straightTestActive && !wheelTestId) {
    trimYawSum += yawRateDegPerSec * dt;
    trimRunTime += dt;
    if (trimRunTime >= 1.0f) {
      float avgYaw = trimYawSum / trimRunTime;
      if (fabs(avgYaw) > 1.5f) {
        // Positive yaw = turning left (CCW), so the left wheel is the slow
        // one and its scale has to go up. Flipping the trim to the other
        // wheel means flipping this sign too.
        float step = constrain(avgYaw * 0.0015f, -0.025f, 0.025f);
        float nextBalance = constrain(motorBalance + step, 0.75f, 1.25f);
        if (fabs(nextBalance - motorBalance) > 0.0005f) {
          motorBalance = nextBalance;
          balanceDirty = true;
          Serial.printf("trim: yaw %.1f deg/s, balance %.3f\n", avgYaw, motorBalance);
        }
      }
      trimYawSum = 0;
      trimRunTime = 0;
    }
  } else {
    trimYawSum = 0;
    trimRunTime = 0;
  }
  if (balanceDirty && millis() - lastBalanceSave > 5000) saveMotorBalance();

  float speed = driveSpeedEstimate();

  if (speed != 0) {
    float headingRad = pose.heading * PI / 180.0f;
    pose.x += speed * dt * cos(headingRad);
    pose.y += speed * dt * sin(headingRad);
  }
}

// Simple constant-velocity extrapolation from current state — not a trained
// model, just physics. See chat notes on why this is the right first step
// before a neural net.
void predictPosition(float secondsAhead, float &predX, float &predY) {
  float speed = driveSpeedEstimate();
  float headingRad = pose.heading * PI / 180.0f;
  predX = pose.x + speed * secondsAhead * cos(headingRad);
  predY = pose.y + speed * secondsAhead * sin(headingRad);
}

// -------------------- WiFi (STA + fallback AP, mDNS, OTA) --------------------
// Connecting happens in the background. setupWifi() never blocks: the web
// server is live on the fallback AP immediately, and the robot retries the
// phone hotspot every 20 s until it joins.
void wifiBegin() {
#ifdef WIFI_BSSID
  uint8_t b[6] = WIFI_BSSID;
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str(), WIFI_CHANNEL, b);
#else
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
#endif
}

void setupWifi() {
  prefs.begin("maze", false);
  wifiSsid = prefs.isKey("ssid") ? prefs.getString("ssid", WIFI_SSID) : String(WIFI_SSID);
  wifiPass = prefs.isKey("pass") ? prefs.getString("pass", WIFI_PASS) : String(WIFI_PASS);
  prefs.end();

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  apIP = WiFi.softAPIP().toString();
  botIP = apIP;
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  Serial.printf("AP '%s' ip %s\n", AP_SSID, apIP.c_str());

  // OTA and mDNS also work on the fallback AP, so the board can be updated
  // and controlled even when the phone hotspot is unavailable.
  if (MDNS.begin("mazerunner")) {
    MDNS.addService("http", "tcp", 80);
    Serial.println("mdns: http://mazerunner.local");
  }
  ArduinoOTA.setHostname("mazerunner");
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() { stopMotors(); Serial.println("OTA start"); });
  ArduinoOTA.onEnd([]() { Serial.println("OTA end"); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA error %u\n", (unsigned)e); });
  ArduinoOTA.begin();
  otaReady = true;
  Serial.println("ota ready (AP or STA)");

  if (wifiSsid.length() && wifiSsid != "YOUR_WIFI_NAME") {
    wifiBegin();
    Serial.printf("wifi: joining '%s'...\n", wifiSsid.c_str());
    wifiRetryAt = millis() + 20000;
  }
}

void wifiLoop() {
  static int lastStatus = -1;
  int st = (int)WiFi.status();
  if (st != lastStatus) {
    lastStatus = st;
    Serial.printf("wifi status %d\n", st);
  }

  if (st == WL_CONNECTED) {
    String ip = WiFi.localIP().toString();
    if (ip != botIP) {
      botIP = ip;
      Serial.printf("wifi ok: %s rssi %d\n", botIP.c_str(), WiFi.RSSI());
    }
    if (!netServicesStarted) {
      netServicesStarted = true;
      MDNS.begin("mazerunner");
      MDNS.addService("http", "tcp", 80);
      Serial.println("mdns refreshed for STA");
    }
  } else {
    if (netServicesStarted) {
      netServicesStarted = false;
      botIP = apIP;
      Serial.println("wifi lost, AP fallback");
    }
    if (wifiSsid.length() && millis() >= wifiRetryAt) {
      wifiRetryAt = millis() + 20000;
      Serial.printf("wifi retry '%s' (status %d)\n", wifiSsid.c_str(), st);
      wifiBegin();
    }
  }
}

// -------------------- Laptop link --------------------
// The heavy stuff (vosk + ollama) runs on the PC. The robot only posts
// sensor state or a wav file and waits for a short json answer.
void loadLaptopSettings() {
  prefs.begin("maze", false);
  String saved = prefs.isKey("laptop") ? prefs.getString("laptop", "") : "";
  prefs.end();
  if (saved.length()) laptopHost = saved;
  Serial.printf("laptop host: %s\n", laptopHost.length() ? laptopHost.c_str() : "(not set)");
}

String escJson(const String& s) {
  String o;
  o.reserve(s.length() + 8);
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"') o += "'";
    else if (c == '\\') o += '/';
    else if (c == '\n' || c == '\r' || c == '\t') o += ' ';
    else if ((unsigned char)c < 0x20) o += ' ';
    else o += c;
  }
  return o;
}

String jsonField(const String& js, const char* key) {
  String pat = String("\"") + key + "\"";
  int n = js.length();
  int k = -1, from = 0;
  // Find the key itself, not a copy of the name inside some other string.
  while (true) {
    k = js.indexOf(pat, from);
    if (k < 0) return "";
    int c = k + pat.length();
    while (c < n && (js[c] == ' ' || js[c] == '\t' || js[c] == '\r' || js[c] == '\n')) c++;
    if (c < n && js[c] == ':') break;
    from = k + 1;
  }
  int i = js.indexOf(':', k + pat.length());
  if (i < 0) return "";
  i++;
  while (i < n && (js[i] == ' ' || js[i] == '\t' || js[i] == '\r' || js[i] == '\n')) i++;
  if (i >= n) return "";

  // String value: copy until the closing quote, skipping escapes.
  if (js[i] == '"') {
    int e = i + 1;
    while (e < n) {
      if (js[e] == '\\') { e += 2; continue; }
      if (js[e] == '"') break;
      e++;
    }
    return js.substring(i + 1, e);
  }

  // Number/bool/null: stop at the next structural character.
  int e = i;
  while (e < n && js[e] != ',' && js[e] != '}' && js[e] != ']') e++;
  String v = js.substring(i, e);
  v.trim();
  return v;
}

String httpPostJson(const String& url, const String& body, int* code) {
  HTTPClient http;
  http.setConnectTimeout(4000);
  http.setTimeout(20000);
  if (!http.begin(url)) {
    if (code) *code = -1;
    return "";
  }
  http.addHeader("Content-Type", "application/json");
  int c = http.POST((uint8_t*)body.c_str(), body.length());
  String resp = (c > 0) ? http.getString() : "";
  http.end();
  if (code) *code = c;
  Serial.printf("POST %s -> %d\n", url.c_str(), c);
  return resp;
}

String httpPostWav(const String& url, const uint8_t* data, size_t len, int* code) {
  HTTPClient http;
  http.setConnectTimeout(5000);
  http.setTimeout(30000);
  if (!http.begin(url)) {
    if (code) *code = -1;
    return "";
  }
  http.addHeader("Content-Type", "audio/wav");
  int c = http.POST((uint8_t*)data, len);
  String resp = (c > 0) ? http.getString() : "";
  http.end();
  if (code) *code = c;
  Serial.printf("POST wav %u bytes -> %d\n", (unsigned)len, c);
  return resp;
}

void showLaptopPage() {
  String msg = "IP: ";
  msg += laptopHost.length() ? laptopHost : "set it on the web page";
  msg += "\n";
  msg += lastLaptopAction;
  if (lastLaptopThought.length()) {
    msg += "\n";
    msg += lastLaptopThought;
  }
  showWrapped("LAPTOP BRAIN", msg);
}

// Asks the laptop for one action every 2s. Ollama is slow, so the robot
// moves in short bursts and stops in between. Local front distance still
// overrides a forward command, no matter what the model says.
void laptopDrive() {
  static unsigned long last = 0;
  if (millis() - last < 2000) return;
  last = millis();

  distLeft = sensorLeft.readRangeContinuousMillimeters();
  distRight = sensorRight.readRangeContinuousMillimeters();
  if (sensorLeft.timeoutOccurred()) distLeft = 65535;
  if (sensorRight.timeoutOccurred()) distRight = 65535;
  readUltrasonic();

  if (!laptopHost.length()) {
    stopMotors();
    lastLaptopAction = "no laptop ip";
    lastLaptopThought = "open the web page and set it";
    showLaptopPage();
    return;
  }

  String body = "{\"front\":";
  body += String(distanceFront > 0 ? distanceFront * 10.0f : 999);
  body += ",\"left\":";
  body += String(distLeft == 65535 ? 999 : distLeft);
  body += ",\"right\":";
  body += String(distRight == 65535 ? 999 : distRight);
  body += ",\"heading\":";
  body += String(pose.heading, 1);
  body += "}";

  int code = 0;
  String resp = httpPostJson("http://" + laptopHost + ":5000/drive", body, &code);
  if (code <= 0 || code >= 400) {
    stopMotors();
    lastLaptopAction = code ? "laptop error" : "laptop offline";
    lastLaptopThought = code ? (String("http ") + String(code)) : String("run server.py on the pc");
    showLaptopPage();
    return;
  }

  String action = jsonField(resp, "action");
  action.trim();
  action.toLowerCase();
  int speed = jsonField(resp, "speed").toInt();
  if (speed < 60 || speed > 220) speed = 140;
  String thought = jsonField(resp, "thought");
  if (thought.length() > 60) thought = thought.substring(0, 60);

  bool frontClose = (distanceFront > 0 && distanceFront < 15);
  if (action == "forward" && !frontClose) {
    moveForward(speed, speed);
    delay(500);
  } else if (action == "backward") {
    moveBackward(speed, speed);
    delay(500);
  } else if (action == "left") {
    spinCCW(speed, 400);
  } else if (action == "right") {
    spinCW(speed, 400);
  }
  stopMotors();

  lastLaptopAction = action.length() ? action : "no action";
  lastLaptopThought = thought;
  showLaptopPage();
}

// -------------------- Control website --------------------
String escHtml(const String& s) {
  String o = s;
  o.replace("&", "&amp;");
  o.replace("<", "&lt;");
  o.replace(">", "&gt;");
  o.replace("\"", "&quot;");
  o.replace("'", "&#39;");
  return o;
}

static const char HTML_PAGE[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<meta name="theme-color" content="#080d16">
<link rel="manifest" href="/manifest.webmanifest">
<link rel="icon" href="/icon.svg">
<title>MazeRunner</title>
<style>
:root{--bg:#0b0f14;--card:#151c24;--line:#27313d;--fg:#e7edf3;--dim:#8fa0b3;--accent:#4cc2ff;--go:#2ecc71;--stop:#ff5252}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0 auto;max-width:760px;padding:16px;background:var(--bg);color:var(--fg);font-family:system-ui,"Segoe UI",Roboto,sans-serif}
h1{font-size:20px;letter-spacing:.22em;margin:0 0 4px}
#status{font-size:12px;color:var(--dim);margin-bottom:14px}
#dot{display:inline-block;width:8px;height:8px;border-radius:50%;background:#ff5252;margin-right:6px}
#dot.on{background:var(--go);box-shadow:0 0 8px var(--go)}
a.rcbtn{display:flex;align-items:center;justify-content:space-between;gap:8px;margin:0 0 12px;padding:13px 16px;background:linear-gradient(100deg,#0e2531,#101a24);border:1px solid #24586e;border-radius:12px;color:var(--accent);font-weight:650;font-size:14px;letter-spacing:.06em;text-decoration:none}
a.rcbtn span{font-size:11px;color:var(--dim);letter-spacing:.04em}
.grid{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}
.tile{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px}
.k{color:var(--dim);font-size:11px;letter-spacing:.12em}
.v{font-size:26px;font-variant-numeric:tabular-nums;margin-top:2px}
.u{font-size:12px;color:var(--dim)}
.wide{margin-top:10px}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin:14px 0}
button{border:1px solid var(--line);background:var(--card);color:var(--fg);border-radius:12px;padding:16px;font-size:18px;font-weight:600;touch-action:none;user-select:none;cursor:pointer}
button:active,button.held{background:#203040;border-color:var(--accent)}
button.stop{background:#2a1517;border-color:#7a2a2e;color:#ff8b8b}
button.auto{background:#10251a;border-color:#245c3a;color:#7ef0ad}
button.auto.stop{background:#2a1517;border-color:#7a2a2e;color:#ff8b8b}
.row{display:flex;gap:8px;margin-top:10px}
.row button{flex:1;padding:13px;font-size:14px}
.foot{color:var(--dim);font-size:11px;margin-top:16px;line-height:1.5}
input{width:100%;margin:5px 0;padding:11px;border-radius:9px;border:1px solid var(--line);background:#0f151c;color:var(--fg);font-size:15px}
.diag{display:grid;grid-template-columns:1fr 1fr;gap:7px 14px;margin-top:8px;font-size:13px}
.diag div{display:flex;justify-content:space-between;gap:8px;border-bottom:1px solid #1d2530;padding-bottom:4px}
.diag span{color:var(--dim)}
.diag b{font-weight:600;font-variant-numeric:tabular-nums;text-align:right}
.row4{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-top:10px}
.row4 button{padding:11px 4px;font-size:12px}
code{color:var(--accent)}
</style></head><body>
<h1>MAZERUNNER</h1>
<div id="status"><span id="dot"></span><span id="link">connecting...</span></div>
<a class="rcbtn" href="/remote">OPEN REMOTE &#9654;<span>full screen &#183; settings &#183; auto</span></a>
<a class="rcbtn" href="/app" download>GET APP FILE &#8681;<span>save once &#183; works offline</span></a>

<div class="grid">
  <div class="tile"><div class="k">FRONT</div><div><span class="v" id="front">--</span><span class="u"> cm</span></div></div>
  <div class="tile"><div class="k">LEFT</div><div><span class="v" id="left">--</span><span class="u"> mm</span></div></div>
  <div class="tile"><div class="k">RIGHT</div><div><span class="v" id="right">--</span><span class="u"> mm</span></div></div>
  <div class="tile"><div class="k">HEADING</div><div><span class="v" id="heading">--</span><span class="u"> deg</span></div></div>
</div>

<div class="tile wide"><div class="k">MODE</div><div class="v" id="mode" style="font-size:18px">manual</div>
<div class="u" id="meta">trim --</div></div>

<div class="tile wide"><div class="k">LIVE SENSOR DIAGNOSTICS</div>
<div class="diag">
  <div><span>front echo</span><b id="d_fus">--</b></div>
  <div><span>front state</span><b id="d_fok">--</b></div>
  <div><span>left ToF</span><b id="d_lok">--</b></div>
  <div><span>right ToF</span><b id="d_rok">--</b></div>
  <div><span>yaw rate</span><b id="d_yaw">--</b></div>
  <div><span>gyro bias</span><b id="d_bias">--</b></div>
  <div><span>accel x/y/z</span><b id="d_acc">--</b></div>
  <div><span>gyro x/y/z</span><b id="d_gyr">--</b></div>
  <div><span>wheel PWM</span><b id="d_pwm">--</b></div>
  <div><span>drive state</span><b id="d_drive">--</b></div>
  <div><span>test</span><b id="d_test">--</b></div>
  <div><span>wifi</span><b id="d_wifi">--</b></div>
  <div><span>reset</span><b id="d_reset">--</b></div>
  <div><span>heap</span><b id="d_heap">--</b></div>
</div></div>

<div class="pad">
  <div></div><button id="f">&#9650;</button><div></div>
  <button id="l">&#9664;</button><button id="s" class="stop">STOP</button><button id="r">&#9654;</button>
  <div></div><button id="b">&#9660;</button><div></div>
</div>

<div class="row">
  <button id="auto" class="auto">AUTO START</button>
  <button id="autostop" class="auto stop">AUTO STOP</button>
</div>
<div class="row">
  <button id="tm">TRIM -</button>
  <button id="tp">TRIM +</button>
  <button id="tr">TRIM RESET</button>
</div>
<div class="row">
  <button id="inv">SWAP F/B</button>
</div>

<div class="tile wide"><div class="k">INDEPENDENT WHEEL TESTS (0.9 s)</div>
<div class="row4">
  <button data-wheel="1">L fwd</button>
  <button data-wheel="2">L rev</button>
  <button data-wheel="3">R fwd</button>
  <button data-wheel="4">R rev</button>
</div>
<div class="row4">
  <button data-both="f">BOTH fwd</button>
  <button data-both="b">BOTH rev</button>
  <button id="wstop" class="stop">STOP</button>
</div>
<div class="u" style="margin-top:8px">Each wheel runs alone. Watch which wheel spins and which way; the OLED names the active test.</div>
</div>

<div class="tile wide"><div class="k">WIFI</div>
<div class="u" id="wifi">not connected</div>
<form action="/wifi" method="post" style="margin-top:8px">
  <input id="ssid" name="ssid" placeholder="network name (SSID)" autocomplete="off" autocapitalize="none" spellcheck="false">
  <input id="pass" name="pass" type="password" placeholder="password" autocomplete="off">
  <button type="submit" class="auto" style="width:100%">SAVE &amp; CONNECT</button>
</form>
<div class="row">
  <button id="wretry">RETRY WIFI</button>
  <button id="reboot" class="stop">REBOOT</button>
</div>
<div class="u" style="margin-top:8px">The robot joins this network in the background and stays on the fallback AP until it succeeds.</div>
</div>

<div class="foot">
Hold a direction button to drive, release to stop. The robot also stops by itself
if the page goes offline for 8 s.<br>
AP fallback: join <code>MazeRunner</code> / <code>mazerunner123</code>, then open
<code>http://192.168.4.1</code>.
</div>

<script>
const q=id=>document.getElementById(id);
let held=null, keep=null;
const send=(p)=>fetch(p,{cache:'no-store'}).catch(()=>{});
function stopAll(){held=null;clearInterval(keep);send('/drive?dir=S');}
function bindHold(id,dir){
  const b=q(id);
  const down=e=>{e.preventDefault();held=dir;b.classList.add('held');send('/drive?dir='+dir);
    clearInterval(keep);keep=setInterval(()=>{if(held===dir)send('/drive?dir='+dir);},1500);};
  const up=e=>{e.preventDefault();if(held===dir)stopAll();b.classList.remove('held');};
  b.addEventListener('pointerdown',down);
  b.addEventListener('pointerup',up);
  b.addEventListener('pointerleave',up);
  b.addEventListener('pointercancel',up);
  b.addEventListener('contextmenu',e=>e.preventDefault());
}
bindHold('f','F');bindHold('b','B');bindHold('l','L');bindHold('r','R');
q('s').addEventListener('pointerdown',e=>{e.preventDefault();stopAll();});
q('auto').addEventListener('pointerdown',e=>{e.preventDefault();stopAll();send('/auto?on=1');});
q('autostop').addEventListener('pointerdown',e=>{e.preventDefault();stopAll();send('/auto?on=0');});
q('tm').onclick=()=>send('/trim?step=-5');
q('tp').onclick=()=>send('/trim?step=5');
q('tr').onclick=()=>send('/trim?reset=1');
q('inv').onclick=()=>send('/invert');
document.querySelectorAll('[data-wheel]').forEach(b=>b.onclick=()=>send('/test?wheel='+b.dataset.wheel));
document.querySelectorAll('[data-both]').forEach(b=>b.onclick=()=>send('/test?both='+b.dataset.both));
q('wstop').onclick=()=>stopAll();
q('wretry').onclick=()=>send('/wifi?retry=1');
q('reboot').onclick=()=>{if(confirm('Reboot the robot?'))send('/reboot');};
window.addEventListener('blur',stopAll);
window.addEventListener('pagehide',()=>{navigator.sendBeacon('/drive?dir=S');});
async function poll(){
  try{
    const r=await fetch('/sensors',{cache:'no-store'});
    const j=await r.json();
    q('dot').classList.add('on');
    q('link').textContent=j.wifi_connected
      ? ('online  '+j.ip+'  '+j.rssi+' dBm')
      : ('online  AP only  '+j.ap_ip);
    q('front').textContent=j.front>0?Math.round(j.front):'out';
    q('left').textContent=j.left===65535?'out':j.left;
    q('right').textContent=j.right===65535?'out':j.right;
    q('heading').textContent=(j.heading>=0?'+':'')+Math.round(j.heading);
    q('mode').textContent=j.auto?'AUTO '+j.state:'manual';
    q('meta').textContent='trim '+j.trim.toFixed(1)+'%   speed '+j.speed+'   '+j.ip;
    q('inv').textContent='SWAP F/B  ('+(j.inv?'swapped':'normal')+')';
    q('wifi').textContent='network: '+j.ssid+'   address: '+j.ip;
    q('d_fus').textContent=j.front_ok?j.front_us+' us':'no echo';
    q('d_fok').textContent=j.front_ok?'OK':'OUT';
    q('d_lok').textContent=j.left_ok?(j.left+' mm'):'TIMEOUT';
    q('d_rok').textContent=j.right_ok?(j.right+' mm'):'TIMEOUT';
    q('d_yaw').textContent=j.yaw.toFixed(1)+' deg/s';
    q('d_bias').textContent=j.bias.toFixed(2)+' deg/s';
    q('d_acc').textContent=j.ax.toFixed(2)+' '+j.ay.toFixed(2)+' '+j.az.toFixed(2);
    q('d_gyr').textContent=j.gx.toFixed(1)+' '+j.gy.toFixed(1)+' '+j.gz.toFixed(1);
    q('d_pwm').textContent=j.pwm_l+' / '+j.pwm_r;
    q('d_drive').textContent=j.drive;
    q('d_test').textContent=j.wheel_test?('wheel '+j.wheel_test):(j.straight?'straight':'idle');
    q('d_wifi').textContent=j.wifi_connected?('STA '+j.rssi+' dBm'):('AP '+j.ap_ip);
    q('d_reset').textContent=j.reset;
    q('d_heap').textContent=j.heap+' / '+j.min_heap;
  }catch(e){
    q('dot').classList.remove('on');
    q('link').textContent='offline - robot not reachable';
  }
}
setInterval(poll,300);poll();
</script>
</body></html>)HTML";

// Phone-first RC app: full-screen two-thumb layout (throttle stacked on one
// side, LEFT/RIGHT in one row on the other), a settings sheet for every drive
// and autonomy tunable, and an installable/downloadable mode. It streams /rc
// packets; the firmware ramps the PWM and stops the motors after the dead-man
// timeout if the page vanishes.
static const char HTML_REMOTE[] PROGMEM = R"RC(<!doctype html>
<html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="theme-color" content="#080d16">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<meta name="apple-mobile-web-app-title" content="MazeRunner">
<link rel="manifest" href="/manifest.webmanifest">
<link rel="icon" href="/icon.svg">
<link rel="apple-touch-icon" href="/icon.svg">
<title>MazeRunner RC</title>
<style>
:root{
  --bg:#080d16;--panel:#0f1826;--line:#1d2b3f;--fg:#eef6ff;--dim:#8399b3;
  --accent:#6fd3ff;--go:#3ce0a1;--stop:#ff5c72;
  --mint1:#2fe3aa;--mint2:#0fae7d;
  --coral1:#ffb27a;--coral2:#f56a44;
  --sky1:#7fc9ff;--sky2:#3f7df8;
  --violet:#a99bff;--amber:#ffcf7a;
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;height:100%;overflow:hidden;overscroll-behavior:none;background:var(--bg);color:var(--fg);font-family:system-ui,"Segoe UI",Roboto,sans-serif;user-select:none;-webkit-user-select:none}
button,input{font-family:inherit}
button{cursor:pointer;touch-action:manipulation}
.pad{touch-action:none}
.app{position:fixed;inset:0;max-width:900px;margin:0 auto;display:flex;flex-direction:column;gap:8px;padding:calc(9px + env(safe-area-inset-top)) calc(10px + env(safe-area-inset-right)) calc(9px + env(safe-area-inset-bottom)) calc(10px + env(safe-area-inset-left));background:radial-gradient(120% 90% at 50% -12%,#132742 0,#0a1120 48%,#080d16 100%)}
.app::before{content:"";position:absolute;left:0;right:0;top:0;height:2px;background:linear-gradient(90deg,var(--mint1),var(--sky1),var(--violet),var(--coral1));opacity:.85}
header{flex:0 0 auto;height:40px;display:flex;align-items:center;gap:8px;min-width:0}
.iconbtn{flex:0 0 auto;display:grid;place-items:center;width:34px;height:34px;border-radius:10px;border:1px solid var(--line);background:#0e1725;color:var(--dim);text-decoration:none;font-size:19px;line-height:1;padding:0;transition:filter .08s}
.iconbtn:active{filter:brightness(1.35)}
.brand{font-size:13px;font-weight:800;letter-spacing:.2em;white-space:nowrap;min-width:0}
.brand b{color:var(--go);font-weight:800}
.brand em{font-style:normal;font-size:9px;letter-spacing:.12em;color:var(--accent);border:1px solid #234057;background:#0a1a27;border-radius:5px;padding:2px 5px;margin-left:6px;vertical-align:2px}
.link{margin-left:auto;display:flex;align-items:center;gap:6px;font-size:9px;letter-spacing:.06em;color:var(--dim);white-space:nowrap;min-width:0;overflow:hidden;background:#0c1624;border:1px solid var(--line);border-radius:999px;padding:5px 9px}
#dot{flex:0 0 auto;width:7px;height:7px;border-radius:50%;background:var(--stop)}
#dot.on{background:var(--go);box-shadow:0 0 9px var(--go)}
.dash{flex:0 0 auto;display:grid;grid-template-columns:repeat(4,1fr);gap:8px}
.dash>div{padding:5px 10px;border:1px solid var(--line);border-radius:12px;background:var(--panel);min-width:0}
.dash span{display:block;font-size:8px;letter-spacing:.14em;color:var(--dim);white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.dash>div:nth-child(1) span{color:var(--mint1)}
.dash>div:nth-child(2) span{color:var(--sky1)}
.dash>div:nth-child(3) span{color:var(--violet)}
.dash>div:nth-child(4) span{color:var(--amber)}
.dash b{font-size:15px;font-variant-numeric:tabular-nums;font-weight:650;white-space:nowrap}
.dash i{font-style:normal;font-size:9px;color:var(--dim);margin-left:1px}
.speedrow{flex:0 0 auto;display:flex;align-items:center;gap:10px;background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:2px 11px;height:36px}
.speedrow span{font-size:9px;letter-spacing:.14em;color:var(--dim);white-space:nowrap}
.speedrow b{width:32px;text-align:right;font-variant-numeric:tabular-nums;font-size:13px;color:var(--accent)}
.speedrow span{margin-right:auto}
.stepper{display:flex;justify-content:flex-end;gap:8px}
.stepper button,.speedrow button{min-width:44px;border:1px solid var(--line);border-radius:8px;background:#0a1421;color:var(--fg);font-size:17px;font-weight:700}
.stepper button{min-height:40px}
.speedrow button{min-height:28px}
.stage{flex:1 1 0;min-height:0;display:flex;flex-direction:column;justify-content:center}
main{width:100%;height:100%;max-width:640px;max-height:420px;min-height:0;display:grid;gap:10px;margin:0 auto}
@media (orientation:landscape){main{grid-template-columns:1fr 1fr}}
@media (orientation:portrait){main{grid-template-rows:1fr 1fr}}
@media (orientation:landscape){
  main{max-width:none;grid-template-columns:minmax(0,1fr) minmax(0,1fr)}
  main .rocker.v{align-items:flex-start}
  main .rocker.h{justify-content:flex-end}
  main.swap .rocker.h{order:-1;justify-content:flex-start}
  main.swap .rocker.v{align-items:flex-end}
  main.lower .rocker.v{justify-content:flex-end}
  main.lower .rocker.h{align-items:flex-end}
}
.rocker{display:grid;gap:8px;min-width:0;min-height:0;padding:6px;border:1px solid #1b2a3e;border-radius:24px;background:linear-gradient(180deg,#0d1624,#0a111d);box-shadow:inset 0 1px 0 #ffffff08,0 10px 24px #0004}
.rocker.v{display:flex;flex-direction:column;justify-content:center;align-items:center;gap:8px}
.rocker.h{display:flex;justify-content:center;align-items:center;gap:8px}
.pad{position:relative;display:flex;align-items:center;justify-content:center;flex:0 0 auto;width:var(--pad,110px);height:var(--pad,110px);padding:0;border:1px solid transparent;border-radius:22%;overflow:hidden;color:#fff;box-shadow:inset 0 1px 0 #ffffff30,0 6px 14px #0004;transition:filter .08s,transform .06s,box-shadow .08s}
.pad svg{width:clamp(26px,42%,52px);height:clamp(26px,42%,52px);stroke:currentColor;stroke-width:2.8;fill:none;stroke-linecap:round;stroke-linejoin:round;filter:drop-shadow(0 2px 4px #0005);transition:transform .08s}
.pad .tag{position:absolute;left:0;right:0;bottom:8px;text-align:center;font-size:clamp(8px,1.5vmin,11px);letter-spacing:.18em;color:inherit;opacity:.78;font-weight:600;pointer-events:none;white-space:nowrap}
.pad:active{filter:brightness(1.1)}
.pad.pressed{transform:scale(.985);filter:saturate(1.2) brightness(1.12);box-shadow:inset 0 0 0 2px #ffffff55,0 0 22px #ffffff22}
.pad.pressed svg{transform:scale(1.08)}
#fwd{background:linear-gradient(155deg,var(--mint1),var(--mint2));color:#043b2a}
#rev{background:linear-gradient(155deg,var(--coral1),var(--coral2));color:#4a1a0a}
#left,#right{background:linear-gradient(155deg,var(--sky1),var(--sky2));color:#082448}
#fwd .tag,#rev .tag{letter-spacing:.15em}
.actions{flex:0 0 auto;height:clamp(54px,9vh,76px);display:grid;grid-template-columns:1fr 1.8fr 1fr;gap:10px}
.actions button{border-radius:16px;font-weight:800;border:1px solid var(--line);touch-action:none;transition:filter .08s,transform .06s,box-shadow .1s}
.actions button:active{filter:brightness(1.15);transform:translateY(1px)}
#stop{background:linear-gradient(155deg,#ff5f75,#e92f4e);border-color:#ff8a9a55;color:#fff;font-size:clamp(16px,3.1vh,24px);letter-spacing:.2em;box-shadow:inset 0 1px 0 #ffffff40,0 8px 20px #e92f4e33}
#stop:active{box-shadow:inset 0 1px 0 #ffffff40,0 0 26px #ff5c7266}
#auto{background:linear-gradient(160deg,#0f2333,#0a1622);border-color:#26425c;color:var(--accent);font-size:clamp(10px,1.7vh,13px);letter-spacing:.08em}
#auto.on{background:linear-gradient(160deg,#3a2a12,#241a0b);border-color:#8a6532;color:var(--amber)}
#spdbtn{background:linear-gradient(160deg,#0f2333,#0a1622);border-color:#26425c;color:var(--dim);font-size:clamp(8px,1.5vh,10px);letter-spacing:.12em;line-height:1.2}
#spdbtn b{display:block;font-size:clamp(14px,2.6vh,19px);color:var(--fg);font-variant-numeric:tabular-nums}
@media (max-height:430px){
  .app{gap:6px;padding:calc(5px + env(safe-area-inset-top)) calc(8px + env(safe-area-inset-right)) calc(5px + env(safe-area-inset-bottom)) calc(8px + env(safe-area-inset-left))}
  header{height:32px}
  .iconbtn{width:30px;height:30px;border-radius:9px;font-size:17px}
  .brand{font-size:11px;letter-spacing:.16em}
  .brand em{display:none}
  .link{font-size:9px;padding:4px 8px}
  .dash,.speedrow{display:none}
  main{gap:8px}
  .rocker{gap:7px;padding:6px;border-radius:20px}
  .actions{height:50px;gap:8px}
  .pad{border-radius:15px}
  .pad .tag{bottom:5px;font-size:8px;letter-spacing:.12em}
}
@media (max-height:250px){
  .pad .tag{display:none}
  .actions{height:46px}
  #spdbtn b{display:inline;font-size:12px;margin-left:3px}
}
.sheet,.connect{position:fixed;inset:0;z-index:30;background:var(--bg);display:flex;flex-direction:column;transform:translateY(102%);transition:transform .24s ease;touch-action:pan-y}
.sheet.open,.connect.open{transform:none}
.sheet-head,.connect-head{flex:0 0 auto;height:calc(52px + env(safe-area-inset-top));padding:env(safe-area-inset-top) 14px 0;display:flex;align-items:center;gap:10px;border-bottom:1px solid var(--line);background:#0a1320}
.sheet-head h2,.connect-head h2{margin:0;font-size:12px;letter-spacing:.2em;font-weight:800;color:var(--fg)}
.sheet-head .x,.connect-head .x{margin-left:auto;width:36px;height:36px;border-radius:10px;border:1px solid var(--line);background:var(--panel);color:var(--dim);font-size:20px;line-height:1;padding:0}
.sheet-body{flex:1 1 auto;overflow-y:auto;overscroll-behavior-y:contain;-webkit-overflow-scrolling:touch;padding:12px 12px calc(28px + env(safe-area-inset-bottom));touch-action:pan-y}
.card{background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:10px 12px 12px;margin-bottom:10px}
.card h3{margin:2px 0 9px;font-size:10px;letter-spacing:.2em;color:var(--accent);font-weight:750}
.ctl{display:block;margin:0 0 11px}
.ctl:last-child{margin-bottom:0}
.ctl .top{display:flex;align-items:baseline;gap:8px;margin-bottom:3px}
.ctl .top span{font-size:11px;color:#c9d9e9;letter-spacing:.03em}
.ctl .top b{margin-left:auto;font-size:12px;color:var(--accent);font-variant-numeric:tabular-nums}
.row{display:flex;align-items:center;gap:10px;min-height:34px;font-size:11px;color:#c9d9e9}
.row+.row{border-top:1px solid #172436}
.row b{margin-left:auto;font-size:12px;font-weight:600;color:var(--fg);text-align:right;font-variant-numeric:tabular-nums}
.row input[type=text],.row input[type=password]{margin-left:auto;width:58%;min-width:0;background:#0a1421;border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:7px 9px;font-size:12px;outline:none;touch-action:auto;user-select:text;-webkit-user-select:text}
.tog{width:58px;height:30px;border-radius:9px;border:1px solid var(--line);background:#0a1421;color:var(--dim);font-size:10px;font-weight:750;letter-spacing:.08em}
.tog.on{background:#0d2a20;border-color:#2b7a55;color:var(--go)}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:7px}
.grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:7px}
.sbtn{min-height:38px;border-radius:10px;border:1px solid var(--line);background:#0e1a29;color:#c9d9e9;font-size:10px;font-weight:700;letter-spacing:.06em;padding:4px}
.sbtn:active{filter:brightness(1.3)}
.sbtn.green{border-color:#2b7a55;color:var(--go);background:#0b1e17}
.sbtn.red{border-color:#7c3340;color:#ff9aa8;background:#241018}
.sbtn.blue{border-color:#2a527a;color:var(--sky1);background:#0a1a29}
.note{font-size:10px;line-height:1.5;color:var(--dim);margin:8px 0 0}
.bigbtn{display:block;width:100%;text-align:center;text-decoration:none;padding:12px;border-radius:11px;border:1px solid #2a527a;background:linear-gradient(#12303d,#0a1c29);color:#c9edff;font-size:11px;font-weight:750;letter-spacing:.12em}
.bigbtn:active{filter:brightness(1.3)}
.hidden{display:none!important}
.connect-head{height:calc(64px + env(safe-area-inset-top));justify-content:center}
.connect-body{flex:1;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:12px;padding:24px;text-align:center}
.connect-body .logo{width:84px;height:84px;border-radius:20px}
.connect-body h1{margin:0;font-size:17px;letter-spacing:.18em}
.connect-body p{margin:0;font-size:11px;line-height:1.6;color:var(--dim);max-width:300px}
.connect-body input{width:min(300px,84vw);background:#0a1421;border:1px solid var(--line);border-radius:11px;color:var(--fg);padding:12px 14px;font-size:15px;text-align:center;outline:none;touch-action:auto;user-select:text;-webkit-user-select:text}
.connect-body .go{width:min(300px,84vw);padding:13px;border-radius:11px;border:1px solid #2b7a55;background:linear-gradient(#0f2f22,#0a1c13);color:var(--go);font-size:12px;font-weight:800;letter-spacing:.14em}
.connect-body .go:disabled{opacity:.5}
#connectMsg{min-height:16px;font-size:10px;color:#ff9aa8}
.toast{position:fixed;left:50%;bottom:calc(16px + env(safe-area-inset-bottom));transform:translate(-50%,20px);z-index:50;background:#0d1a28;border:1px solid #2a527a;color:#d6f3ff;font-size:11px;padding:9px 15px;border-radius:10px;opacity:0;pointer-events:none;transition:opacity .18s,transform .18s;white-space:nowrap;max-width:92vw;overflow:hidden;text-overflow:ellipsis}
.toast.show{opacity:1;transform:translate(-50%,0)}
</style></head><body>
<div class="app">
  <header>
    <a class="iconbtn" href="/" aria-label="back">&#8249;</a>
    <div class="brand">MAZE<b>RUNNER</b><em>RC</em></div>
    <div class="link"><span id="dot"></span><span id="linktxt">--</span></div>
    <button class="iconbtn" id="gear" aria-label="settings">&#9881;</button>
  </header>

  <div class="dash">
    <div><span>FRONT</span><b id="h_front">--</b></div>
    <div><span>LEFT</span><b id="h_left">--</b></div>
    <div><span>RIGHT</span><b id="h_right">--</b></div>
    <div><span>HEADING</span><b><span id="h_head">--</span><i>&#176;</i></b></div>
  </div>

  <div class="speedrow"><span>SPEED</span><button id="speedDown" aria-label="Decrease speed">−</button><b id="spdv">130</b><button id="speedUp" aria-label="Increase speed">+</button></div>

  <div class="stage">
    <main>
      <section class="rocker v" aria-label="throttle">
        <button class="pad" id="fwd" data-dir="fwd">
          <svg viewBox="0 0 24 24"><path d="M5 15l7-7 7 7"/></svg>
          <span class="tag">FORWARD</span>
        </button>
        <button class="pad" id="rev" data-dir="rev">
          <svg viewBox="0 0 24 24" style="transform:rotate(180deg)"><path d="M5 15l7-7 7 7"/></svg>
          <span class="tag">REVERSE</span>
        </button>
      </section>
      <section class="rocker h" aria-label="steering">
        <button class="pad" id="left" data-dir="left">
          <svg viewBox="0 0 24 24" style="transform:rotate(-90deg)"><path d="M5 15l7-7 7 7"/></svg>
          <span class="tag">LEFT</span>
        </button>
        <button class="pad" id="right" data-dir="right">
          <svg viewBox="0 0 24 24" style="transform:rotate(90deg)"><path d="M5 15l7-7 7 7"/></svg>
          <span class="tag">RIGHT</span>
        </button>
      </section>
    </main>
  </div>

  <div class="actions">
    <button id="auto">AUTO</button>
    <button id="stop">STOP</button>
    <button id="spdbtn">SPD<b id="spdbtnv">130</b></button>
  </div>
</div>

<div class="sheet" id="sheet">
  <div class="sheet-head"><h2>SETTINGS</h2><button class="x" id="sheetClose">&#215;</button></div>
  <div class="sheet-body">
    <div class="card">
      <h3>CONNECTION</h3>
      <div class="row"><span>Robot</span><b id="set_ip">--</b></div>
      <div class="row"><span>WiFi</span><b id="set_ssid">--</b></div>
      <div class="row"><span>Signal</span><b id="set_rssi">--</b></div>
      <div class="row hidden" id="baseRow"><span>Address</span><input type="text" id="set_base" placeholder="192.168.4.1" autocapitalize="off" autocomplete="off" spellcheck="false"></div>
      <div class="row"><span>Link</span><b id="set_link">--</b></div>
    </div>

    <div class="card">
      <h3>DRIVE</h3>
      <div id="driveCfg"></div>
      <div class="row"><span>Straight-line correction</span><b id="trimValue">--</b></div>
      <div class="grid2">
        <button class="sbtn blue" id="driftLeft">PULLS LEFT (+2%)</button>
        <button class="sbtn blue" id="driftRight">PULLS RIGHT (−2%)</button>
      </div>
      <div class="note">Tap the direction it pulls, then drive straight to check.</div>
      <div class="row"><span>Direction</span><button class="tog" id="c_inv">--</button></div>
      <div class="row"><span>Wheel test (tap)</span></div>
      <div class="grid2">
        <button class="sbtn blue" data-wheel="1">LEFT FWD</button>
        <button class="sbtn blue" data-wheel="2">LEFT REV</button>
        <button class="sbtn blue" data-wheel="3">RIGHT FWD</button>
        <button class="sbtn blue" data-wheel="4">RIGHT REV</button>
      </div>
      <div class="note">The stick mixes throttle and steering, so holding forward and a turn together makes an arc.</div>
    </div>

    <div class="card">
      <h3>LANDSCAPE BUTTONS</h3>
      <label class="row"><span>Throttle side</span><select id="throttleSide"><option value="left">Left</option><option value="right">Right</option></select></label>
      <label class="row"><span>Button height</span><select id="buttonHeight"><option value="middle">Middle</option><option value="lower">Lower</option></select></label>
    </div>

    <div class="card">
      <h3>AUTONOMY</h3>
      <div id="autoCfg"></div>
      <div class="grid2" style="margin-top:4px">
        <button class="sbtn green" id="btnAutoTrim">AUTO TRIM</button>
        <button class="sbtn blue" id="btnGyro">CAL GYRO</button>
      </div>
      <div class="note">Auto trim needs 1.2 m of clear floor. Gyro calibration needs the robot completely still.</div>
    </div>

    <div class="card webonly">
      <h3>NETWORK</h3>
      <div class="row"><span>SSID</span><input type="text" id="wifi_ssid" placeholder="WiFi name" autocapitalize="off" autocomplete="off" spellcheck="false"></div>
      <div class="row"><span>Password</span><input type="password" id="wifi_pass" placeholder="WiFi password" autocomplete="off"></div>
      <div class="grid2" style="margin-top:9px">
        <button class="sbtn green" id="btnWifi">SAVE WIFI</button>
        <button class="sbtn" id="btnRetry">RETRY WIFI</button>
      </div>
      <div class="note">The robot keeps its own fallback AP: MazeRunner / mazerunner123. OTA is at /update.</div>
    </div>

    <div class="card">
      <h3>APP</h3>
      <a class="bigbtn webonly" href="/app" download id="btnDownload">DOWNLOAD APP FILE</a>
      <div class="grid2" style="margin-top:8px">
        <button class="sbtn blue" id="btnFull">FULLSCREEN</button>
        <button class="sbtn" id="btnHome">HOME SCREEN TIP</button>
      </div>
      <div class="note" id="appNote">Save the app file once, then open it any time without internet. It remembers the robot address and reconnects over WiFi.</div>
    </div>

    <div class="card">
      <h3>ROBOT</h3>
      <div class="row"><span>Uptime</span><b id="set_uptime">--</b></div>
      <div class="row"><span>Heap</span><b id="set_heap">--</b></div>
      <div class="row"><span>Reset</span><b id="set_reset">--</b></div>
      <div class="grid2" style="margin-top:9px">
        <button class="sbtn red" id="btnReboot">REBOOT</button>
        <button class="sbtn red" id="btnFactory">RESET SETTINGS</button>
      </div>
      <div class="note">Settings are stored in the ESP32 and survive a reboot.</div>
    </div>
  </div>
</div>

<div class="connect" id="connect">
  <div class="connect-head"><h2>CONNECT</h2><button class="x" id="connectClose">&#215;</button></div>
  <div class="connect-body">
    <svg class="logo" viewBox="0 0 192 192" xmlns="http://www.w3.org/2000/svg"><rect width="192" height="192" rx="42" fill="#0b151d"/><path d="M34 42h124v108H34z" fill="#0d1922" stroke="#37d2ff" stroke-width="8"/><path d="M34 76h44v-34M78 110h44V76M122 144h36v-34" fill="none" stroke="#1f6f8b" stroke-width="8"/><circle cx="56" cy="56" r="10" fill="#39e08a"/><path d="M58 132l18-30 14 18 12-24 20 36" fill="none" stroke="#eaf3f8" stroke-width="9" stroke-linecap="round" stroke-linejoin="round"/></svg>
    <h1>MAZERUNNER</h1>
    <p>Enter the robot address shown on its screen or in your WiFi settings. Usually <b>192.168.4.1</b> on the robot's own AP, or the hotspot IP.</p>
    <input type="text" id="addr" placeholder="192.168.4.1" autocapitalize="off" autocomplete="off" spellcheck="false" inputmode="url">
    <button class="go" id="connectGo">CONNECT</button>
    <span id="connectMsg"></span>
  </div>
</div>

<div class="toast" id="toast"></div>

<script>
const $=id=>document.getElementById(id);
const isFile=location.protocol==='file:';
const DEFAULT_BASE="__BASE__";
let BASE='';
if(isFile){
  BASE=lsGet('mr_base')||'';
  if(!BASE&&DEFAULT_BASE&&DEFAULT_BASE.indexOf('__')!==0) BASE='http://'+DEFAULT_BASE;
}
const api=p=>isFile?BASE+p:p;
function lsGet(k){try{return localStorage.getItem(k)||'';}catch(e){return '';}}
function lsSet(k,v){try{localStorage.setItem(k,v);}catch(e){}}
const WHEEL_LABEL={fwd:'FORWARD',rev:'REVERSE',left:'LEFT',right:'RIGHT'};

let cfg={},speed=130,autoOn=false,fails=0;
let touch=new Map(),keys=new Set(),keep=null,lastSend=0,speedTimer=null,toastTimer=null;
let connectBusy=false;

/* ---------- tiny helpers ---------- */
function toast(msg){
  const t=$('toast');t.textContent=msg;t.classList.add('show');
  clearTimeout(toastTimer);toastTimer=setTimeout(()=>t.classList.remove('show'),1900);
}
function fmt(v,unit){return v==null?'--':(v+unit);}
function pad2(n){return n<10?'0'+n:''+n;}
function normalizeBase(v){
  v=(v||'').trim().replace(/\/+$/,'');
  if(!v)return '';
  if(!/^https?:\/\//i.test(v))v='http://'+v;
  return v;
}
async function probe(base){
  const ctl=new AbortController();
  const t=setTimeout(()=>ctl.abort(),1800);
  try{
    const r=await fetch(base+'/health',{cache:'no-store',signal:ctl.signal});
    return r.ok;
  }catch(e){return false;}finally{clearTimeout(t);}
}
function setLink(on,text){
  $('dot').classList.toggle('on',!!on);
  $('linktxt').textContent=text;
  $('set_link').textContent=text;
}

/* ---------- control sizing ---------- */
function fitPads(){
  const main=document.querySelector('main');if(!main)return;
  const w=main.clientWidth,h=main.clientHeight;if(!w||!h)return;
  const landscape=matchMedia('(orientation: landscape)').matches;
  const mg=parseFloat(getComputedStyle(main).columnGap)||10;
  const panelW=landscape?(w-mg)/2:w;
  const panelH=landscape?h:(h-mg)/2;
  const rocker=document.querySelector('.rocker');if(!rocker)return;
  const rs=getComputedStyle(rocker);
  const pad=parseFloat(rs.paddingLeft)||6;
  const pg=parseFloat(rs.rowGap)||8;
  const cellW=Math.min(panelW-pad*2,(panelW-pad*2-pg)/2);
  const cellH=Math.min((panelH-pad*2-pg)/2,panelH-pad*2);
  const size=Math.max(44,Math.min(156,cellW,cellH));
  main.style.setProperty('--pad',size+'px');
}
let fitTimer=0;
function queueFit(){clearTimeout(fitTimer);fitTimer=setTimeout(fitPads,60);}
const throttleSide=$('throttleSide'), buttonHeight=$('buttonHeight');
throttleSide.value=lsGet('mr_throttle_side')==='right'?'right':'left';
buttonHeight.value=lsGet('mr_button_height')==='lower'?'lower':'middle';
function applyLayout(){
  const main=document.querySelector('main');
  main.classList.toggle('swap',throttleSide.value==='right');
  main.classList.toggle('lower',buttonHeight.value==='lower');
}
throttleSide.onchange=()=>{lsSet('mr_throttle_side',throttleSide.value);applyLayout();};
buttonHeight.onchange=()=>{lsSet('mr_button_height',buttonHeight.value);applyLayout();};
applyLayout();

/* ---------- connect (downloaded app mode) ---------- */
async function autoConnect(){
  if(!isFile){BASE='';return true;}
  if(BASE && await probe(BASE)){hideConnect();return true;}
  const tries=[BASE,'http://192.168.4.1','http://mazerunner.local'];
  if(DEFAULT_BASE&&DEFAULT_BASE.indexOf('__')!==0)tries.unshift('http://'+DEFAULT_BASE);
  $('connectMsg').textContent='searching for the robot...';
  $('connect').classList.add('open');
  for(const cand of [...new Set(tries.filter(Boolean))]){
    if(await probe(normalizeBase(cand))){
      BASE=normalizeBase(cand);lsSet('mr_base',BASE);
      hideConnect();return true;
    }
  }
  $('connectMsg').textContent='robot not found. Check that WiFi is on and try its IP.';
  return false;
}
function hideConnect(){$('connect').classList.remove('open');}
$('connectGo').onclick=async()=>{
  if(connectBusy)return;connectBusy=true;
  const btn=$('connectGo');btn.disabled=true;btn.textContent='CONNECTING...';
  const cand=normalizeBase($('addr').value);
  $('connectMsg').textContent='';
  if(!cand){$('connectMsg').textContent='type an address first';}
  else if(await probe(cand)){
    BASE=cand;lsSet('mr_base',BASE);
    hideConnect();toast('connected');poll();loadConfig();
  }else{
    $('connectMsg').textContent='no answer at '+cand;
  }
  btn.disabled=false;btn.textContent='CONNECT';connectBusy=false;
};
$('connectClose').onclick=()=>{$('connect').classList.remove('open');};

/* ---------- driving ---------- */
function vector(){
  let x=0,y=0;
  const dirs=new Set(touch.values());
  keys.forEach(k=>dirs.add(k));
  dirs.forEach(d=>{if(d==='left')x--;else if(d==='right')x++;else if(d==='fwd')y++;else if(d==='rev')y--;});
  return {x:Math.max(-1,Math.min(1,x)),y:Math.max(-1,Math.min(1,y))};
}
function paint(){
  const held=new Set(touch.values());
  keys.forEach(k=>held.add(k));
  document.querySelectorAll('[data-dir]').forEach(b=>b.classList.toggle('pressed',held.has(b.dataset.dir)));
}
const rcClient=String(Math.random()).slice(2);
let rcSequence=0;
function sendRc(x,y,instant){
  const now=Date.now();
  if(!instant&&now-lastSend<55)return;
  lastSend=now;
  const command='/rc?x='+Math.round(x*100)+'&y='+Math.round(y*100)+'&s='+speed+
    '&client='+rcClient+'&seq='+(++rcSequence);
  fetch(api(command),{cache:'no-store',keepalive:!x&&!y}).catch(()=>{});
}
function sync(instant){
  const v=vector();paint();
  sendRc(v.x,v.y,instant!==false);
  if(v.x||v.y){
    if(!keep)keep=setInterval(()=>{const w=vector();sendRc(w.x,w.y,true);},70);
  }else{
    clearInterval(keep);keep=null;
  }
}
function releaseAll(){
  touch.clear();keys.clear();paint();
  clearInterval(keep);keep=null;
  sendRc(0,0,true);
}
document.querySelectorAll('[data-dir]').forEach(b=>{
  const dir=b.dataset.dir;
  b.addEventListener('pointerdown',e=>{
    e.preventDefault();
    if(touch.has(e.pointerId))return;
    try{b.setPointerCapture(e.pointerId);}catch(_){}
    touch.set(e.pointerId,dir);
    sync(true);
  });
  const up=e=>{
    if(!touch.has(e.pointerId))return;
    e.preventDefault();touch.delete(e.pointerId);sync(true);
  };
  ['pointerup','pointercancel','lostpointercapture'].forEach(ev=>b.addEventListener(ev,up));
  b.addEventListener('contextmenu',e=>e.preventDefault());
});
const keyMap={ArrowUp:'fwd',w:'fwd',ArrowDown:'rev',s:'rev',ArrowLeft:'left',a:'left',ArrowRight:'right',d:'right'};
window.addEventListener('keydown',e=>{
  if($('sheet').classList.contains('open'))return;
  if(e.key===' '||e.key==='Escape'){e.preventDefault();releaseAll();return;}
  const k=e.key.length===1?e.key.toLowerCase():e.key;
  if(!keyMap[k]||keys.has(keyMap[k]))return;
  e.preventDefault();keys.add(keyMap[k]);sync(true);
});
window.addEventListener('keyup',e=>{
  const k=e.key.length===1?e.key.toLowerCase():e.key;
  if(!keyMap[k]||!keys.has(keyMap[k]))return;
  keys.delete(keyMap[k]);sync(true);
});

$('stop').addEventListener('pointerdown',e=>{
  e.preventDefault();releaseAll();
  autoOn=false;
  const ab=$('auto');ab.classList.remove('on');ab.textContent='AUTO';
  fetch(api('/auto?on=0'),{cache:'no-store'}).catch(()=>{});
  fetch(api('/drive?dir=S'),{cache:'no-store'}).catch(()=>{});
  if(navigator.vibrate)navigator.vibrate(35);
  toast('STOP');
});
$('auto').addEventListener('pointerdown',e=>{
  e.preventDefault();releaseAll();
  autoOn=!autoOn;
  const ab=$('auto');ab.classList.toggle('on',autoOn);ab.textContent=autoOn?'STOP AUTO':'AUTO';
  fetch(api(autoOn?'/auto?on=1':'/auto?on=0'),{cache:'no-store'}).catch(()=>{});
  if(navigator.vibrate)navigator.vibrate(18);
  toast(autoOn?'auto started':'auto stopped');
});
$('spdbtn').addEventListener('pointerdown',e=>{
  e.preventDefault();releaseAll();
  openSheet();setTimeout(()=>{const s=$('c_speed');if(s)s.scrollIntoView({block:'center'});},260);
});

/* speed */
const spdv=$('spdv'),spdbtnv=$('spdbtnv');
function setSpeed(v,persist){
  speed=Math.max(60,Math.min(255,Math.round(+v||130)));
  spdv.textContent=speed;spdbtnv.textContent=speed;
  if(persist){
    clearTimeout(speedTimer);
    speedTimer=setTimeout(()=>fetch(api('/config?speed='+speed),{cache:'no-store'}).catch(()=>{}),220);
  }
}
$('speedDown').onclick=()=>setSpeed(speed-5,true);
$('speedUp').onclick=()=>setSpeed(speed+5,true);

/* ---------- settings ---------- */
const FIELDS=[
  {sec:'driveCfg',k:'speed',label:'Max speed',min:60,max:255,step:1,unit:''},
  {sec:'driveCfg',k:'steer',label:'Steering strength',min:20,max:100,step:1,unit:'%'},
  {sec:'driveCfg',k:'ramp',label:'Acceleration',min:150,max:3000,step:50,unit:'/s'},
  {sec:'driveCfg',k:'wdog',label:'Dead-man timeout',min:300,max:3000,step:100,unit:'ms'},
  {sec:'autoCfg',k:'aspd',label:'Cruise power',min:70,max:200,step:1,unit:''},
  {sec:'autoCfg',k:'abck',label:'Reverse power',min:70,max:200,step:1,unit:''},
  {sec:'autoCfg',k:'atrn',label:'Turn power',min:60,max:160,step:1,unit:''},
  {sec:'autoCfg',k:'astp',label:'Stop distance',min:5,max:40,step:.5,unit:'cm'},
  {sec:'autoCfg',k:'asid',label:'Side room',min:30,max:300,step:5,unit:'mm'},
  {sec:'autoCfg',k:'atdg',label:'Turn angle',min:45,max:180,step:1,unit:' deg'}
];
const fmtV=(f,v)=>{
  if(v==null||isNaN(v))return '--';
  const n=(f.step<1)?Number(v).toFixed(1):Math.round(v);
  return n+f.unit;
};
FIELDS.forEach(f=>{
  const wrap=document.createElement('div');
  wrap.className='ctl';
  wrap.innerHTML='<div class="top"><span>'+f.label+'</span><b id="v_'+f.k+'">--</b></div>'+
    '<input hidden type="range" id="c_'+f.k+'" min="'+f.min+'" max="'+f.max+'" step="'+f.step+'">'+
    '<div class="stepper"><button aria-label="Decrease '+f.label+'">−</button>'+
    '<button aria-label="Increase '+f.label+'">+</button></div>';
  $(f.sec).appendChild(wrap);
  const input=wrap.querySelector('input');
  let timer=null;
  const increment=f.k==='speed'?5:f.step;
  wrap.querySelectorAll('button').forEach((button,index)=>{
    button.onclick=()=>{
      if(cfg[f.k]==null)return;
      input.value=Number(input.value)+(index?increment:-increment);
      input.dispatchEvent(new Event('input'));
    };
  });
  input.addEventListener('input',()=>{
    $('v_'+f.k).textContent=fmtV(f,input.value);
    if(f.k==='speed')setSpeed(input.value,false);
    clearTimeout(timer);
    timer=setTimeout(()=>{
      fetch(api('/config?'+f.k+'='+input.value),{cache:'no-store'})
        .then(r=>r.json()).then(j=>{cfg=j;}).catch(()=>{});
    },180);
  });
});
function fillConfig(j){
  cfg=j||{};
  $('trimValue').textContent=cfg.trim==null?'--':Number(cfg.trim).toFixed(1)+'%';
  FIELDS.forEach(f=>{
    if(cfg[f.k]==null)return;
    $('c_'+f.k).value=cfg[f.k];
    $('v_'+f.k).textContent=fmtV(f,cfg[f.k]);
  });
  setSpeed(cfg.speed||130,false);
  $('c_inv').textContent=cfg.inv?'ON':'OFF';
  $('c_inv').classList.toggle('on',!!cfg.inv);
  $('set_ip').textContent=cfg.ip||'--';
  $('set_ssid').textContent=cfg.ssid||'--';
  $('set_rssi').textContent=cfg.rssi?cfg.rssi+' dBm':'--';
  $('set_uptime').textContent=fmtTime(cfg.uptime);
  $('set_heap').textContent=cfg.heap?(Math.round(cfg.heap/1024)+' KB'):'--';
  $('set_reset').textContent=cfg.reset||'--';
  if(isFile){$('set_base').value=BASE.replace(/^https?:\/\//,'');}
}
function loadConfig(){
  return fetch(api('/config'),{cache:'no-store'}).then(r=>r.json()).then(j=>{fillConfig(j);return j;}).catch(()=>null);
}
const driftButtons=[$('driftLeft'),$('driftRight')];
async function correctDrift(step){
  driftButtons.forEach(button=>{button.disabled=true;});
  try{
    const response=await fetch(api('/trim?step='+step),{cache:'no-store'});
    if(!response.ok||!await loadConfig())throw new Error('trim unavailable');
    toast('Correction saved');
  }catch(e){toast('Could not confirm correction');}
  finally{driftButtons.forEach(button=>{button.disabled=false;});}
}
driftButtons[0].onclick=()=>correctDrift(2);
driftButtons[1].onclick=()=>correctDrift(-2);
function openSheet(){
  releaseAll();
  document.querySelector('.app').inert=true;
  $('sheet').classList.add('open');
  if(isFile){$('baseRow').classList.remove('hidden');$('set_base').value=BASE.replace(/^https?:\/\//,'');}
  loadConfig();
}
function closeSheet(){
  $('sheet').classList.remove('open');
  document.querySelector('.app').inert=false;
}
$('gear').onclick=openSheet;
$('sheetClose').onclick=closeSheet;

$('set_base').addEventListener('change',async()=>{
  const v=normalizeBase($('set_base').value);
  if(!v)return;
  $('set_base').value=v.replace(/^https?:\/\//,'');
  if(await probe(v)){BASE=v;lsSet('mr_base',BASE);toast('robot address saved');loadConfig();}
  else toast('no answer at '+v);
});
$('c_inv').onclick=()=>{
  const next=cfg.inv?0:1;
  fetch(api('/config?inv='+next),{cache:'no-store'}).then(r=>r.json()).then(j=>{fillConfig(j);toast('direction '+(j.inv?'on':'off'));}).catch(()=>{});
};
document.querySelectorAll('[data-wheel]').forEach(b=>{
  b.addEventListener('click',()=>{fetch(api('/test?wheel='+b.dataset.wheel),{cache:'no-store'}).catch(()=>{});toast('wheel '+b.textContent);});
});
$('btnAutoTrim').onclick=()=>{
  if(!confirm('Auto trim drives the robot forward in 5 short bursts. Need 1.2 m clear ahead. Continue?'))return;
  toast('auto trim running...');
  fetch(api('/trim?cal=1'),{cache:'no-store'}).catch(()=>{});
};
$('btnGyro').onclick=()=>{
  if(!confirm('Keep the robot completely still during gyro calibration. Continue?'))return;
  toast('calibrating gyro...');
  fetch(api('/calibrate'),{cache:'no-store'}).catch(()=>{});
};
$('btnWifi').onclick=()=>{
  const s=$('wifi_ssid').value.trim(),p=$('wifi_pass').value;
  if(!s){toast('type the WiFi name');return;}
  toast('saving WiFi...');
  fetch(api('/wifi?ssid='+encodeURIComponent(s)+'&pass='+encodeURIComponent(p)),{cache:'no-store'}).catch(()=>{});
};
$('btnRetry').onclick=()=>{fetch(api('/wifi?retry=1'),{cache:'no-store'}).catch(()=>{});toast('retrying WiFi...');};
$('btnFull').onclick=()=>{
  const el=document.documentElement;
  if(document.fullscreenElement)document.exitFullscreen&&document.exitFullscreen();
  else if(el.requestFullscreen)el.requestFullscreen().catch(()=>toast('fullscreen not available'));
  else toast('fullscreen not available');
};
$('btnHome').onclick=()=>toast('browser menu: Add to Home screen');
$('btnReboot').onclick=()=>{
  if(!confirm('Reboot the robot?'))return;
  toast('rebooting...');
  fetch(api('/reboot'),{cache:'no-store',keepalive:true}).catch(()=>{});
};
$('btnFactory').onclick=()=>{
  if(!confirm('Reset every drive and auto setting to defaults?'))return;
  fetch(api('/config?reset=1'),{cache:'no-store'}).then(r=>r.json()).then(j=>{fillConfig(j);toast('settings reset');}).catch(()=>{});
};
if(isFile){
  document.querySelectorAll('.webonly').forEach(el=>el.classList.add('hidden'));
  const back=document.querySelector('header a.back');if(back)back.classList.add('hidden');
  $('btnDownload').classList.add('hidden');
  $('appNote').textContent='This file is the app. It works offline and reconnects to the robot address saved above.';
}

/* ---------- telemetry ---------- */
function fmtTime(s){
  s=+s||0;
  if(s<60)return s+'s';
  if(s<3600)return Math.floor(s/60)+'m '+pad2(s%60)+'s';
  return Math.floor(s/3600)+'h '+pad2(Math.floor(s/60)%60)+'m';
}
function paintSensors(j){
  $('h_front').textContent=j.front>0?Math.round(j.front)+'cm':'--';
  $('h_left').textContent=(j.left===65535||j.left==null)?'--':j.left+'mm';
  $('h_right').textContent=(j.right===65535||j.right==null)?'--':j.right+'mm';
  $('h_head').textContent=(j.heading>=0?'+':'')+Math.round(j.heading);
  autoOn=!!j.auto;
  const b=$('auto');b.classList.toggle('on',autoOn);b.textContent=autoOn?'STOP AUTO':'AUTO';
  setLink(true,j.wifi_connected?('LINK '+j.rssi+'dBm'):('AP '+(j.ip||j.ap_ip||'')));
  $('set_ip').textContent=j.ip||'--';
  $('set_ssid').textContent=j.ssid||'--';
  $('set_rssi').textContent=j.rssi?j.rssi+' dBm':'--';
  $('set_uptime').textContent=fmtTime(j.uptime);
  $('set_heap').textContent=j.heap?Math.round(j.heap/1024)+' KB':'--';
  $('set_reset').textContent=j.reset||'--';
}
async function poll(){
  if(!BASE&&isFile)return;
  if(touch.size||keys.size)return; // keep the control channel free while driving
  try{
    const r=await fetch(api('/sensors'),{cache:'no-store'});
    if(!r.ok)throw 0;
    paintSensors(await r.json());
    fails=0;
  }catch(e){
    if(++fails>=3)setLink(false,'OFFLINE');
  }
}
setInterval(poll,500);

/* ---------- boot ---------- */
(async()=>{
  fitPads();requestAnimationFrame(fitPads);
  const ok=await autoConnect();
  if(!ok&&isFile)setLink(false,'OFFLINE');
  poll();
  if(!isFile||BASE)loadConfig();
})();
window.addEventListener('resize',queueFit);
window.addEventListener('orientationchange',queueFit);
if(window.visualViewport)window.visualViewport.addEventListener('resize',queueFit);
window.addEventListener('blur',releaseAll);
document.addEventListener('visibilitychange',()=>{if(document.hidden)releaseAll();});
window.addEventListener('pagehide',()=>{
  try{fetch(api('/rc?x=0&y=0'),{keepalive:true});}catch(e){}
});
document.addEventListener('pointerdown',function wake(){
  if(navigator.wakeLock){navigator.wakeLock.request('screen').catch(()=>{});}
  document.removeEventListener('pointerdown',wake);
},{once:true});
</script>
</body></html>
)RC";

void corsHeaders() {
  webServer.sendHeader("Access-Control-Allow-Origin", "*");
  webServer.sendHeader("Access-Control-Allow-Methods", "GET,OPTIONS");
  webServer.sendHeader("Access-Control-Allow-Headers", "*");
  webServer.sendHeader("Access-Control-Allow-Private-Network", "true");
}

// The downloaded single-file app runs from file://, so its fetches are
// cross-origin. Every JSON endpoint the app uses must carry CORS headers.
void sendJsonCors(const String& body) {
  corsHeaders();
  webServer.send(200, "application/json", body);
}

void handleWebRoot() {
  webServer.send_P(200, "text/html", HTML_PAGE);
}

void handleWebRemote() {
  webServer.send_P(200, "text/html", HTML_REMOTE);
}

// Same page, but delivered as a download. The placeholder in the HTML is
// replaced with the robot's current address so the saved file can reconnect
// even when mDNS is unavailable.
void handleWebApp() {
  String page = FPSTR(HTML_REMOTE);
  String host = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString()
                                              : WiFi.softAPIP().toString();
  page.replace("__BASE__", host);
  corsHeaders();
  webServer.sendHeader("Content-Disposition", "attachment; filename=mazerunner-app.html");
  webServer.send(200, "text/html", page);
}

static const char MANIFEST_JSON[] PROGMEM = R"MF({
  "name": "MazeRunner RC",
  "short_name": "MazeRunner",
  "description": "Drive and tune the MazeRunner over WiFi.",
  "start_url": "/remote",
  "scope": "/",
  "display": "standalone",
  "orientation": "any",
  "background_color": "#080d16",
  "theme_color": "#080d16",
  "icons": [
    { "src": "/icon.svg", "sizes": "any", "type": "image/svg+xml", "purpose": "any" }
  ]
})MF";

static const char ICON_SVG[] PROGMEM = R"SVG(<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 192 192">
<rect width="192" height="192" rx="42" fill="#0a1120"/>
<path d="M34 42h124v108H34z" fill="#0d1922" stroke="#6fd3ff" stroke-width="8"/>
<path d="M34 76h44v-34M78 110h44V76M122 144h36v-34" fill="none" stroke="#2a6b8a" stroke-width="8"/>
<circle cx="56" cy="56" r="10" fill="#2fe3aa"/>
<path d="M58 132l18-30 14 18 12-24 20 36" fill="none" stroke="#eaf3f8" stroke-width="9" stroke-linecap="round" stroke-linejoin="round"/>
</svg>)SVG";

void handleWebManifest() {
  corsHeaders();
  webServer.send_P(200, "application/manifest+json", MANIFEST_JSON);
}

void handleWebIcon() {
  webServer.sendHeader("Cache-Control", "public, max-age=86400");
  webServer.send_P(200, "image/svg+xml", ICON_SVG);
}

void handleWebNotFound() {
  if (webServer.method() == HTTP_OPTIONS) {
    corsHeaders();
    webServer.send(204, "text/plain", "");
    return;
  }
  webServer.send(404, "text/plain", "not found");
}

void webBurst(const String& dir) {
  if (dir == "F") { moveForward(webSpeed, webSpeed); delay(600); }
  else if (dir == "B") { moveBackward(webSpeed, webSpeed); delay(600); }
  else if (dir == "L") { spinCCW(webSpeed, 400); }
  else if (dir == "R") { spinCW(webSpeed, 400); }
  stopMotors();
}

// Hold-to-drive: the page sends a direction on pointer-down and S on
// pointer-up. Applying it every loop keeps the motors moving without any
// blocking delay in the web handler. An 8 s watchdog stops a lost connection.
void webDriveApply() {
  if (webHoldDir == 'S') return;
  if (millis() - webHoldLast > 8000) {
    webHoldDir = 'S';
    stopMotors();
    return;
  }
  switch (webHoldDir) {
    case 'F': moveForward(webSpeed, webSpeed); break;
    case 'B': moveBackward(webSpeed, webSpeed); break;
    case 'L': { int s = min(webSpeed, 120); setWheels(-s, s); break; }
    case 'R': { int s = min(webSpeed, 120); setWheels(s, -s); break; }
    default: webHoldDir = 'S'; stopMotors(); break;
  }
}

void handleWebDrive() {
  rcActive = false;
  String d = webServer.arg("dir");
  if (!d.length()) d = "S";
  char c = toupper(d[0]);
  if (c == 'S') {
    webHoldDir = 'S';
    wheelTestId = 0;
    straightTestActive = false;
    stopMotors();
  } else if (c == 'F' || c == 'B' || c == 'L' || c == 'R') {
    webHoldDir = c;
    webHoldLast = millis();
    wheelTestId = 0;
    straightTestActive = false;
    if (currentPage == 3) autoState = AUTO_HALT;
    currentPage = 0;
    webDriveApply();
  }
  sendJsonCors("{\"ok\":true}");
}

// /rc?x=-100..100&y=-100..100. y is throttle (up = forward), x is steering
// (right = positive). The two wheel speeds are mixed here so holding forward
// and a turn together makes an arc. Nonzero input takes over from auto.
// The watchdog is in loop();
// loop() also ramps the mixed targets into the actual PWM.
void handleWebRc() {
  // Requests can arrive out of order. A delayed hold packet must not undo
  // a newer release. Track the last sequence for each recent remote page.
  struct RcSender { String id; unsigned long sequence; };
  static RcSender senders[4];
  static unsigned int nextSender = 0;
  const String client = webServer.arg("client");
  if (client.length() && client.length() <= 20 && webServer.hasArg("seq")) {
    RcSender *sender = nullptr;
    for (auto &entry : senders) {
      if (entry.id == client) {
        sender = &entry;
        break;
      }
    }
    if (!sender) {
      sender = &senders[nextSender];
      nextSender = (nextSender + 1) % 4;
      sender->id = client;
      sender->sequence = 0;
    }
    const unsigned long sequence = strtoul(webServer.arg("seq").c_str(), nullptr, 10);
    if (sequence <= sender->sequence) {
      sendJsonCors("{\"ok\":true}");
      return;
    }
    sender->sequence = sequence;
  }
  int x = constrain(webServer.arg("x").toInt(), -100, 100);
  int y = constrain(webServer.arg("y").toInt(), -100, 100);
  if (x == 0 && y == 0 && !rcActive) {
    sendJsonCors("{\"ok\":true}");
    return;
  }
  if (webServer.hasArg("s")) webSpeed = constrain(webServer.arg("s").toInt(), 0, 255);

  webHoldDir = 'S';
  wheelTestId = 0;
  straightTestActive = false;
  if (x != 0 || y != 0) {
    // Real stick input is a manual takeover. A bare zero packet (page hidden,
    // screen locked) is not, so an autonomous run can continue unattended.
    if (currentPage == 3) autoState = AUTO_HALT;
    currentPage = 0; // stop the page handlers from running stopMotors()
  }

  if (x == 0 && y == 0) {
    rcActive = false;
    rcTargetL = rcTargetR = rcOutL = rcOutR = 0;
    brakeMotors(40);
  } else {
    int throttle = (int)lroundf(webSpeed * y / 100.0f);
    int diff = (int)lroundf(webSpeed * rcSteerPct / 100.0f * x / 100.0f);
    int left = constrain(throttle + diff, -255, 255);
    int right = constrain(throttle - diff, -255, 255);
    if (left == 0 && right == 0) {
      rcActive = false;
      rcTargetL = rcTargetR = rcOutL = rcOutR = 0;
      brakeMotors(40);
    } else {
      if (!rcActive) {
        rcOutL = rcOutR = 0;
        rcApplyAt = millis();
      }
      rcTargetL = left;
      rcTargetR = right;
      rcActive = true;
      rcLast = millis();
    }
  }
  sendJsonCors("{\"ok\":true}");
}

void handleWebAuto() {
  rcActive = false;
  bool on = webServer.arg("on") == "1";
  webHoldDir = 'S';
  wheelTestId = 0;
  straightTestActive = false;
  stopMotors();
  if (on) {
    currentPage = 3;
    autoReset();
  } else {
    autoState = AUTO_HALT;
    currentPage = 0;
    showWelcomePage();
  }
  sendJsonCors("{\"ok\":true}");
}

void handleWebInvert() {
  if (webServer.hasArg("on")) driveInvert = webServer.arg("on") == "1";
  else driveInvert = !driveInvert;
  saveDriveInvert();
  Serial.printf("drive invert: %s\n", driveInvert ? "on" : "off");
  sendJsonCors("{\"ok\":true}");
}

void handleWebWifi() {
  String s = webServer.arg("ssid");
  s.trim();
  String p = webServer.arg("pass");
  if (s.length()) {
    wifiSsid = s;
    wifiPass = p;
    prefs.begin("maze", false);
    prefs.putString("ssid", wifiSsid);
    prefs.putString("pass", wifiPass);
    prefs.end();
    WiFi.disconnect();
    wifiBegin();
    wifiRetryAt = millis() + 20000;
    Serial.printf("wifi config: '%s'\n", wifiSsid.c_str());
  } else if (webServer.hasArg("retry")) {
    WiFi.disconnect();
    wifiBegin();
    wifiRetryAt = millis() + 20000;
    Serial.printf("wifi retry button: '%s'\n", wifiSsid.c_str());
  }
  webServer.sendHeader("Location", "/");
  webServer.send(303);
}

void handleWebTest() {
  rcActive = false;
  webHoldDir = 'S';
  wheelTestId = 0;
  straightTestActive = false;
  stopMotors();
  int id = webServer.arg("wheel").toInt();
  if (id >= 1 && id <= 4) {
    startWheelTest(id);
  } else {
    String both = webServer.arg("both");
    if (both == "f") startStraightTest(130, true);
    else if (both == "b") startStraightTest(130, false);
  }
  sendJsonCors("{\"ok\":true}");
}

void handleWebReboot() {
  rcActive = false;
  webHoldDir = 'S';
  stopMotors();
  sendJsonCors("{\"reboot\":true}");
  delay(200);
  ESP.restart();
}

void handleWebCmd() {
  webBurst(webServer.arg("dir"));
  webServer.sendHeader("Location", "/");
  webServer.send(303);
}

void handleWebSpeed() {
  webSpeed = constrain(webServer.arg("v").toInt(), 0, 255);
  webServer.sendHeader("Location", "/");
  webServer.send(303);
}

void handleWebTrim() {
  if (webServer.hasArg("cal")) {
    calibrateMotorBalance();
  } else if (webServer.hasArg("reset")) {
    motorBalance = 1.0f;
    saveMotorBalance();
  } else if (webServer.hasArg("step")) {
    float pct = (motorBalance - 1.0f) * 100.0f + webServer.arg("step").toFloat();
    motorBalance = constrain(1.0f + pct / 100.0f, 0.50f, 1.60f);
    saveMotorBalance();
  } else if (webServer.hasArg("b")) {
    float pct = webServer.arg("b").toFloat();
    motorBalance = constrain(1.0f + pct / 100.0f, 0.50f, 1.60f);
    saveMotorBalance();
  }
  webServer.sendHeader("Location", "/");
  webServer.send(303);
}

void handleWebAsk() {
  String q = webServer.arg("q");
  q.trim();
  lastAIAnswer = "";
  if (!q.length()) {
    lastAIAnswer = "type a question first";
  } else if (!laptopHost.length()) {
    lastAIAnswer = "set the laptop ip first";
  } else {
    int code = 0;
    String resp = httpPostJson("http://" + laptopHost + ":5000/ask",
                               "{\"question\":\"" + escJson(q) + "\"}", &code);
    if (code <= 0) lastAIAnswer = "laptop offline";
    else if (code >= 400) lastAIAnswer = String("laptop error ") + code;
    else {
      lastAIAnswer = jsonField(resp, "response");
      if (!lastAIAnswer.length()) lastAIAnswer = "empty reply";
    }
  }
  webServer.sendHeader("Location", "/");
  webServer.send(303);
}

void handleWebTarget() {
  String host = webServer.arg("host");
  host.trim();
  if (host.length()) {
    laptopHost = host;
    prefs.begin("maze", false);
    prefs.putString("laptop", laptopHost);
    prefs.end();
    Serial.printf("laptop host set to %s\n", laptopHost.c_str());
  }
  webServer.sendHeader("Location", "/");
  webServer.send(303);
}

String buildTelemetryJson() {
  uint16_t l = sensorLeft.readRangeContinuousMillimeters();
  bool lt = sensorLeft.timeoutOccurred();
  uint16_t r = sensorRight.readRangeContinuousMillimeters();
  bool rt = sensorRight.timeoutOccurred();
  if (lt) l = 65535;
  if (rt) r = 65535;
  readUltrasonic();

  String j = "{";
  j += "\"ms\":" + String(millis()) + ",";
  j += "\"front\":" + String(distanceFront, 1) + ",";
  j += "\"front_us\":" + String(frontEchoUs) + ",";
  j += "\"front_ok\":" + String(frontEchoValid ? "true" : "false") + ",";
  j += "\"left\":" + String(l) + ",\"left_ok\":" + String(lt ? "false" : "true") + ",";
  j += "\"right\":" + String(r) + ",\"right_ok\":" + String(rt ? "false" : "true") + ",";
  j += "\"heading\":" + String(pose.heading, 1) + ",";
  j += "\"yaw\":" + String(gyroYawRate, 1) + ",";
  j += "\"bias\":" + String(gyroZBiasDegPerSec, 2) + ",";
  j += "\"ax\":" + String(lastAx, 2) + ",\"ay\":" + String(lastAy, 2) +
       ",\"az\":" + String(lastAz, 2) + ",";
  j += "\"gx\":" + String(lastGx, 1) + ",\"gy\":" + String(lastGy, 1) +
       ",\"gz\":" + String(lastGz, 1) + ",";
  j += "\"pwm_l\":" + String(pwmLeft) + ",\"pwm_r\":" + String(pwmRight) + ",";
  j += "\"drive\":\"" + String(driveStateName()) + "\",";
  j += "\"trim\":" + String((motorBalance - 1.0f) * 100.0f, 2) + ",";
  j += "\"speed\":" + String(webSpeed) + ",";
  j += "\"inv\":" + String(driveInvert ? "true" : "false") + ",";
  j += "\"page\":" + String(currentPage) + ",";
  j += "\"auto\":" + String(currentPage == 3 ? "true" : "false") + ",";
  j += "\"state\":\"" + String(autoStateName()) + "\",";
  j += "\"wheel_test\":" + String(wheelTestId) + ",";
  j += "\"straight\":" + String(straightTestActive ? "true" : "false") + ",";
  j += "\"ssid\":\"" + wifiSsid + "\",";
  j += "\"ip\":\"" + String(WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : WiFi.softAPIP().toString()) + "\",";
  j += "\"ap_ip\":\"" + apIP + "\",";
  j += "\"rssi\":" + String(WiFi.RSSI()) + ",";
  j += "\"wifi_status\":" + String((int)WiFi.status()) + ",";
  j += "\"wifi_connected\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false") + ",";
  j += "\"reset\":\"" + String(resetReasonName()) + "\",";
  j += "\"heap\":" + String(ESP.getFreeHeap()) + ",";
  j += "\"min_heap\":" + String(ESP.getMinFreeHeap()) + ",";
  j += "\"uptime\":" + String(millis() / 1000) + "}";
  return j;
}

void handleWebSensors() {
  sendJsonCors(buildTelemetryJson());
}

void handleWebHealth() {
  String j = "{";
  j += "\"uptime\":" + String(millis() / 1000);
  j += ",\"reset\":\"" + String(resetReasonName()) + "\"";
  j += ",\"heap\":" + String(ESP.getFreeHeap());
  j += ",\"min_heap\":" + String(ESP.getMinFreeHeap());
  j += ",\"wifi_connected\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false");
  j += ",\"rssi\":" + String(WiFi.RSSI());
  j += ",\"front_ok\":" + String(frontEchoValid ? "true" : "false");
  j += ",\"left_ok\":" + String(distLeft != 65535 ? "true" : "false");
  j += ",\"right_ok\":" + String(distRight != 65535 ? "true" : "false");
  j += ",\"trim\":" + String((motorBalance - 1.0f) * 100.0f, 2);
  j += ",\"inv\":" + String(driveInvert ? "true" : "false");
  j += "}";
  sendJsonCors(j);
}

// -------------------- App settings --------------------
// One endpoint for every tunable. GET /config reads; supplying any of the
// keys writes that value and saves the whole set. The remote app's settings
// sheet drives this directly.
String buildConfigJson() {
  String j = "{";
  j += "\"speed\":" + String(webSpeed) + ",";
  j += "\"trim\":" + String((motorBalance - 1.0f) * 100.0f, 2) + ",";
  j += "\"inv\":" + String(driveInvert ? "true" : "false") + ",";
  j += "\"steer\":" + String(rcSteerPct) + ",";
  j += "\"ramp\":" + String(rcRampPwmPerSec) + ",";
  j += "\"wdog\":" + String(rcWatchdogMs) + ",";
  j += "\"aspd\":" + String(autoSpeedPwm) + ",";
  j += "\"abck\":" + String(autoBackPwm) + ",";
  j += "\"atrn\":" + String(autoTurnPwm) + ",";
  j += "\"astp\":" + String(autoFrontStopCm, 1) + ",";
  j += "\"asid\":" + String(autoSideRoomMm) + ",";
  j += "\"atdg\":" + String(autoTurnDeg, 1) + ",";
  j += "\"ssid\":\"" + wifiSsid + "\",";
  j += "\"ip\":\"" + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : WiFi.softAPIP().toString()) + "\",";
  j += "\"ap_ip\":\"" + apIP + "\",";
  j += "\"rssi\":" + String(WiFi.RSSI()) + ",";
  j += "\"reset\":\"" + String(resetReasonName()) + "\",";
  j += "\"heap\":" + String(ESP.getFreeHeap()) + ",";
  j += "\"uptime\":" + String(millis() / 1000);
  j += "}";
  return j;
}

void handleWebConfig() {
  bool changed = false;
  if (webServer.hasArg("speed")) { webSpeed = constrain(webServer.arg("speed").toInt(), 0, 255); changed = true; }
  if (webServer.hasArg("trim")) {
    float pct = constrain(webServer.arg("trim").toFloat(), -30.0f, 30.0f);
    motorBalance = constrain(1.0f + pct / 100.0f, 0.50f, 1.60f);
    changed = true;
  }
  if (webServer.hasArg("inv")) { driveInvert = webServer.arg("inv") == "1"; changed = true; }
  if (webServer.hasArg("steer")) { rcSteerPct = constrain(webServer.arg("steer").toInt(), 0, 100); changed = true; }
  if (webServer.hasArg("ramp")) { rcRampPwmPerSec = constrain(webServer.arg("ramp").toInt(), 100, 4000); changed = true; }
  if (webServer.hasArg("wdog")) { rcWatchdogMs = constrain(webServer.arg("wdog").toInt(), 300, 5000); changed = true; }
  if (webServer.hasArg("aspd")) { autoSpeedPwm = constrain(webServer.arg("aspd").toInt(), 70, 200); changed = true; }
  if (webServer.hasArg("abck")) { autoBackPwm = constrain(webServer.arg("abck").toInt(), 70, 200); changed = true; }
  if (webServer.hasArg("atrn")) { autoTurnPwm = constrain(webServer.arg("atrn").toInt(), 60, 160); changed = true; }
  if (webServer.hasArg("astp")) { autoFrontStopCm = constrain(webServer.arg("astp").toFloat(), 5.0f, 40.0f); changed = true; }
  if (webServer.hasArg("asid")) { autoSideRoomMm = constrain(webServer.arg("asid").toInt(), 30, 300); changed = true; }
  if (webServer.hasArg("atdg")) { autoTurnDeg = constrain(webServer.arg("atdg").toFloat(), 45.0f, 180.0f); changed = true; }
  if (webServer.hasArg("reset")) { resetTuning(); changed = true; }
  if (changed) saveTuning();
  sendJsonCors(buildConfigJson());
}

void handleWebCalibrate() {
  rcActive = false;
  webHoldDir = 'S';
  stopMotors();
  calibrateGyroBias();
  sendJsonCors("{\"ok\":true}");
}

void setupWeb() {
  webServer.on("/", handleWebRoot);
  webServer.on("/remote", handleWebRemote);
  webServer.on("/cmd", handleWebCmd);
  webServer.on("/drive", handleWebDrive);
  webServer.on("/rc", handleWebRc);
  webServer.on("/auto", handleWebAuto);
  webServer.on("/invert", handleWebInvert);
  webServer.on("/wifi", handleWebWifi);
  webServer.on("/test", handleWebTest);
  webServer.on("/reboot", handleWebReboot);
  webServer.on("/speed", handleWebSpeed);
  webServer.on("/trim", handleWebTrim);
  webServer.on("/sensors", handleWebSensors);
  webServer.on("/health", handleWebHealth);
  webServer.on("/ask", handleWebAsk);
  webServer.on("/target", handleWebTarget);
  webServer.on("/config", handleWebConfig);
  webServer.on("/calibrate", handleWebCalibrate);
  webServer.on("/app", handleWebApp);
  webServer.on("/manifest.webmanifest", handleWebManifest);
  webServer.on("/icon.svg", handleWebIcon);
  webServer.onNotFound(handleWebNotFound);
  webServer.begin();
  Serial.println("web site up on port 80");
}

// -------------------- Mic (INMP441 over I2S) --------------------
// (micOk lives with the voice state at the top of the file.)

bool initMic() {
  i2s_config_t cfg = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = I2S_SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT, // L/R tied to GND
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 64,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };
  i2s_pin_config_t pins = {
    .bck_io_num = I2S_SCK,
    .ws_io_num = I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S_SD
  };
  if (i2s_driver_install(I2S_PORT, &cfg, 0, NULL) != ESP_OK) return false;
  if (i2s_set_pin(I2S_PORT, &pins) != ESP_OK) {
    i2s_driver_uninstall(I2S_PORT);
    return false;
  }
  i2s_zero_dma_buffer(I2S_PORT);
  micOk = true;
  Serial.println("mic ready: SCK=10 WS=11 SD=12 @16kHz");
  return true;
}

// Starts the mic on Voice-page entry. The I2S driver wedges BTN1/GPIO0
// while installed, so it only runs while the voice page is showing.
void ensureMic() {
  if (micOk) return;
  if (initMic()) Serial.println("mic on (voice page)");
  else Serial.println("mic lazy init failed");
}

// Stops the mic when leaving the Voice page — frees I2S, restores BTN1.
void deinitMic() {
  if (voiceRec) voiceCancel();
  if (micOk) {
    i2s_driver_uninstall(I2S_PORT);
    Serial.println("mic off, BTN1 back");
  }
  micOk = false;
}

// -------------------- Voice page --------------------
void showWrapped(const String& title, const String& body) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(title);
  int x = 0, y = 10;
  String word = "";
  auto flushWord = [&]() {
    if (!word.length()) return;
    int w = word.length() * 6;
    if (x + w > SCREEN_WIDTH) { x = 0; y += 9; }
    if (y > SCREEN_HEIGHT - 9) return;
    display.setCursor(x, y);
    display.print(word);
    x += w + 6;
    word = "";
  };
  for (unsigned i = 0; i < body.length(); i++) {
    char c = body[i];
    if (c == ' ' || c == '\n') flushWord();
    else word += c;
    if (c == '\n') { x = 0; y += 9; }
    if (y > SCREEN_HEIGHT - 9) break;
  }
  flushWord();
  display.display();
}

void showVoicePage() {
  if (!micOk) {
    showWrapped("VOICE", "mic init failed. check wiring: SCK=10 WS=11 SD=12");
    return;
  }
  if (voiceStatus == V_RECORDING) return; // progress drawn by voiceCapture
  if (voiceStatus == V_WAITING) {
    showWrapped("VOICE", laptopHost.length()
                             ? "thinking... (laptop transcribes + asks ollama)"
                             : "thinking... (PC transcribes + asks ollama)");
    return;
  }
  if (voiceStatus == V_NOLINK) {
    showWrapped("VOICE", laptopHost.length()
                             ? "no answer from laptop. is server.py running?"
                             : "no reply. start mazerunner_voice.py on the PC.");
    return;
  }
  if (voiceStatus == V_RESULT) {
    String both = voiceHeard;
    if (voiceReply.length()) both += String("\nAI: ") + voiceReply;
    showWrapped("YOU SAID", both);
    return;
  }
  // idle
  String msg = "Hold BTN2, speak, release.\n";
  msg += laptopHost.length() ? ("Laptop: " + laptopHost) : String("USB: mazerunner_voice.py");
  msg += "\nIP: " + botIP;
  if (lastVoiceText.length()) msg += String("\nLast: ") + lastVoiceText;
  showWrapped("VOICE", msg);
}

void voiceStart() {
  if (!micOk) return;
  // keep wifi uploads short, 5s is plenty for one sentence
  size_t secs = laptopHost.length() ? 5 : voiceMaxSec();
  size_t maxSamples = secs * I2S_SAMPLE_RATE;
  if (voiceBufAlloc) { free(voiceBufAlloc); voiceBufAlloc = nullptr; voiceBuf = nullptr; }
  voiceBufAlloc = (uint8_t *)malloc(44 + maxSamples * sizeof(int16_t));
  if (!voiceBufAlloc) {
    voiceStatus = V_IDLE;
    showWrapped("VOICE", "out of memory for recording");
    return;
  }
  voiceBuf = (int16_t *)(voiceBufAlloc + 44);
  voiceCap = maxSamples;
  voiceLen = 0;
  voiceRec = true;
  voiceRecStart = millis();
  voiceStatus = V_RECORDING;
  i2s_zero_dma_buffer(I2S_PORT);
  Serial.println("voice: recording, release BTN2 to send");
}

void voiceCapture() {
  if (!voiceRec || !voiceBuf) return;
  int32_t tmp[I2S_READ_SAMPLES];
  size_t got = 0;
  if (i2s_read(I2S_PORT, tmp, sizeof(tmp), &got, pdMS_TO_TICKS(20)) == ESP_OK) {
    size_t n = got / sizeof(int32_t);
    for (size_t i = 0; i < n && voiceLen < voiceCap; i++) {
      int32_t s = tmp[i] >> 11;
      if (s > 32767) s = 32767;
      if (s < -32768) s = -32768;
      voiceBuf[voiceLen++] = (int16_t)s;
    }
  }
  if (voiceLen >= voiceCap) { voiceFinishSend(); return; } // hit the cap
  static unsigned long lastProg = 0;
  if (millis() - lastProg > 300) {
    lastProg = millis();
    int secs = (millis() - voiceRecStart) / 1000;
    int pct = voiceCap ? (int)(100 * voiceLen / voiceCap) : 0;
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("LISTENING...");
    display.drawRect(0, 20, 110, 10, SSD1306_WHITE);
    display.fillRect(1, 21, constrain(pct * 108 / 100, 0, 108), 8, SSD1306_WHITE);
    display.setCursor(0, 40);
    display.printf("%ds - release BTN2", secs);
    display.display();
  }
}

void voiceCancel() {
  voiceRec = false;
  if (voiceBufAlloc) { free(voiceBufAlloc); voiceBufAlloc = nullptr; voiceBuf = nullptr; }
  voiceCap = voiceLen = 0;
  voiceStatus = V_IDLE;
}

void voiceFinishSend() {
  voiceRec = false;
  uint32_t n = (uint32_t)(voiceLen * sizeof(int16_t));
  lastVoiceText = "";
  if (laptopHost.length()) {
    voiceSendWifi();
    return;
  }
  Serial.print("AUDHDR");
  Serial.write((const uint8_t *)&n, 4);
  Serial.flush();
  const uint8_t *p = (const uint8_t *)voiceBuf;
  size_t left = n;
  while (left) {
    size_t chunk = left > 512 ? 512 : left;
    size_t w = Serial.write(p, chunk);
    if (w == 0) break;
    p += w; left -= w;
  }
  Serial.println();
  Serial.printf("AUDEND %u\n", (unsigned)n);
  if (voiceBufAlloc) { free(voiceBufAlloc); voiceBufAlloc = nullptr; voiceBuf = nullptr; }
  voiceCap = voiceLen = 0;
  voiceStatus = V_WAITING;
  voiceWaitStart = millis();
  showVoicePage();
}

// -------------------- Voice over wifi --------------------
static void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xff; p[1] = v >> 8; }
static void put32(uint8_t *p, uint32_t v) {
  p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; p[2] = (v >> 16) & 0xff; p[3] = v >> 24;
}

static void wavHeader(uint8_t *h, uint32_t dataLen) {
  memcpy(h, "RIFF", 4);
  put32(h + 4, 36 + dataLen);
  memcpy(h + 8, "WAVEfmt ", 8);
  put32(h + 16, 16);
  put16(h + 20, 1);                  // pcm
  put16(h + 22, 1);                  // mono
  put32(h + 24, I2S_SAMPLE_RATE);
  put32(h + 28, I2S_SAMPLE_RATE * 2);
  put16(h + 32, 2);                  // block align
  put16(h + 34, 16);                 // bits
  memcpy(h + 36, "data", 4);
  put32(h + 40, dataLen);
}

void voiceSendWifi() {
  uint32_t dataLen = (uint32_t)(voiceLen * sizeof(int16_t));
  wavHeader(voiceBufAlloc, dataLen);
  voiceStatus = V_WAITING;
  voiceWaitStart = millis();
  showVoicePage();

  int code = 0;
  String resp = httpPostWav("http://" + laptopHost + ":5000/stt",
                            voiceBufAlloc, 44 + dataLen, &code);
  if (voiceBufAlloc) { free(voiceBufAlloc); voiceBufAlloc = nullptr; voiceBuf = nullptr; }
  voiceCap = voiceLen = 0;

  if (code <= 0 || code >= 400) {
    voiceStatus = V_NOLINK;
    Serial.printf("voice wifi failed, code %d\n", code);
    showVoicePage();
    return;
  }
  voiceHeard = jsonField(resp, "text");
  voiceReply = jsonField(resp, "reply");
  if (!voiceHeard.length()) voiceHeard = "(nothing heard)";
  lastVoiceText = voiceHeard + (voiceReply.length() ? " -> " + voiceReply : "");
  voiceStatus = V_RESULT;
  showVoicePage();
}

// PC answers "TXTHDR" + uint32le len + utf8 ("YOU: ...\nAI: ..."). Runs every loop.
// Tiny USB console for bench testing. Send !P for one sensor sample, !A to
// start the autonomous page, !X to stop, !C to re-zero the gyro, !0 to reset
// the wheel trim, !T<percent> to set it (e.g. !T109 = 1.09), !S for a 2 s
// straight-line test at fixed PWM, and !L/!R/!F/!B for short movement bursts.
// The robot still has to be on a clear patch.
void handleSerialCmd(char c) {
  switch (c) {
    case 'P': case 'p': {
      uint16_t l = sensorLeft.readRangeContinuousMillimeters();
      bool lt = sensorLeft.timeoutOccurred();
      uint16_t r = sensorRight.readRangeContinuousMillimeters();
      bool rt = sensorRight.timeoutOccurred();
      readUltrasonic();
      Serial.printf("SENS F=%.1fcm L=%u%s R=%u%s H=%.1f BAL=%.3f INV=%d PAGE=%u\n",
                    distanceFront, l, lt ? "!" : "", r, rt ? "!" : "",
                    pose.heading, motorBalance, driveInvert ? 1 : 0, currentPage);
      break;
    }
    case 'A': case 'a':
      stopMotors();
      currentPage = 3;
      autoReset();
      Serial.println("AUTO start");
      break;
    case 'X': case 'x':
      stopMotors();
      currentPage = 0;
      showWelcomePage();
      Serial.println("stop");
      break;
    case 'C': case 'c':
      stopMotors();
      calibrateGyroBias();
      Serial.println("gyro calibrated");
      break;
    case '0':
      motorBalance = 1.0f;
      saveMotorBalance();
      Serial.println("trim reset: 1.000");
      break;
    case 'S': case 's':
      startStraightTest(130, true);
      break;
    case 'I': case 'i':
      driveInvert = !driveInvert;
      saveDriveInvert();
      Serial.printf("drive invert: %s\n", driveInvert ? "on" : "off");
      break;
    case '1': case '2': case '3': case '4':
      startWheelTest(c - '0');
      break;
    case 'J': case 'j':
      Serial.println(buildTelemetryJson());
      break;
    case 'W': case 'w': {
      wifiRetryAt = millis() + 60000;
      Serial.println("wifi scan: STA-only");
      WiFi.disconnect(true);
      WiFi.mode(WIFI_STA);
      delay(400);
      Serial.printf("scan mode %d status %d\n", (int)WiFi.getMode(), (int)WiFi.status());
      int n = WiFi.scanNetworks(false, true);
      Serial.printf("scan found %d\n", n);
      for (int i = 0; i < n && i < 20; i++) {
        Serial.printf("  %d: '%s' rssi %d ch %d auth %d\n", i,
                      WiFi.SSID(i).c_str(), WiFi.RSSI(i), WiFi.channel(i),
                      (int)WiFi.encryptionType(i));
      }
      WiFi.scanDelete();
      WiFi.mode(WIFI_AP_STA);
      WiFi.softAP(AP_SSID, AP_PASS);
      wifiBegin();
      wifiRetryAt = millis() + 20000;
      break;
    }
    case 'L': case 'l':
      stopMotors();
      spinCCW(110, 300);
      Serial.printf("TEST CCW H=%.1f\n", pose.heading);
      break;
    case 'R': case 'r':
      stopMotors();
      spinCW(110, 300);
      Serial.printf("TEST CW H=%.1f\n", pose.heading);
      break;
    case 'F': case 'f':
      moveForward(130, 130);
      delay(500);
      brakeMotors(30);
      Serial.println("TEST FWD");
      break;
    case 'B': case 'b':
      moveBackward(130, 130);
      delay(500);
      brakeMotors(30);
      Serial.println("TEST BACK");
      break;
    default:
      break;
  }
}

// Manual wheel trim from the serial console. The gyro learner needs a long
// straight run and auto steers every cycle, so bench tuning sets it by hand.
void setTrimPercent(int pct) {
  pct = constrain(pct, 50, 160);
  motorBalance = pct / 100.0f;
  saveMotorBalance();
  Serial.printf("trim set: %.3f\n", motorBalance);
}

void pollSerialReply() {
  static uint8_t stage = 0; // 0 = magic, 1 = len, 2 = payload
  static bool cmd = false;
  static bool trimNum = false;
  static String trimDigits = "";
  static uint8_t mi = 0, li = 0;
  static uint32_t tlen = 0;
  static String payload = "";
  const char *magic = "TXTHDR";
  while (Serial.available()) {
    uint8_t c = Serial.read();
    if (stage == 0) {
      if (trimNum) {
        // !T<digits> ends at the first non-digit, normally a newline. The
        // same byte may start the next command, so re-arm on '!'.
        if (c >= '0' && c <= '9') { trimDigits += (char)c; continue; }
        if (trimDigits.length()) setTrimPercent(trimDigits.toInt());
        trimNum = false;
        trimDigits = "";
        if (c == '!') cmd = true;
        continue;
      }
      if (cmd) {
        cmd = false;
        if (c == 'T' || c == 't') { trimNum = true; trimDigits = ""; }
        else handleSerialCmd((char)c);
        continue;
      }
      if (c == '!') { cmd = true; continue; }
      if (c == magic[mi]) { mi++; if (mi == 6) { stage = 1; li = 0; tlen = 0; } }
      else mi = (c == magic[0]) ? 1 : 0;
    } else if (stage == 1) {
      tlen |= ((uint32_t)c << (8 * li)); li++;
      if (li == 4) {
        if (tlen > 512) tlen = 512;
        payload = "";
        if (tlen == 0) { stage = 0; mi = 0; }
        else stage = 2;
      }
    } else {
      payload += (char)c;
      if (payload.length() >= tlen) {
        int k = payload.indexOf("\nAI:");
        if (k >= 0) {
          voiceHeard = payload.substring(0, k);
          voiceReply = payload.substring(k + 4);
        } else {
          voiceHeard = payload;
          voiceReply = "";
        }
        voiceHeard.trim(); voiceReply.trim();
        voiceHeard.replace("YOU:", "");
        voiceHeard.trim();
        lastVoiceText = voiceHeard + (voiceReply == "" ? "" : " -> " + voiceReply);
        voiceStatus = V_RESULT;
        if (currentPage == VOICE_PAGE) showVoicePage();
        stage = 0; mi = 0;
      }
    }
  }
}
