#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

/*
  졸작 자세 교정 웨어러블 ESP32 코드

  기능
  1. MPU6050 센서 2개 읽기
  2. 센서1, 센서2를 서로 다른 I2C 버스로 분리해서 센서2 0.0 문제 방지
  3. BLE Notify로 Flutter 앱에 실시간 데이터 전송
  4. 시리얼 모니터에는 1초에 한 번 출력
  5. 자세 상태를 사용자가 보기 좋은 문장으로 전송
*/

// ===================== 핀 설정 =====================

// 센서1 I2C 핀
#define SENSOR1_SDA 21
#define SENSOR1_SCL 22

// 센서2 I2C 핀
// 본인 배선이 다르면 여기만 바꾸면 됨
#define SENSOR2_SDA 25
#define SENSOR2_SCL 26

// 진동 모터, 부저 핀
#define MOTOR_PIN 27
#define BUZZER_PIN 14

// MPU6050 기본 주소
#define MPU_ADDR 0x68

// BLE 설정
#define DEVICE_NAME "Posture_ESP32"
#define SERVICE_UUID        "12345678-1234-1234-1234-1234567890ab"
#define CHARACTERISTIC_UUID "abcd1234-ab12-cd34-ef56-abcdef123456"

// 자세 판정 기준
const float BAD_POSTURE_ANGLE = 25.0;     // 이 각도 이상이면 나쁜 자세
const unsigned long BAD_HOLD_TIME = 3000; // 3초 이상 유지되면 경고
const unsigned long SEND_INTERVAL = 1000; // 1초마다 전송

// ===================== BLE 변수 =====================

BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;
bool deviceConnected = false;

// ===================== 센서 구조체 =====================

struct SensorData {
  float ax;
  float ay;
  float az;

  float gx;
  float gy;
  float gz;

  float angleX;
  float angleY;
  float smoothAngle;
  bool ok;
};

SensorData sensor1;
SensorData sensor2;

// 센서2는 Wire1 사용
TwoWire I2C_2 = TwoWire(1);

unsigned long lastSendTime = 0;
unsigned long badStartTime = 0;

bool badPostureHolding = false;

// ===================== BLE 콜백 =====================

class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    deviceConnected = true;
    Serial.println("BLE 연결됨");
  }

  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    Serial.println("BLE 연결 끊김");
    BLEDevice::startAdvertising();
  }
};

// ===================== MPU6050 함수 =====================

bool writeMPU(TwoWire &wire, uint8_t reg, uint8_t data) {
  wire.beginTransmission(MPU_ADDR);
  wire.write(reg);
  wire.write(data);
  return wire.endTransmission() == 0;
}

bool initMPU(TwoWire &wire, const char* name) {
  wire.beginTransmission(MPU_ADDR);
  byte error = wire.endTransmission();

  if (error != 0) {
    Serial.print(name);
    Serial.println(" 연결 실패");
    return false;
  }

  // MPU6050 깨우기
  if (!writeMPU(wire, 0x6B, 0x00)) {
    Serial.print(name);
    Serial.println(" 전원 설정 실패");
    return false;
  }

  // 자이로 범위 ±250 deg/s
  writeMPU(wire, 0x1B, 0x00);

  // 가속도 범위 ±2g
  writeMPU(wire, 0x1C, 0x00);

  Serial.print(name);
  Serial.println(" 연결 성공");
  return true;
}

bool readMPU(TwoWire &wire, SensorData &data) {
  wire.beginTransmission(MPU_ADDR);
  wire.write(0x3B);

  if (wire.endTransmission(false) != 0) {
    data.ok = false;
    return false;
  }

  int bytesRead = wire.requestFrom(MPU_ADDR, 14, true);

  if (bytesRead != 14) {
    data.ok = false;
    return false;
  }

  int16_t rawAx = wire.read() << 8 | wire.read();
  int16_t rawAy = wire.read() << 8 | wire.read();
  int16_t rawAz = wire.read() << 8 | wire.read();

  int16_t rawTemp = wire.read() << 8 | wire.read();

  int16_t rawGx = wire.read() << 8 | wire.read();
  int16_t rawGy = wire.read() << 8 | wire.read();
  int16_t rawGz = wire.read() << 8 | wire.read();

  data.ax = rawAx / 16384.0;
  data.ay = rawAy / 16384.0;
  data.az = rawAz / 16384.0;

  data.gx = rawGx / 131.0;
  data.gy = rawGy / 131.0;
  data.gz = rawGz / 131.0;

  // 기울기 계산
  data.angleX = atan2(data.ay, data.az) * 180.0 / PI;
  data.angleY = atan2(-data.ax, sqrt(data.ay * data.ay + data.az * data.az)) * 180.0 / PI;

  // 부드럽게 만들기
  data.smoothAngle = data.smoothAngle * 0.85 + data.angleY * 0.15;

  data.ok = true;
  return true;
}

// ===================== 자세 판정 =====================

String getPostureText(float angle1, float angle2) {
  float mainAngle = max(abs(angle1), abs(angle2));

  if (!sensor1.ok && !sensor2.ok) {
    return "센서 연결을 확인해주세요";
  }

  if (mainAngle < 10) {
    return "바른 자세 유지 중";
  } 
  else if (mainAngle < BAD_POSTURE_ANGLE) {
    return "살짝 기울어진 상태";
  } 
  else {
    return "허리가 많이 굽은 상태";
  }
}

bool isBadPosture(float angle1, float angle2) {
  float mainAngle = max(abs(angle1), abs(angle2));
  return mainAngle >= BAD_POSTURE_ANGLE;
}

void controlFeedback(bool badPosture) {
  if (badPosture) {
    digitalWrite(MOTOR_PIN, HIGH);
    digitalWrite(BUZZER_PIN, HIGH);
  } else {
    digitalWrite(MOTOR_PIN, LOW);
    digitalWrite(BUZZER_PIN, LOW);
  }
}

// ===================== BLE 전송 =====================

void sendBLEData() {
  float angle1 = sensor1.smoothAngle;
  float angle2 = sensor2.smoothAngle;

  String postureText = getPostureText(angle1, angle2);

  bool nowBad = isBadPosture(angle1, angle2);
  bool warning = false;

  if (nowBad) {
    if (!badPostureHolding) {
      badPostureHolding = true;
      badStartTime = millis();
    }

    if (millis() - badStartTime >= BAD_HOLD_TIME) {
      warning = true;
    }
  } else {
    badPostureHolding = false;
    badStartTime = 0;
  }

  controlFeedback(warning);

  String json = "{";
  json += "\"sensor1_angle\":" + String(angle1, 2) + ",";
  json += "\"sensor2_angle\":" + String(angle2, 2) + ",";
  json += "\"sensor1_ok\":" + String(sensor1.ok ? "true" : "false") + ",";
  json += "\"sensor2_ok\":" + String(sensor2.ok ? "true" : "false") + ",";
  json += "\"posture\":\"" + postureText + "\",";
  json += "\"warning\":" + String(warning ? "true" : "false");
  json += "}";

  Serial.println("================================");
  Serial.print("센서1 각도: ");
  Serial.println(angle1, 2);

  Serial.print("센서2 각도: ");
  Serial.println(angle2, 2);

  Serial.print("자세 상태: ");
  Serial.println(postureText);

  Serial.print("경고 여부: ");
  Serial.println(warning ? "경고" : "정상");

  Serial.print("BLE 전송 데이터: ");
  Serial.println(json);

  if (deviceConnected) {
    pCharacteristic->setValue(json.c_str());
    pCharacteristic->notify();
  }
}

// ===================== SETUP =====================

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("Posture ESP32 시작");

  pinMode(MOTOR_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(MOTOR_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  // 센서1 I2C 시작
  Wire.begin(SENSOR1_SDA, SENSOR1_SCL);
  Wire.setClock(100000);

  // 센서2 I2C 시작
  I2C_2.begin(SENSOR2_SDA, SENSOR2_SCL);
  I2C_2.setClock(100000);

  // 초기값
  sensor1.smoothAngle = 0;
  sensor2.smoothAngle = 0;

  // MPU 초기화
  bool s1 = initMPU(Wire, "센서1");
  bool s2 = initMPU(I2C_2, "센서2");

  sensor1.ok = s1;
  sensor2.ok = s2;

  // BLE 초기화
  BLEDevice::init(DEVICE_NAME);

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);

  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_NOTIFY
  );

  pCharacteristic->addDescriptor(new BLE2902());

  pService->start();

  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);

  BLEDevice::startAdvertising();

  Serial.println("BLE 광고 시작");
  Serial.println("앱에서 Posture_ESP32 검색");
}

// ===================== LOOP =====================

void loop() {
  readMPU(Wire, sensor1);
  readMPU(I2C_2, sensor2);

  if (millis() - lastSendTime >= SEND_INTERVAL) {
    lastSendTime = millis();
    sendBLEData();
  }
}