#include <HardwareSerial.h>
#include <Wire.h>
#include <Adafruit_MLX90614.h>
#include <Adafruit_MLX90640.h>
#include <WiFi.h>
#include <esp_now.h>

#define TCA_ADDR 0x70
#define TCA_MAX_CH 7
#define TCA_START_CH 2
#define TCA_END_CH 3

#define MLX40_FRAME (32 * 24)

#define MLX14_ADDR 0x5A

#define ERROR_LED 2

#define PMS_RX 9
#define PMS_TX 10

#define SCL 22
#define SDA 21

// #define BUZZER 19 // Relay
#define BUZZER 27 // Buzzer Tester
#define BEEP_NUM 5

#define SUCCESS 0

#define TAMPERING_OBJ_TEMP 35.0
#define TAMPERING_COUNT_MAX 5

#define FIRE_TEMP 110.0

#define I2C_FAIL_COUNT_MAX 3
#define PMS_FAIL_COUNT_MAX 3

Adafruit_MLX90640 mlx40;
// float frame[32 * 24];
float frame[MLX40_FRAME];
Adafruit_MLX90614 mlx14[2];
HardwareSerial pmsSerial(1);

struct pms5003st_data {
  uint16_t framelen;
  uint16_t pm10_standard;
  uint16_t pm25_standard;
  uint16_t pm100_standard;
  uint16_t pm10_env;
  uint16_t pm25_env;
  uint16_t pm100_env;
  uint16_t particles_03um;
  uint16_t particles_05um;
  uint16_t particles_10um;
  uint16_t particles_25um;
  uint16_t particles_50um;
  uint16_t particles_100um;
  uint16_t HCHO;
  uint16_t temp;
  uint16_t hum;
  uint16_t reserved;
  uint16_t checksum;
};

enum alert_types {
  ALERT_NONE,
  ALERT_TAMPERING,
  ALERT_VAPE,
  ALERT_CIGAR,
  ALERT_FIRE
};

struct data_message {
  int id;
  alert_types alert;
  char temp[8];
  char humid[8];
  float aqi;
  char aqi_eq[32];
};

enum error_type {
  MLX40_MISSING,
  MLX14_1_MISSING,
  MLX14_2_MISSING,
  ESP_NOW_FAILED,
  ESP_NOW_ADD_PEER_FAILED,
  PMS_TIMEOUT,
  I2C_BUS_ERROR,
  UNKNOWN_ERROR
};

bool readPMSdata(Stream *s);
float calculateAQI(float Cp, float breakpoints[][4], int n);
// void tcaSelect(uint8_t channel);
bool tcaSelect(uint8_t channel);
bool inRange(uint16_t val, uint16_t minV, uint16_t maxV);
alert_types detectSmokeType(pms5003st_data &d);
void beepPattern(alert_types type);
void showNormalReading(pms5003st_data &d, float maxTemp40);
void systemErrorShow(error_type error);
// void sendData();
void sendData(alert_types alert, uint16_t temp, uint16_t hum, float aqi);
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status);

uint8_t esp32_cam_mac[] = {0x6C, 0xC8, 0x40, 0x55, 0xB9, 0x84};

// PM2.5 Breakpoints (µg/m³)
float pm25_breakpoints[][4] = {
  {0.0, 12.0, 0, 50},
  {12.1, 35.4, 51, 100},
  {35.5, 55.4, 101, 150},
  {55.5, 150.4, 151, 200},
  {150.5, 250.4, 201, 300},
  {250.5, 500.4, 301, 500}
};

// PM10 Breakpoints (µg/m³)
float pm10_breakpoints[][4] = {
  {0, 54, 0, 50},
  {55, 154, 51, 100},
  {155, 254, 101, 150},
  {255, 354, 151, 200},
  {355, 424, 201, 300},
  {425, 604, 301, 500}
};

pms5003st_data data;
data_message mess;

int tampering_count = 0;
int vapeCount = 0;
int cigCount = 0;
int fireCount = 0;

void setup() {
  Serial.begin(115200);

  pinMode(ERROR_LED, OUTPUT);
  digitalWrite(ERROR_LED, LOW);

  pinMode(BUZZER, OUTPUT);

  // Relay.
  // digitalWrite(BUZZER, HIGH);

  // Buzzer Tester.
  digitalWrite(BUZZER, LOW);

  pmsSerial.begin(9600, SERIAL_8N1, PMS_RX, PMS_TX);
  Wire.begin(SDA, SCL);
  Wire.setClock(100000);
  
  Wire.beginTransmission(TCA_ADDR);
  if (Wire.endTransmission() != SUCCESS) {
    systemErrorShow(I2C_BUS_ERROR);
  }

  if (!mlx40.begin()) {
    systemErrorShow(MLX40_MISSING);
  }
  Serial.println("MLX90640 Found!");

  mlx40.setMode(MLX90640_INTERLEAVED);
  mlx40.setResolution(MLX90640_ADC_18BIT);
  mlx40.setRefreshRate(MLX90640_2_HZ);

  for (uint8_t ch = TCA_START_CH; ch <= TCA_END_CH; ch++) {
    if(!tcaSelect(ch)) systemErrorShow(I2C_BUS_ERROR);

    delay(100);

    Wire.beginTransmission(MLX14_ADDR);
    if (Wire.endTransmission() != SUCCESS) {
      if (ch == 2) systemErrorShow(MLX14_1_MISSING);
      if (ch == 3) systemErrorShow(MLX14_2_MISSING);
    }

    if (!mlx14[ch - 2].begin()) {
      if (ch == 2) systemErrorShow(MLX14_1_MISSING);
      if (ch == 3) systemErrorShow(MLX14_2_MISSING);
    } else {
      Serial.printf("MLX90614 found on channel %u\n", ch);
    }
  }

  Serial.println("\n Initializing ESP32-NOW...\n");

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    systemErrorShow(ESP_NOW_FAILED);
  }
  Serial.println("ESP-NOW Initialized!");

  esp_now_register_send_cb(OnDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, esp32_cam_mac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  peerInfo.ifidx = WIFI_IF_STA;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    systemErrorShow(ESP_NOW_ADD_PEER_FAILED);
  }
  Serial.println("ESP32-CAM Added to ESP-NOW Peer!");
  Serial.println("\nSystem initialized. Starting readings...\n");
}

void loop() {
  static unsigned long lastCheck = 0;
  static unsigned long lastPMS = millis();
  static int pmsFailCount = 0;
  static int i2cFailCount = 0;

  if (millis() - lastCheck < 1000) return;
  lastCheck = millis();

  bool i2cError = false;
  bool is_tampering = false;
  for (uint8_t ch = TCA_START_CH; ch <= TCA_END_CH; ch++) {
    if (!tcaSelect(ch)) {
      i2cError = true;
      continue;
    }

    delay(5);

    Wire.beginTransmission(MLX14_ADDR);
    if (Wire.endTransmission() != SUCCESS) {
      Serial.printf("I2C NACK on MLX90614 #%u\n", ch);
      i2cError = true;
      continue;
    }
    
    float obj = mlx14[ch - 2].readObjectTempC();
    if (isnan(obj)) {
      Serial.printf("MLX90614 #%u returned NAN\n", ch);
      i2cError = true;
      continue;
    }

    if (obj >= TAMPERING_OBJ_TEMP) is_tampering = true;
    Serial.printf("Sensor %u | Obj: %.2f°C\n", ch, obj);
  }

  if (i2cError) {
    if (++i2cFailCount >= I2C_FAIL_COUNT_MAX) {
      systemErrorShow(I2C_BUS_ERROR);
    }
  } else {
    i2cFailCount = 0;
  }

  if (is_tampering) tampering_count++;
  else tampering_count = 0;

  if (tampering_count >= TAMPERING_COUNT_MAX) {
    sendData(ALERT_TAMPERING, 0, 0, 0);

    Serial.println("High Object Temp Alert!");
    beepPattern(ALERT_TAMPERING);
    tampering_count = 0;
  }

  float maxTemp40 = -999.0;
  if (mlx40.getFrame(frame) == SUCCESS) {
    for (int i = 0; i < MLX40_FRAME; i++)
      if (frame[i] > maxTemp40) maxTemp40 = frame[i];
  } else {
    Serial.println("MLX90640 frame read failed!");
    if (++i2cFailCount >= I2C_FAIL_COUNT_MAX) systemErrorShow(MLX40_MISSING);
  }

  if(maxTemp40 >= 110.0) {
    Serial.print("Alert Type: "); Serial.println(ALERT_FIRE);
    sendData(ALERT_FIRE, 0, 0, 0);
    beepPattern(ALERT_FIRE);
  }

  if(readPMSdata(&pmsSerial)) {
    lastPMS = millis();
    pmsFailCount = 0;
  } else {
    if (millis() - lastPMS > 15000) {  // 15s timeout
      if (++pmsFailCount >= PMS_FAIL_COUNT_MAX) {
        systemErrorShow(PMS_TIMEOUT);
      }
      Serial.println("PMS5003ST Timeout - Retrying...");
      return;
    }
  }
  
  float aqi_pm25 = calculateAQI(data.pm25_env, pm25_breakpoints, 6);
  float aqi_pm10 = calculateAQI(data.pm100_env, pm10_breakpoints, 6);
  float overall_aqi = max(aqi_pm25, aqi_pm10);
  
  Serial.print("AQI: "); Serial.println(overall_aqi);
  Serial.print("AQI Level: ");
  if(overall_aqi <= 50) {
    Serial.println("Good");
  } else if(overall_aqi <= 100) {
    Serial.println("Moderate");
  } else if(overall_aqi <= 150) {
    Serial.println("Unhealthy for Sensitive Groups");
  } else if(overall_aqi <= 200) {
    Serial.println("Unhealthy");
  } else if(overall_aqi <= 300) {
    Serial.println("Very Unhealthy");
  } else {
    Serial.println("Hazardous");
  }

  alert_types type = detectSmokeType(data);
  if(type != ALERT_NONE) {
    Serial.print("Alert Type: "); Serial.println(type);
    sendData(type, 0, 0, 0);
    beepPattern(type);
  } else {
    sendData(ALERT_NONE, data.temp, data.hum, overall_aqi);
    showNormalReading(data, maxTemp40);
  }
}

// ---------------------- Helper Functions ------------------------

/*
void tcaSelect(uint8_t channel) {
  if (channel > TCA_MAX_CH) return;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
}
*/

bool tcaSelect(uint8_t channel) {
  if (channel > TCA_MAX_CH) return false;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << channel);
  uint8_t res = Wire.endTransmission();
  if (res != SUCCESS) {
    Serial.printf("tcaSelect: failed to select channel %u (I2C err %u)\n", channel, res);
    return false;
  }
  return true;
}


bool inRange(uint16_t val, uint16_t minV, uint16_t maxV) {
  return val >= minV && val <= maxV;
}

alert_types detectSmokeType(pms5003st_data &d) {  
  if (inRange(d.pm10_env, 100, 225) &&
      inRange(d.pm25_env, 105, 720) &&
      inRange(d.pm100_env, 190, 900) &&
      inRange(d.particles_03um, 25500, 61280) &&
      inRange(d.particles_05um, 7625, 19660) &&
      inRange(d.particles_10um, 2080, 10450)) {
    return ALERT_CIGAR;
  }

  if (inRange(d.pm10_env, 32, 210) &&
      inRange(d.pm25_env, 85, 1531) &&
      inRange(d.pm100_env, 70, 2866) &&
      inRange(d.particles_03um, 7761, 65535) &&
      inRange(d.particles_05um, 2246, 23499) &&
      inRange(d.particles_10um, 482, 21087) &&
      inRange(d.particles_25um, 44, 11010)) {
    return ALERT_VAPE;
  }

/*
  if (inRange(d.pm10_env, 55, 290) &&
      inRange(d.pm25_env, 58, 610) &&
      inRange(d.pm100_env, 90, 660) &&
      inRange(d.particles_03um, 15000, 65450) &&
      inRange(d.particles_05um, 4333, 20920)
      && maxTemp40 >= 110.0) {
        */

  return ALERT_NONE;
}

void showNormalReading(pms5003st_data &d, float maxTemp40) {
  Serial.println("\n=======================================");
  Serial.println("NORMAL ENVIRONMENT READING");
  Serial.println("---------------------------------------");
  Serial.printf("PM1.0: %u | PM2.5: %u | PM10: %u\n", d.pm10_standard, d.pm25_standard, d.pm100_standard);
  Serial.printf("Temperature: %.1f°C | Humidity: %.1f%%RH\n", d.temp / 10.0, d.hum / 10.0);
  Serial.printf("Formaldehyde: %.3f mg/m³\n", d.HCHO / 1000.0);
  Serial.printf("MLX90640 Max Temp: %.2f°C\n", maxTemp40);
  Serial.println("No smoke or fire detected.");
  Serial.println("=======================================\n");
}

void beepPattern(alert_types type) {
  switch (type) {
    case ALERT_TAMPERING: // 1 beep per sec (5x)
      for (int i = 0; i < BEEP_NUM; i++) {
        // digitalWrite(BUZZER, LOW); // Relay
        digitalWrite(BUZZER, HIGH); // Buzzer Tester
        delay(200);
        // digitalWrite(BUZZER, HIGH); // Relay
        digitalWrite(BUZZER, LOW); // Buzzer Tester
        delay(800);
      }
      break;

    case ALERT_VAPE: // 2 beeps/sec (Vape)
      for (int i = 0; i < BEEP_NUM; i++) {
        for (int j = 0; j < 2; j++) {
          // digitalWrite(BUZZER, LOW); // Relay
          digitalWrite(BUZZER, HIGH); // Buzzer Tester
          delay(100);
          // digitalWrite(BUZZER, HIGH); // Relay
          digitalWrite(BUZZER, LOW); // Buzzer Tester
          delay(150);
        }
        delay(300);
      }
      break;

    case ALERT_CIGAR: // 3 beeps/sec (Cigarette)
      for (int i = 0; i < BEEP_NUM; i++) {
        for (int j = 0; j < 3; j++) {
          // digitalWrite(BUZZER, LOW); // Relay
          digitalWrite(BUZZER, HIGH); // Buzzer Tester
          delay(80);
          // digitalWrite(BUZZER, HIGH); // Relay
          digitalWrite(BUZZER, LOW); // Buzzer Tester
          delay(120);
        }
        delay(200);
      }
      break;

    case ALERT_FIRE: // Continuous 5s (Fire)
      // digitalWrite(BUZZER, LOW); // Relay
      digitalWrite(BUZZER, HIGH); // Buzzer Tester
      delay(5000);
      // digitalWrite(BUZZER, HIGH); // Relay
      digitalWrite(BUZZER, LOW); // Buzzer Tester
      break;
  }
}

// TODO: Save yung mga need isave sa variable sa function na to.
bool readPMSdata(Stream *s) {
  if (s->available() < 40) return false;
  while (s->peek() != 0x42) {
    s->read();
    if (!s->available()) return false;
  }
  if (s->available() < 40) return false;

  uint8_t buffer[40];
  s->readBytes(buffer, 40);
  if (buffer[0] != 0x42 || buffer[1] != 0x4D) return false;

  uint16_t sum = 0;
  for (int i = 0; i < 38; i++) sum += buffer[i];
  uint16_t checksum = (buffer[38] << 8) | buffer[39];
  if (sum != checksum) return false;

  // uint16_t buffer_u16[19];
  // for (int i = 0; i < 19; i++)
  //   buffer_u16[i] = (buffer[2 + i * 2] << 8) | buffer[2 + i * 2 + 1];

  // memcpy(&data, buffer_u16, sizeof(pms5003st_data) - 2);
  auto u16 = [&](int idx)->uint16_t {
    return (uint16_t)( (buffer[2 + idx*2] << 8) | buffer[2 + idx*2 + 1] );
  };

  data.framelen        = u16(0);
  data.pm10_standard   = u16(1);
  data.pm25_standard   = u16(2);
  data.pm100_standard  = u16(3);
  data.pm10_env        = u16(4);
  data.pm25_env        = u16(5);
  data.pm100_env       = u16(6);
  data.particles_03um  = u16(7);
  data.particles_05um  = u16(8);
  data.particles_10um  = u16(9);
  data.particles_25um  = u16(10);
  data.particles_50um  = u16(11);
  data.particles_100um = u16(12);
  data.HCHO            = u16(13);
  data.temp            = u16(14);
  data.hum             = u16(15);
  data.reserved        = u16(16);
  data.checksum = checksum;
  return true;
}

void sendData(alert_types alert, uint16_t temp, uint16_t hum, float aqi) {
  memset(&mess, 0, sizeof(mess));
  mess.id = 1;
  mess.alert = alert;
  if (alert != ALERT_NONE) {
    strncpy(mess.temp, "----", sizeof(mess.temp)-1);
    strncpy(mess.humid, "----", sizeof(mess.humid)-1);
    strncpy(mess.aqi_eq, "----", sizeof(mess.aqi_eq)-1);
  } else {
    snprintf(mess.temp, sizeof(mess.temp), "%.1f", temp / 10.0);
    snprintf(mess.humid, sizeof(mess.humid), "%.1f", hum / 10.0);
    const char* eq = (aqi <= 50)  ? "Good" :
                     (aqi <= 100) ? "Moderate" :
                     (aqi <= 150) ? "Unhealthy for Sensitive Groups" :
                     (aqi <= 200) ? "Unhealthy" :
                     (aqi <= 300) ? "Very Unhealthy" : "Hazardous";
    strncpy(mess.aqi_eq, eq, sizeof(mess.aqi_eq)-1);
  }
  mess.aqi = aqi;

  esp_err_t result = esp_now_send(esp32_cam_mac, (uint8_t *)&mess, sizeof(mess));
  if (result == ESP_OK) {
    Serial.println("Send queued OK");
  } else {
    Serial.printf("Send error: %s\n", esp_err_to_name(result));
  }
}

void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  Serial.print("Delivery Status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Success" : "Fail");
}

float calculateAQI(float Cp, float breakpoints[][4], int n) {
  for (int i = 0; i < n; i++) {
    if (Cp >= breakpoints[i][0] && Cp <= breakpoints[i][1]) {
      float Clow = breakpoints[i][0];
      float Chigh = breakpoints[i][1];
      float Ilow = breakpoints[i][2];
      float Ihigh = breakpoints[i][3];
      return ((Ihigh - Ilow) / (Chigh - Clow)) * (Cp - Clow) + Ilow;
    }
  }
  return -1; // Invalid
}

// TODO: Fix the error handling.
void systemErrorShow(error_type error) {
  uint8_t num_of_blink = 0;
  const char* error_tp = "";
  const char* message = "";

  switch(error) {
    case MLX40_MISSING:
      num_of_blink = 1;
      error_tp = "MLX90640 Missing";
      message = "MLX90640 not found. Check wiring or power.";
      break;
    case MLX14_1_MISSING:
      num_of_blink = 2;
      error_tp = "MLX90614 #1 Missing";
      message = "MLX90614 on channel 2 not found.";
      break;
    case MLX14_2_MISSING:
      num_of_blink = 3;
      error_tp = "MLX90614 #2 Missing";
      message = "MLX90614 on channel 3 not found.";
      break;
    case ESP_NOW_FAILED:
      num_of_blink = 4;
      error_tp = "ESP-NOW Init Failed";
      message = "Check WiFi initialization.";
      break;
    case ESP_NOW_ADD_PEER_FAILED:
      num_of_blink = 5;
      error_tp = "ESP-NOW Add Peer Failed";
      message = "Peer registration (ESP32-CAM) failed.";
      break;
    case PMS_TIMEOUT:
      num_of_blink = 6;
      error_tp = "PMS Timeout";
      message = "No data from PMS5003ST. Check UART or power.";
      break;
    case I2C_BUS_ERROR:
      num_of_blink = 7;
      error_tp = "I2C Bus Error";
      message = "I2C communication failed (NACK or timeout).";
      break;
    default:
      num_of_blink = 8;
      error_tp = "Unknown Error";
      message = "An unspecified fault occurred.";
      break;
  }

  Serial.println("\n======================");
  Serial.printf("SYSTEM ERROR [%d]: %s\n", error, error_tp);
  Serial.println(message);
  Serial.println("System will retry after 5 seconds...");
  Serial.println("======================\n");

  // Blink pattern (visual indicator)
  for (uint8_t attempt = 0; attempt < 5; attempt++) {
    for (uint8_t i = 0; i < num_of_blink; i++) {
      digitalWrite(ERROR_LED, HIGH);
      delay(200);
      digitalWrite(ERROR_LED, LOW);
      delay(200);
    }
    delay(1000);
  }

  Serial.println("Restarting system...");
  delay(1000);
  esp_restart();  // Safe software reboot
}