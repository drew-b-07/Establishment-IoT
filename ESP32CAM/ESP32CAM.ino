#include <WiFi.h>
#include <esp_now.h>
#include "FS.h"
#include "LittleFS.h"

#define FORMAT_LITTLEFS_IF_FAILED true

enum alert_types {
  ALERT_NONE,
  ALERT_TAMPERING,
  ALERT_VAPE,
  ALERT_CIGAR,
  ALERT_OTHER_SMOKE,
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

data_message incomingData;

void onReceive(const esp_now_recv_info_t *recvInfo, const uint8_t *data, int len);
void createFile(const char * path, const char * message);
void readFile(const char * path);
void updateFile(const char * path, const char * message);
void deleteFile(const char * path);

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (!LittleFS.begin(FORMAT_LITTLEFS_IF_FAILED)) {
    Serial.println("LittleFS Mount Failed!");
    return;
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  esp_now_register_recv_cb(onReceive);
}

void loop() {
  // Nothing here
}

/* ------------------- CRUD FUNCTIONS ------------------- */  
void onReceive(const esp_now_recv_info_t *recvInfo, const uint8_t *data, int len) {
  memcpy(&incomingData, data, sizeof(incomingData));

  Serial.printf("Received from: %02X:%02X:%02X:%02X:%02X:%02X\n",
                recvInfo->src_addr[0], recvInfo->src_addr[1], recvInfo->src_addr[2],
                recvInfo->src_addr[3], recvInfo->src_addr[4], recvInfo->src_addr[5]);

  Serial.printf("ID: %d\n", incomingData.id);
  Serial.printf("Alert: %d\n", incomingData.alert);
  Serial.printf("Temp: %s°C\n", incomingData.temp);
  Serial.printf("Humid: %s%%\n", incomingData.humid);
  Serial.printf("AQI: %.1f\n", incomingData.aqi);
  Serial.printf("AQI Eq: %s\n", incomingData.aqi_eq);
  Serial.println();
}

// CREATE or OVERWRITE file
void createFile(const char * path, const char * message) {
  Serial.printf("\n[CREATE] Writing to file: %s\n", path);

  File file = SPIFFS.open(path, FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing!");
    return;
  }

  if (file.print(message)) {
    Serial.println("File written successfully!");
  } else {
    Serial.println("Write failed!");
  }
  file.close();
}

// READ file content
void readFile(const char * path) {
  Serial.printf("\n[READ] Reading file: %s\n", path);

  File file = SPIFFS.open(path);
  if (!file || file.isDirectory()) {
    Serial.println("Failed to open file for reading!");
    return;
  }

  Serial.println("File content:");
  while (file.available()) {
    Serial.write(file.read());
  }
  Serial.println();
  file.close();
}

// UPDATE (Append data to file)
void updateFile(const char * path, const char * message) {
  Serial.printf("\n[UPDATE] Appending to file: %s\n", path);

  File file = SPIFFS.open(path, FILE_APPEND);
  if (!file) {
    Serial.println("Failed to open file for appending!");
    return;
  }

  if (file.print(message)) {
    Serial.println("File updated successfully!");
  } else {
    Serial.println("Append failed!");
  }
  file.close();
}

// DELETE file
void deleteFile(const char * path) {
  Serial.printf("\n[DELETE] Deleting file: %s\n", path);
  if (SPIFFS.remove(path)) {
    Serial.println("File deleted successfully!");
  } else {
    Serial.println("Delete failed (maybe file doesn’t exist).");
  }
}