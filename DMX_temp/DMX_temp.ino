#include <SparkFunDMX.h>
#include <esp_now.h>
#include <WiFi.h>
SparkFunDMX dmx;
float mover = 0;
HardwareSerial dmxSerial(1);
uint8_t enPin = 21;
uint16_t numChannels = 18;
int UV = 0;
int uvSpeed = 5;
bool pulseBright = true;

typedef struct struct_message {
  float temp = 0;
} struct_message;
 
// Create a structured object
struct_message myData;

void OnDataRecv(const esp_now_recv_info* mac, const uint8_t *incomingData, int len) {
  memcpy(&myData, incomingData, sizeof(myData));
  Serial.print("Data received: ");
  Serial.println(len);
  Serial.print("Character Value: ");
  Serial.println(myData.temp);
}

void setup() {
  dmxSerial.begin(DMX_BAUD, DMX_FORMAT, 16, 17);
  dmxSerial.setRxTimeout(0);
  dmx.begin(dmxSerial, enPin, numChannels);
  dmx.setComDir(DMX_WRITE_DIR);
  Serial.begin(115200);
  // Set ESP32 as a Wi-Fi Station
  WiFi.mode(WIFI_STA);
 
  // Initilize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
    esp_now_register_recv_cb(OnDataRecv);
}

void loop() {
  wave(mover, myData.temp);
  mover += 0.1;
}


void wave(float offset, int temp) {
  int scaler = 60;
  if (pulseBright == true) {
    UV += uvSpeed;
    if (UV > 255) {
      pulseBright = false;
      UV = 255;
    }
  } else {
    UV = UV - uvSpeed;
    if (UV < 0) {
      pulseBright = true;
      UV = 0;
    }
  }

  for (float i = 0; i < 3; i++) {
    float wave = i / (3) * (2 * PI) + offset;
    float R = sin(wave + 4 * PI / 3) * 128 + scaler;
    float G = sin(wave) * 128 + scaler;
    float B = sin(wave + 2 * PI / 3) * 128 + scaler;
    if (R < 0) R = 0;
    if (G < 0) G = 0;
    if (B < 0) B = 0;
    if (temp < 0) {
      dmx.writeByte(R, 4 + (i * 6));
      dmx.writeByte(temp, 5 + (i * 6));
      dmx.writeByte(B, 3 + (i * 6));
    } else if (temp < 5) {
      dmx.writeByte(temp * 20, 1 + (i * 6));
      dmx.writeByte(temp * 5, 5 + (i * 6));
      dmx.writeByte(B, 3 + (i * 6));
    } else if (temp < 15) {
      dmx.writeByte(R, 1 + (i * 6));
      dmx.writeByte(B, 2 + (i * 6));
      dmx.writeByte(R, 3 + (i * 6));
    } else {
      dmx.writeByte(255, 1 + (i * 6));
      dmx.writeByte(R, 2 + (i * 6));
      dmx.writeByte(G/4, 3 + (i * 6));
    }
    dmx.writeByte(UV, 6 + (i * 6));
  }
  dmx.update();
  delay(100);
}
