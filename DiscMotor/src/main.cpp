#include <Arduino.h>
#include <cmath>

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include "TrapezoidalVelocity.hpp"
#include "VelocityServoStepper.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

// step generation
static VelocityServoStepper stepper = VelocityServoStepper(VelocityServoStepperConfig{
   .pin_dir = 32,
   .pin_pulse = 33,
   .steps_per_revolution = 800,
});

// control loop frequency
constexpr uint32_t kLoopFreqHz = 60;

// velocity profile
constexpr TrapezoidalLimits kVelocityLimits = {
   .max_duration = 60.0,
   .max_velocity = 360.0,
   .max_acceleration = 1000.0
};
static TrapezoidalVelocity velocity_profile = {};

// Mutex protecting velocity profile access
static SemaphoreHandle_t traj_mutex = nullptr;

namespace {

static void print_sta_mac() {
   // MAC reads as 00:00:00:00:00:00 if WiFi isn't initialized yet.
   WiFi.mode(WIFI_STA);
   delay(10);

   uint8_t mac[6] = {0};
   WiFi.macAddress(mac);

   Serial.print("ESP32 STA MAC: ");
   Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

// ESP-NOW packet: 4 bytes total.
// velocity_deg_s_x10 is velocity in 0.1 deg/s units.
struct __attribute__((packed)) EspNowSpeedPacket {
   float temperature = 0.0f;
   // int16_t velocity_deg_s_x10 = 0;
   // uint16_t seq = 0;
};
// static_assert(sizeof(EspNowSpeedPacket) == 4, "Unexpected ESP-NOW packet size");

// Controller uses a fixed acceleration (packet doesn't include it).
constexpr float kDefaultAccelDegS2 = 500.0f;

// If no command received within this window, we command default velocity.
constexpr uint32_t kCmdTimeoutMs = 5000;
constexpr float kDefaultVelocityDegS = 360.0f;

// ESP-NOW requires both devices to be on the same WiFi channel.
// If either device ever connects to an AP, the channel can change, so we lock it.
constexpr uint8_t kEspNowChannel = 0;

portMUX_TYPE g_cmd_mux = portMUX_INITIALIZER_UNLOCKED;
volatile float g_last_temp = 0;
// volatile int16_t g_last_velocity_x10 = 0;
// volatile uint16_t g_last_seq = 0;
volatile uint32_t g_last_cmd_rx_ms = 0;
volatile uint32_t g_rx_count = 0;

static void on_espnow_recv(const esp_now_recv_info_t* /*recv_info*/, const uint8_t* data, int len) {
   if (data == nullptr || len != static_cast<int>(sizeof(EspNowSpeedPacket))) {
      return;
   }

   EspNowSpeedPacket pkt{};
   memcpy(&pkt, data, sizeof(pkt));

   portENTER_CRITICAL_ISR(&g_cmd_mux);
   g_last_temp = pkt.temperature;
   // g_last_velocity_x10 = pkt.velocity_deg_s_x10;
   // g_last_seq = pkt.seq;
   g_last_cmd_rx_ms = millis();
   g_rx_count = g_rx_count + 1;
   portEXIT_CRITICAL_ISR(&g_cmd_mux);
}

static bool espnow_begin() {
   WiFi.mode(WIFI_STA);
   // Keep WiFi enabled; just ensure we are not associated.
   WiFi.disconnect(false, true);

   // Improves ESP-NOW reliability on some boards.
   (void)esp_wifi_set_ps(WIFI_PS_NONE);

   // Lock channel so TX/RX match.
   (void)esp_wifi_set_promiscuous(true);
   (void)esp_wifi_set_channel(kEspNowChannel, WIFI_SECOND_CHAN_NONE);
   (void)esp_wifi_set_promiscuous(false);

   // Optional: if you want to lock channel, uncomment and set a channel that matches the sender.
   // constexpr uint8_t kChannel = 1;
   // esp_wifi_set_promiscuous(true);
   // esp_wifi_set_channel(kChannel, WIFI_SECOND_CHAN_NONE);
   // esp_wifi_set_promiscuous(false);

   if (esp_now_init() != ESP_OK) {
      return false;
   }
   if (esp_now_register_recv_cb(on_espnow_recv) != ESP_OK) {
      return false;
   }

   return true;
}

static bool get_latest_cmd(float* velocity_deg_s, uint32_t* age_ms) {
   if (velocity_deg_s == nullptr || age_ms == nullptr) {
      return false;
   }

   float rx_temp = 0.0f;
   uint32_t rx_ms = 0;
   // int16_t v_x10 = 0;
   // uint16_t last_seq = 0;
   portENTER_CRITICAL(&g_cmd_mux);
   rx_ms = g_last_cmd_rx_ms;
   rx_temp = g_last_temp;
   // v_x10 = g_last_velocity_x10;
   // last_seq = g_last_seq;
   portEXIT_CRITICAL(&g_cmd_mux);

   const uint32_t now_ms = millis();
   *age_ms = (rx_ms == 0) ? 0xFFFFFFFFu : (now_ms - rx_ms);
   *velocity_deg_s = (rx_temp + 30.0f) * 360.0f / 60.0f;
   // *seq = last_seq;
   return true;
}

} // namespace

// 60 Hz control task (pinned to core 0 on ESP32)
static void control_task(void* /*unused*/) {
   // Use vTaskDelayUntil for consistent cadence.
   TickType_t period_ticks = static_cast<TickType_t>((configTICK_RATE_HZ + (kLoopFreqHz / 2)) / kLoopFreqHz);
   if (period_ticks < 1) {
      period_ticks = 1;
   }
   TickType_t last_wake = xTaskGetTickCount();

   for (;;) {
      vTaskDelayUntil(&last_wake, period_ticks);

      if (traj_mutex == nullptr) {
         continue;
      }

      if (xSemaphoreTake(traj_mutex, 0) != pdTRUE) {
         continue;
      }
      const TrapezoidalVelocityPoint point = velocity_profile.process(micros());
      xSemaphoreGive(traj_mutex);

      // Set velocity in deg/s.
      stepper.set_target_velocity(point.velocity);

   }
}

void setup() {

   Serial.begin(115200);
   delay(50);

   stepper.begin();

   velocity_profile.configure_limits(kVelocityLimits);

   traj_mutex = xSemaphoreCreateMutex();
   if (traj_mutex == nullptr) {
      Serial.println("Failed to create traj_mutex");
   }

   {
      print_sta_mac();

      if (!espnow_begin()) {
         Serial.println("ESP-NOW init failed (velocity cmds disabled)");
      } else {
         Serial.println("ESP-NOW receiver ready");

         uint8_t primary = 0;
         wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
         if (esp_wifi_get_channel(&primary, &second) == ESP_OK) {
            Serial.print("WiFi channel (locked): ");
            Serial.println(primary);
         }
      }
   }

   // Start the control task.
   {
      const BaseType_t rc = xTaskCreatePinnedToCore(
      control_task,
      "ctrl60hz",
      4096,
      nullptr,
      2,
      nullptr,
      0
      );
      if (rc != pdPASS) {
         Serial.println("Failed to create ctrl60hz task");
      }
   }

   velocity_profile.reset(micros(), 0.0);
}

void loop() {
   delay(50);

   float velocity_cmd_deg_s = 0.0f;
   uint32_t age_ms = 0xFFFFFFFFu;

   (void)get_latest_cmd(&velocity_cmd_deg_s, &age_ms);
   if (age_ms > kCmdTimeoutMs) {
      velocity_cmd_deg_s = kDefaultVelocityDegS; // command default velocity if no recent command received
   }

   if (traj_mutex != nullptr && xSemaphoreTake(traj_mutex, portMAX_DELAY) == pdTRUE) {
      velocity_profile.set_target(micros(), static_cast<double>(velocity_cmd_deg_s), static_cast<double>(kDefaultAccelDegS2));
      xSemaphoreGive(traj_mutex);
   }

   Serial.print("Speed cmd [deg/s], age [ms]: ");
   Serial.print(velocity_cmd_deg_s);
   Serial.print(", ");
   Serial.println(age_ms);

   // Serial.print("Seq: ");
   // Serial.println(seq);

   static uint32_t next_diag_ms = 0;
   const uint32_t now_ms = millis();
   if (static_cast<int32_t>(now_ms - next_diag_ms) >= 0) {
      next_diag_ms = now_ms + 1000;
      uint32_t rx_count = 0;
      portENTER_CRITICAL(&g_cmd_mux);
      rx_count = g_rx_count;
      portEXIT_CRITICAL(&g_cmd_mux);
      Serial.print("ESP-NOW rx packets: ");
      Serial.println(rx_count);
   }
}
