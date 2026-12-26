
// #include <Arduino.h>
// #include <mutex>

// // ============================================================
// //  Pin Definitions (Controller Side)
// // ============================================================
// // الجويستيك (TX)
// #define JOY_TX_PIN     17
// #define JOY_RX_PIN     16
// #define AUX_PIN        23   // مفتاح الأمان: HIGH = إرسال، LOW = صمت

// const int JOY1_Y_PIN = 32; // Throttle
// const int JOY1_X_PIN = 33; // Yaw
// const int JOY2_Y_PIN = 34; // Pitch
// const int JOY2_X_PIN = 35; // Roll

// // التلمتري (RX)
// #define TEL_RX_PIN     14
// #define TEL_TX_PIN     12

// // ============================================================
// //  UART Instances
// // ============================================================
// HardwareSerial joystickSerial(1);  // إرسال الجويستيك (Hardware UART1)
// HardwareSerial telemetrySerial(2); // استقبال التلمتري (Hardware UART2 بدل RMT)

// // ============================================================
// //  Mutex for Serial Printing
// // ============================================================
// SemaphoreHandle_t serialMutex;

// // ============================================================
// //  Structs (Joystick)
// // ============================================================
// struct __attribute__((packed)) ControlData {
//   uint8_t header1 = 0xAA;
//   uint8_t header2 = 0x55;
//   int16_t throttle;
//   int16_t roll;
//   int16_t pitch;
//   int16_t yaw;
//   uint8_t checksum;
// };

// ControlData txData;
// unsigned long lastReadTime  = 0;
// unsigned long lastSendTime  = 0;
// unsigned long lastPrintTime = 0;

// float smoothThrottle = 1835;
// float smoothYaw      = 1914;
// float smoothPitch    = 1695;
// float smoothRoll     = 1750;
// const float SMOOTH_FACTOR = 0.20f;

// int16_t calibrateJoystick(float rawValue, int minVal, int centerVal, int maxVal) {
//   int deadband = 30;
//   if (abs(rawValue - centerVal) <= deadband) return 1500;
//   if (rawValue > centerVal) {
//     if (rawValue > maxVal) rawValue = maxVal;
//     return 1500 + (int16_t)((rawValue - (centerVal + deadband)) * 500.0 / (maxVal - (centerVal + deadband)));
//   }
//   if (rawValue < centerVal) {
//     if (rawValue < minVal) rawValue = minVal;
//     return 1500 - (int16_t)(((centerVal - deadband) - rawValue) * 500.0 / ((centerVal - deadband) - minVal));
//   }
//   return 1500;
// }

// uint8_t calculateChecksum(ControlData &data) {
//   uint8_t *ptr = (uint8_t*)&data;
//   uint8_t crc = 0xFF;
//   for (size_t i = 2; i < sizeof(ControlData) - 1; i++) {
//     crc ^= ptr[i];
//     for (int b = 0; b < 8; b++) {
//       crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
//     }
//   }
//   return crc;
// }

// // ============================================================
// //  Structs (Telemetry)
// // ============================================================
// #define SYNC1 0xBB
// #define SYNC2 0xCC

// struct __attribute__((packed)) GpsPosition {
//   uint8_t  packetId;
//   float    latitude;
//   float    longitude;
//   uint16_t speed_dkmph;
//   int16_t  altitude_m;
//   uint16_t course_ddeg;
// };

// struct __attribute__((packed)) TimeRadData {
//   uint8_t  packetId;
//   uint8_t  year_off;
//   uint8_t  month;
//   uint8_t  day;
//   uint8_t  hour;
//   uint8_t  minute;
//   uint8_t  second;
//   uint8_t  flags;
//   uint32_t cpm;
// };

// struct __attribute__((packed)) GasData {
//   uint8_t  packetId;
//   int16_t  temp_c_x100;
//   uint16_t press_hpa_x10;
//   uint16_t humid_x100;
//   uint8_t  pollution_pct;
//   uint16_t gas_res_kohm;
// };

// GpsPosition gpsPos;
// TimeRadData timeRad;
// GasData     gasData;

// uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
//   uint16_t crc = 0xFFFF;
//   for (size_t i = 0; i < len; i++) {
//     crc ^= (uint16_t)data[i] << 8;
//     for (uint8_t b = 0; b < 8; b++) {
//       if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
//       else              crc <<= 1;
//     }
//   }
//   return crc;
// }

// size_t payloadSize(uint8_t id) {
//   switch (id) {
//     case 1: return sizeof(GpsPosition);
//     case 2: return sizeof(TimeRadData);
//     case 3: return sizeof(GasData);
//     default: return 0;
//   }
// }

// enum RxState { S_SYNC1, S_SYNC2, S_ID, S_PAYLOAD, S_CRC1, S_CRC2 };
// RxState rxState = S_SYNC1;
// uint8_t rxBuf[64];
// size_t rxLen = 0, rxExpected = 0;
// uint16_t rxCrc = 0;
// unsigned long rxLastByteMs = 0;
// unsigned long rxGood = 0, rxBad = 0;

// void resetToSync(uint8_t b) {
//   if (b == SYNC1) rxState = S_SYNC2;
//   else            rxState = S_SYNC1;
// }

// void processLoraByte(uint8_t b) {
//   rxLastByteMs = millis();
//   switch (rxState) {
//     case S_SYNC1: if (b == SYNC1) rxState = S_SYNC2; break;
//     case S_SYNC2:
//       if (b == SYNC2) rxState = S_ID;
//       else if (b == SYNC1) rxState = S_SYNC2;
//       else rxState = S_SYNC1;
//       break;
//     case S_ID:
//       rxExpected = payloadSize(b);
//       if (rxExpected > 0 && rxExpected <= sizeof(rxBuf)) {
//         rxBuf[0] = b; rxLen = 1;
//         rxState = (rxExpected > 1) ? S_PAYLOAD : S_CRC1;
//       } else resetToSync(b);
//       break;
//     case S_PAYLOAD:
//       rxBuf[rxLen++] = b;
//       if (rxLen >= rxExpected) rxState = S_CRC1;
//       break;
//     case S_CRC1: rxCrc = ((uint16_t)b) << 8; rxState = S_CRC2; break;
//     case S_CRC2:
//       rxCrc |= b;
//       if (crc16_ccitt(rxBuf, rxLen) == rxCrc) {
//         rxGood++; 
//         // Handle packet
//         uint8_t id = rxBuf[0];
//         if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//           if (id == 1 && rxLen == sizeof(GpsPosition)) {
//             memcpy(&gpsPos, rxBuf, rxLen);
//             Serial.printf("[POS] lat=%.6f lon=%.6f alt=%dm spd=%.1fkm/h crs=%.1f°\n",
//               gpsPos.latitude, gpsPos.longitude, gpsPos.altitude_m,
//               gpsPos.speed_dkmph / 10.0f, gpsPos.course_ddeg / 10.0f);
//           } else if (id == 2 && rxLen == sizeof(TimeRadData)) {
//             memcpy(&timeRad, rxBuf, rxLen);
//             float uSvDerived = timeRad.cpm / 151.0f;
//             Serial.printf("[T+R] 20%02d-%02d-%02d %02d:%02d:%02d fix=%d cpm=%lu uSv=%.2f\n",
//               timeRad.year_off, timeRad.month, timeRad.day,
//               timeRad.hour, timeRad.minute, timeRad.second,
//               timeRad.flags & 0x01, timeRad.cpm, uSvDerived);
//           } else if (id == 3 && rxLen == sizeof(GasData)) {
//             memcpy(&gasData, rxBuf, rxLen);
//             Serial.printf("[GAS] T=%.2f°C P=%.1fhPa H=%.2f%% pol=%d%% res=%ukΩ\n",
//               gasData.temp_c_x100 / 100.0f, gasData.press_hpa_x10 / 10.0f,
//               gasData.humid_x100 / 100.0f, gasData.pollution_pct, gasData.gas_res_kohm);
//           }
//           xSemaphoreGive(serialMutex);
//         }
//         rxState = S_SYNC1;
//       } else { rxBad++; resetToSync(b); }
//       break;
//   }
// }

// // ============================================================
// //  Task 1: Joystick TX (Core 1 - High Priority)
// // ============================================================
// void TaskJoystickCode(void * pvParameters) {
//   for(;;) {
//     unsigned long now = millis();

//     if (now - lastReadTime >= 1) {
//       lastReadTime = now;
//       smoothThrottle = (SMOOTH_FACTOR * analogRead(JOY1_Y_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothThrottle);
//       smoothYaw      = (SMOOTH_FACTOR * analogRead(JOY1_X_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothYaw);
//       smoothPitch    = (SMOOTH_FACTOR * analogRead(JOY2_Y_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothPitch);
//       smoothRoll     = (SMOOTH_FACTOR * analogRead(JOY2_X_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothRoll);
//     }

//     if (now - lastSendTime >= 10) {
//       lastSendTime = now;
//       txData.throttle = calibrateJoystick(smoothThrottle, 445, 1835, 3240);
//       txData.yaw      = calibrateJoystick(smoothYaw,      250, 1914, 3367);
//       txData.pitch    = calibrateJoystick(smoothPitch,    440, 1695, 3380);
//       txData.roll     = calibrateJoystick(smoothRoll,     350, 1750, 3210);
//       txData.checksum = calculateChecksum(txData);

//       if (digitalRead(AUX_PIN) == HIGH) {
//         joystickSerial.write((uint8_t*)&txData, sizeof(txData));
//       }

//       if (now - lastPrintTime >= 150) {
//         lastPrintTime = now;
//         if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//           Serial.printf("T:%d R:%d P:%d Y:%d | CRC:0x%02X\n",
//                         txData.throttle, txData.roll, txData.pitch, txData.yaw, txData.checksum);
//           xSemaphoreGive(serialMutex);
//         }
//       }
//     }
//     vTaskDelay(1 / portTICK_PERIOD_MS);
//   }
// }

// // ============================================================
// //  Task 2: Telemetry RX (Core 0 - Normal Priority)
// // ============================================================
// void TaskTelemetryCode(void * pvParameters) {
//   unsigned long lastStat = 0;
//   for(;;) {
//     if (rxState != S_SYNC1 && (millis() - rxLastByteMs) > 500) rxState = S_SYNC1;
    
//     while (telemetrySerial.available()) {
//       processLoraByte(telemetrySerial.read());
//     }

//     if (millis() - lastStat > 5000) {
//       lastStat = millis();
//       if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//         Serial.printf("[STAT] good=%lu bad=%lu\n", rxGood, rxBad);
//         xSemaphoreGive(serialMutex);
//       }
//     }
//     vTaskDelay(5 / portTICK_PERIOD_MS);
//   }
// }

// // ============================================================
// //  Setup
// // ============================================================
// void setup() {
//   Serial.begin(115200);
//   delay(100);

//   serialMutex = xSemaphoreCreateMutex();

//   // Joystick Pins
//   pinMode(JOY1_Y_PIN, INPUT);
//   pinMode(JOY1_X_PIN, INPUT);
//   pinMode(JOY2_Y_PIN, INPUT);
//   pinMode(JOY2_X_PIN, INPUT);
//   pinMode(AUX_PIN, INPUT_PULLUP);
//   analogReadResolution(12);
//   analogSetAttenuation(ADC_11db);

//   // UARTs
//   joystickSerial.begin(115200, SERIAL_8N1, JOY_RX_PIN, JOY_TX_PIN);
//   telemetrySerial.begin(115200, SERIAL_8N1, TEL_RX_PIN, TEL_TX_PIN);

//   Serial.println("Controller Ready: FreeRTOS Dual-Core Active (Hardware Serial)");
//   Serial.printf("sizeof(ControlData) = %u\n", (unsigned)sizeof(ControlData));
//   if (sizeof(ControlData) != 11) {
//     Serial.println("WARNING: sizeof != 11 — review struct packing!");
//   }

//   // Create Tasks
//   xTaskCreatePinnedToCore(
//     TaskJoystickCode, "JoystickTask", 10000, NULL, 5, NULL, 1
//   );

//   xTaskCreatePinnedToCore(
//     TaskTelemetryCode, "TelemetryTask", 10000, NULL, 1, NULL, 0
//   );
// }

// void loop() {
//   vTaskDelete(NULL);
// }


























// #include <Arduino.h>
// #include <WiFi.h>
// #include <ArduinoWebsockets.h> // ⚡ المكتبة الجديدة
// #include <ArduinoJson.h>
// #include <mutex>

// using namespace websockets;    // ⚡ ضروري للمكتبة الجديدة

// // ============================================================
// //  ⚙️ إعدادات الواي فاي والسيرفر (عدلها حسب شبكتك)
// // ============================================================
// const char* ssid = "Roj";
// const char* password = "RMN12345";
// const char* ws_server_ip = "192.168.1.103";  // ⚠️ ضع IP الحاسوب
// const uint16_t ws_server_port = 8080;

// WebsocketsClient webSocket; // ⚡ اسم الكلاس تغير

// // ============================================================
// //  Pin Definitions (Controller Side)
// // ============================================================
// #define JOY_TX_PIN     17
// #define JOY_RX_PIN     16
// #define AUX_PIN        23

// const int JOY1_Y_PIN = 32;
// const int JOY1_X_PIN = 33;
// const int JOY2_Y_PIN = 34;
// const int JOY2_X_PIN = 35;

// #define TEL_RX_PIN     14
// #define TEL_TX_PIN     12

// // ============================================================
// //  UART Instances
// // ============================================================
// HardwareSerial joystickSerial(1);  
// HardwareSerial telemetrySerial(2); 

// SemaphoreHandle_t serialMutex;
// SemaphoreHandle_t telemetryMutex;

// // ============================================================
// //  Structs (Joystick)
// // ============================================================
// struct __attribute__((packed)) ControlData {
//   uint8_t header1 = 0xAA;
//   uint8_t header2 = 0x55;
//   int16_t throttle;
//   int16_t roll;
//   int16_t pitch;
//   int16_t yaw;
//   uint8_t checksum;
// };

// ControlData txData;
// unsigned long lastReadTime  = 0;
// unsigned long lastSendTime  = 0;
// unsigned long lastPrintTime = 0;

// float smoothThrottle = 1835;
// float smoothYaw      = 1914;
// float smoothPitch    = 1695;
// float smoothRoll     = 1750;
// const float SMOOTH_FACTOR = 0.20f;

// int16_t calibrateJoystick(float rawValue, int minVal, int centerVal, int maxVal) {
//   int deadband = 30;
//   if (abs(rawValue - centerVal) <= deadband) return 1500;
//   if (rawValue > centerVal) {
//     if (rawValue > maxVal) rawValue = maxVal;
//     return 1500 + (int16_t)((rawValue - (centerVal + deadband)) * 500.0 / (maxVal - (centerVal + deadband)));
//   }
//   if (rawValue < centerVal) {
//     if (rawValue < minVal) rawValue = minVal;
//     return 1500 - (int16_t)(((centerVal - deadband) - rawValue) * 500.0 / ((centerVal - deadband) - minVal));
//   }
//   return 1500;
// }

// uint8_t calculateChecksum(ControlData &data) {
//   uint8_t *ptr = (uint8_t*)&data;
//   uint8_t crc = 0xFF;
//   for (size_t i = 2; i < sizeof(ControlData) - 1; i++) {
//     crc ^= ptr[i];
//     for (int b = 0; b < 8; b++) {
//       crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
//     }
//   }
//   return crc;
// }

// // ============================================================
// //  Structs (Telemetry)
// // ============================================================
// #define SYNC1 0xBB
// #define SYNC2 0xCC

// struct __attribute__((packed)) GpsPosition {
//   uint8_t  packetId;
//   float    latitude;
//   float    longitude;
//   uint16_t speed_dkmph;
//   int16_t  altitude_m;
//   uint16_t course_ddeg;
// };

// struct __attribute__((packed)) TimeRadData {
//   uint8_t  packetId;
//   uint8_t  year_off;
//   uint8_t  month;
//   uint8_t  day;
//   uint8_t  hour;
//   uint8_t  minute;
//   uint8_t  second;
//   uint8_t  flags;
//   uint32_t cpm;
// };

// struct __attribute__((packed)) GasData {
//   uint8_t  packetId;
//   int16_t  temp_c_x100;
//   uint16_t press_hpa_x10;
//   uint16_t humid_x100;
//   uint8_t  pollution_pct;
//   uint16_t gas_res_kohm;
// };

// struct WebTelemetry {
//   float lat = 0.0;
//   float lng = 0.0;
//   int16_t alt = 0;
//   float speed = 0.0;
//   uint32_t cpm = 0;
//   float uSv = 0.0;
//   float temp = 0.0;
//   float press = 0.0;
//   float hum = 0.0;
//   uint8_t pol = 0;
//   uint16_t gas = 0;
// } webData;

// uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
//   uint16_t crc = 0xFFFF;
//   for (size_t i = 0; i < len; i++) {
//     crc ^= (uint16_t)data[i] << 8;
//     for (uint8_t b = 0; b < 8; b++) {
//       if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
//       else              crc <<= 1;
//     }
//   }
//   return crc;
// }

// size_t payloadSize(uint8_t id) {
//   switch (id) {
//     case 1: return sizeof(GpsPosition);
//     case 2: return sizeof(TimeRadData);
//     case 3: return sizeof(GasData);
//     default: return 0;
//   }
// }

// enum RxState { S_SYNC1, S_SYNC2, S_ID, S_PAYLOAD, S_CRC1, S_CRC2 };
// RxState rxState = S_SYNC1;
// uint8_t rxBuf[64];
// size_t rxLen = 0, rxExpected = 0;
// uint16_t rxCrc = 0;
// unsigned long rxLastByteMs = 0;
// unsigned long rxGood = 0, rxBad = 0;

// void resetToSync(uint8_t b) {
//   if (b == SYNC1) rxState = S_SYNC2;
//   else            rxState = S_SYNC1;
// }

// void processLoraByte(uint8_t b) {
//   rxLastByteMs = millis();
//   switch (rxState) {
//     case S_SYNC1: if (b == SYNC1) rxState = S_SYNC2; break;
//     case S_SYNC2:
//       if (b == SYNC2) rxState = S_ID;
//       else if (b == SYNC1) rxState = S_SYNC2;
//       else rxState = S_SYNC1;
//       break;
//     case S_ID:
//       rxExpected = payloadSize(b);
//       if (rxExpected > 0 && rxExpected <= sizeof(rxBuf)) {
//         rxBuf[0] = b; rxLen = 1;
//         rxState = (rxExpected > 1) ? S_PAYLOAD : S_CRC1;
//       } else resetToSync(b);
//       break;
//     case S_PAYLOAD:
//       rxBuf[rxLen++] = b;
//       if (rxLen >= rxExpected) rxState = S_CRC1;
//       break;
//     case S_CRC1: rxCrc = ((uint16_t)b) << 8; rxState = S_CRC2; break;
//     case S_CRC2:
//       rxCrc |= b;
//       if (crc16_ccitt(rxBuf, rxLen) == rxCrc) {
//         rxGood++; 
//         uint8_t id = rxBuf[0];
//         if (xSemaphoreTake(telemetryMutex, portMAX_DELAY) == pdTRUE) {
//           if (id == 1 && rxLen == sizeof(GpsPosition)) {
//             GpsPosition tempGps;
//             memcpy(&tempGps, rxBuf, rxLen);
//             webData.lat = tempGps.latitude;
//             webData.lng = tempGps.longitude;
//             webData.alt = tempGps.altitude_m;
//             webData.speed = tempGps.speed_dkmph / 10.0f;
//           } else if (id == 2 && rxLen == sizeof(TimeRadData)) {
//             TimeRadData tempRad;
//             memcpy(&tempRad, rxBuf, rxLen);
//             webData.cpm = tempRad.cpm;
//             webData.uSv = tempRad.cpm / 151.0f;
//           } else if (id == 3 && rxLen == sizeof(GasData)) {
//             GasData tempGas;
//             memcpy(&tempGas, rxBuf, rxLen);
//             webData.temp = tempGas.temp_c_x100 / 100.0f;
//             webData.press = tempGas.press_hpa_x10 / 10.0f;
//             webData.hum = tempGas.humid_x100 / 100.0f;
//             webData.pol = tempGas.pollution_pct;
//             webData.gas = tempGas.gas_res_kohm;
//           }
//           xSemaphoreGive(telemetryMutex);
//         }
//         rxState = S_SYNC1;
//       } else { rxBad++; resetToSync(b); }
//       break;
//   }
// }

// // ============================================================
// //  Task 1: Joystick TX (Core 1)
// // ============================================================
// void TaskJoystickCode(void * pvParameters) {
//   for(;;) {
//     unsigned long now = millis();

//     if (now - lastReadTime >= 1) {
//       lastReadTime = now;
//       smoothThrottle = (SMOOTH_FACTOR * analogRead(JOY1_Y_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothThrottle);
//       smoothYaw      = (SMOOTH_FACTOR * analogRead(JOY1_X_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothYaw);
//       smoothPitch    = (SMOOTH_FACTOR * analogRead(JOY2_Y_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothPitch);
//       smoothRoll     = (SMOOTH_FACTOR * analogRead(JOY2_X_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothRoll);
//     }

//     if (now - lastSendTime >= 10) {
//       lastSendTime = now;
//       txData.throttle = calibrateJoystick(smoothThrottle, 445, 1835, 3240);
//       txData.yaw      = calibrateJoystick(smoothYaw,      250, 1914, 3367);
//       txData.pitch    = calibrateJoystick(smoothPitch,    440, 1695, 3380);
//       txData.roll     = calibrateJoystick(smoothRoll,     350, 1750, 3210);
//       txData.checksum = calculateChecksum(txData);

//       if (digitalRead(AUX_PIN) == HIGH) {
//         joystickSerial.write((uint8_t*)&txData, sizeof(txData));
//       }

//       if (now - lastPrintTime >= 150) {
//         lastPrintTime = now;
//         if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//           Serial.printf("T:%d R:%d P:%d Y:%d | CRC:0x%02X\n",
//                         txData.throttle, txData.roll, txData.pitch, txData.yaw, txData.checksum);
//           xSemaphoreGive(serialMutex);
//         }
//       }
//     }
//     vTaskDelay(1 / portTICK_PERIOD_MS);
//   }
// }

// // ============================================================
// //  Task 2: Telemetry RX (Core 0)
// // ============================================================
// void TaskTelemetryCode(void * pvParameters) {
//   unsigned long lastStat = 0;
//   for(;;) {
//     if (rxState != S_SYNC1 && (millis() - rxLastByteMs) > 500) rxState = S_SYNC1;
//     while (telemetrySerial.available()) {
//       processLoraByte(telemetrySerial.read());
//     }
//     if (millis() - lastStat > 5000) {
//       lastStat = millis();
//       if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//         Serial.printf("[STAT] good=%lu bad=%lu\n", rxGood, rxBad);
//         xSemaphoreGive(serialMutex);
//       }
//     }
//     vTaskDelay(5 / portTICK_PERIOD_MS);
//   }
// }

// // ============================================================
// //  Task 3: WebSocket TX (Core 0)
// // ============================================================
// void TaskWebSocketCode(void * pvParameters) {
//   if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//     Serial.print("Connecting to WiFi...");
//     xSemaphoreGive(serialMutex);
//   }
  
//   WiFi.begin(ssid, password);
//   while (WiFi.status() != WL_CONNECTED) {
//     vTaskDelay(500 / portTICK_PERIOD_MS);
//     if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//       Serial.print(".");
//       xSemaphoreGive(serialMutex);
//     }
//   }
  
//   if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//     Serial.println("\nWiFi Connected!");
//     Serial.print("Controller IP: ");
//     Serial.println(WiFi.localIP());
//     Serial.printf("Connecting to WebSocket Server at ws://%s:%d\n", ws_server_ip, ws_server_port);
//     xSemaphoreGive(serialMutex);
//   }

//   // ⚡ الاتصال بالمكتبة الجديدة
//   bool connected = webSocket.connect(ws_server_ip, ws_server_port, "/");
//   if (connected) {
//     if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//       Serial.println("✅ WebSocket Connected to PC Server!");
//       xSemaphoreGive(serialMutex);
//     }
//   } else {
//     if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//       Serial.println("❌ WebSocket Connection Failed!");
//       xSemaphoreGive(serialMutex);
//     }
//   }

//   unsigned long lastWsSend = 0;

//   for(;;) {
//     webSocket.poll(); // ⚡ دالة الـ Loop بالمكتبة الجديدة

//     // إرسال البيانات كل ثانية
//     if (webSocket.available() && (millis() - lastWsSend >= 1000)) {
//       lastWsSend = millis();
      
//       StaticJsonDocument<256> doc;
//       if (xSemaphoreTake(telemetryMutex, portMAX_DELAY) == pdTRUE) {
//         doc["lat"] = webData.lat;
//         doc["lng"] = webData.lng;
//         doc["alt"] = webData.alt;
//         doc["spd"] = webData.speed;
//         doc["cpm"] = webData.cpm;
//         doc["usv"] = webData.uSv;
//         doc["temp"] = webData.temp;
//         doc["pres"] = webData.press;
//         doc["hum"] = webData.hum;
//         doc["pol"] = webData.pol;
//         doc["gas"] = webData.gas;
//         xSemaphoreGive(telemetryMutex);
//       }
      
//       String jsonString;
//       serializeJson(doc, jsonString);
//       webSocket.send(jsonString); // ⚡ دالة الإرسال بالمكتبة الجديدة
      
//       if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//         Serial.print("Sent: ");
//         Serial.println(jsonString);
//         xSemaphoreGive(serialMutex);
//       }
//     }
//     vTaskDelay(10 / portTICK_PERIOD_MS);
//   }
// }

// // ============================================================
// //  Setup
// // ============================================================
// void setup() {
//   Serial.begin(115200);
//   delay(100);

//   serialMutex = xSemaphoreCreateMutex();
//   telemetryMutex = xSemaphoreCreateMutex();

//   pinMode(JOY1_Y_PIN, INPUT);
//   pinMode(JOY1_X_PIN, INPUT);
//   pinMode(JOY2_Y_PIN, INPUT);
//   pinMode(JOY2_X_PIN, INPUT);
//   pinMode(AUX_PIN, INPUT_PULLUP);
//   analogReadResolution(12);
//   analogSetAttenuation(ADC_11db);

//   joystickSerial.begin(115200, SERIAL_8N1, JOY_RX_PIN, JOY_TX_PIN);
//   telemetrySerial.begin(115200, SERIAL_8N1, TEL_RX_PIN, TEL_TX_PIN);

//   Serial.println("Controller Ready: FreeRTOS + WiFi + ArduinoWebSockets");

//   xTaskCreatePinnedToCore(TaskJoystickCode,  "JoystickTask",  10000, NULL, 5, NULL, 1);
//   xTaskCreatePinnedToCore(TaskTelemetryCode, "TelemetryTask", 10000, NULL, 2, NULL, 0);
//   xTaskCreatePinnedToCore(TaskWebSocketCode, "WebSocketTask", 10000, NULL, 1, NULL, 0);
// }

// void loop() {
//   vTaskDelete(NULL);
// }

































// #include <Arduino.h>
// #include <WiFi.h>
// #include <ArduinoWebsockets.h> // ⚡ المكتبة الجديدة
// #include <ArduinoJson.h>
// #include <esp_wifi.h>
// #include <mutex>

// using namespace websockets;    // ⚡ ضروري للمكتبة الجديدة

// // ============================================================
// //  ⚙️ إعدادات الواي فاي والسيرفر (عدلها حسب شبكتك)
// // ============================================================
// const char* ssid = "Roj";
// const char* password = "RMN12345";
// const char* ws_server_ip = "192.168.1.103";  // ⚠️ ضع IP الحاسوب
// const uint16_t ws_server_port = 8080;

// WebsocketsClient webSocket; // ⚡ اسم الكلاس تغير

// // ============================================================
// //  Pin Definitions (Controller Side)
// // ============================================================
// #define LED_BUILTIN_PIN 2
// #define JOY_TX_PIN     17
// #define JOY_RX_PIN     16
// #define AUX_PIN        23

// const int JOY1_Y_PIN = 32;
// const int JOY1_X_PIN = 33;
// const int JOY2_Y_PIN = 34;
// const int JOY2_X_PIN = 35;

// #define TEL_RX_PIN     14
// #define TEL_TX_PIN     12

// // ============================================================
// //  UART Instances
// // ============================================================
// HardwareSerial joystickSerial(1);  
// HardwareSerial telemetrySerial(2); 

// SemaphoreHandle_t serialMutex;
// SemaphoreHandle_t telemetryMutex;
// portMUX_TYPE joyTxMux = portMUX_INITIALIZER_UNLOCKED;

// // ============================================================
// //  Structs (Joystick)
// // ============================================================
// struct __attribute__((packed)) ControlData {
//   uint8_t header1 = 0xAA;
//   uint8_t header2 = 0x55;
//   int16_t throttle;
//   int16_t roll;
//   int16_t pitch;
//   int16_t yaw;
//   uint8_t checksum;
// };

// ControlData txData;
// unsigned long lastReadTime  = 0;
// unsigned long lastSendTime  = 0;
// unsigned long lastPrintTime = 0;
// unsigned long auxLowSince   = 0;

// float smoothThrottle = 1835;
// float smoothYaw      = 1914;
// float smoothPitch    = 1695;
// float smoothRoll     = 1750;
// const float SMOOTH_FACTOR = 0.20f;

// int16_t calibrateJoystick(float rawValue, int minVal, int centerVal, int maxVal) {
//   int deadband = 30;
//   if (abs(rawValue - centerVal) <= deadband) return 1500;
//   if (rawValue > centerVal) {
//     if (rawValue > maxVal) rawValue = maxVal;
//     return 1500 + (int16_t)((rawValue - (centerVal + deadband)) * 500.0 / (maxVal - (centerVal + deadband)));
//   }
//   if (rawValue < centerVal) {
//     if (rawValue < minVal) rawValue = minVal;
//     return 1500 - (int16_t)(((centerVal - deadband) - rawValue) * 500.0 / ((centerVal - deadband) - minVal));
//   }
//   return 1500;
// }

// uint8_t calculateChecksum(ControlData &data) {
//   uint8_t *ptr = (uint8_t*)&data;
//   uint8_t crc = 0xFF;
//   for (size_t i = 2; i < sizeof(ControlData) - 1; i++) {
//     crc ^= ptr[i];
//     for (int b = 0; b < 8; b++) {
//       crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
//     }
//   }
//   return crc;
// }

// // ============================================================
// //  Structs (Telemetry)
// // ============================================================
// #define SYNC1 0xBB
// #define SYNC2 0xCC

// struct __attribute__((packed)) GpsPosition {
//   uint8_t  packetId;
//   float    latitude;
//   float    longitude;
//   uint16_t speed_dkmph;
//   int16_t  altitude_m;
//   uint16_t course_ddeg;
// };

// struct __attribute__((packed)) TimeRadData {
//   uint8_t  packetId;
//   uint8_t  year_off;
//   uint8_t  month;
//   uint8_t  day;
//   uint8_t  hour;
//   uint8_t  minute;
//   uint8_t  second;
//   uint8_t  flags;
//   uint32_t cpm;
// };

// struct __attribute__((packed)) GasData {
//   uint8_t  packetId;
//   int16_t  temp_c_x100;
//   uint16_t press_hpa_x10;
//   uint16_t humid_x100;
//   uint8_t  pollution_pct;
//   uint16_t gas_res_kohm;
// };

// struct WebTelemetry {
//   float lat = 0.0;
//   float lng = 0.0;
//   int16_t alt = 0;
//   float speed = 0.0;
//   uint32_t cpm = 0;
//   float uSv = 0.0;
//   float temp = 0.0;
//   float press = 0.0;
//   float hum = 0.0;
//   uint8_t pol = 0;
//   uint16_t gas = 0;
// } webData;

// uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
//   uint16_t crc = 0xFFFF;
//   for (size_t i = 0; i < len; i++) {
//     crc ^= (uint16_t)data[i] << 8;
//     for (uint8_t b = 0; b < 8; b++) {
//       if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
//       else              crc <<= 1;
//     }
//   }
//   return crc;
// }

// size_t payloadSize(uint8_t id) {
//   switch (id) {
//     case 1: return sizeof(GpsPosition);
//     case 2: return sizeof(TimeRadData);
//     case 3: return sizeof(GasData);
//     default: return 0;
//   }
// }

// enum RxState { S_SYNC1, S_SYNC2, S_ID, S_PAYLOAD, S_CRC1, S_CRC2 };
// RxState rxState = S_SYNC1;
// uint8_t rxBuf[64];
// size_t rxLen = 0, rxExpected = 0;
// uint16_t rxCrc = 0;
// unsigned long rxLastByteMs = 0;
// unsigned long lastGoodRxMs = 0;
// unsigned long rxGood = 0, rxBad = 0;

// void resetToSync(uint8_t b) {
//   if (b == SYNC1) rxState = S_SYNC2;
//   else            rxState = S_SYNC1;
// }

// void processLoraByte(uint8_t b) {
//   rxLastByteMs = millis();
//   switch (rxState) {
//     case S_SYNC1: if (b == SYNC1) rxState = S_SYNC2; break;
//     case S_SYNC2:
//       if (b == SYNC2) rxState = S_ID;
//       else if (b == SYNC1) rxState = S_SYNC2;
//       else rxState = S_SYNC1;
//       break;
//     case S_ID:
//       rxExpected = payloadSize(b);
//       if (rxExpected > 0 && rxExpected <= sizeof(rxBuf)) {
//         rxBuf[0] = b; rxLen = 1;
//         rxState = (rxExpected > 1) ? S_PAYLOAD : S_CRC1;
//       } else resetToSync(b);
//       break;
//     case S_PAYLOAD:
//       rxBuf[rxLen++] = b;
//       if (rxLen >= rxExpected) rxState = S_CRC1;
//       break;
//     case S_CRC1: rxCrc = ((uint16_t)b) << 8; rxState = S_CRC2; break;
//     case S_CRC2:
//       rxCrc |= b;
//       if (crc16_ccitt(rxBuf, rxLen) == rxCrc) {
//         rxGood++; 
//         lastGoodRxMs = millis();
//         digitalWrite(LED_BUILTIN_PIN, HIGH);
//         uint8_t id = rxBuf[0];
//         if (xSemaphoreTake(telemetryMutex, portMAX_DELAY) == pdTRUE) {
//           if (id == 1 && rxLen == sizeof(GpsPosition)) {
//             GpsPosition tempGps;
//             memcpy(&tempGps, rxBuf, rxLen);
//             webData.lat = tempGps.latitude;
//             webData.lng = tempGps.longitude;
//             webData.alt = tempGps.altitude_m;
//             webData.speed = tempGps.speed_dkmph / 10.0f;
//           } else if (id == 2 && rxLen == sizeof(TimeRadData)) {
//             TimeRadData tempRad;
//             memcpy(&tempRad, rxBuf, rxLen);
//             webData.cpm = tempRad.cpm;
//             webData.uSv = tempRad.cpm / 151.0f;
//           } else if (id == 3 && rxLen == sizeof(GasData)) {
//             GasData tempGas;
//             memcpy(&tempGas, rxBuf, rxLen);
//             webData.temp = tempGas.temp_c_x100 / 100.0f;
//             webData.press = tempGas.press_hpa_x10 / 10.0f;
//             webData.hum = tempGas.humid_x100 / 100.0f;
//             webData.pol = tempGas.pollution_pct;
//             webData.gas = tempGas.gas_res_kohm;
//           }
//           xSemaphoreGive(telemetryMutex);
//         }
//         rxState = S_SYNC1;
//       } else { rxBad++; resetToSync(b); }
//       break;
//   }
// }

// // ============================================================
// //  Task 1: Joystick TX (Core 1 - محمي من مقاطعات WiFi)
// // ============================================================
// void TaskJoystickCode(void * pvParameters) {
//   for(;;) {
//     unsigned long now = millis();

//     if (now - lastReadTime >= 1) {
//       lastReadTime = now;
//       smoothThrottle = (SMOOTH_FACTOR * analogRead(JOY1_Y_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothThrottle);
//       smoothYaw      = (SMOOTH_FACTOR * analogRead(JOY1_X_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothYaw);
//       smoothPitch    = (SMOOTH_FACTOR * analogRead(JOY2_Y_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothPitch);
//       smoothRoll     = (SMOOTH_FACTOR * analogRead(JOY2_X_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothRoll);
//     }

//     if (now - lastSendTime >= 10) {
//       lastSendTime = now;
//       txData.throttle = calibrateJoystick(smoothThrottle, 445, 1835, 3240);
//       txData.yaw      = calibrateJoystick(smoothYaw,      250, 1914, 3367);
//       txData.pitch    = calibrateJoystick(smoothPitch,    440, 1695, 3380);
//       txData.roll     = calibrateJoystick(smoothRoll,     350, 1750, 3210);
//       txData.checksum = calculateChecksum(txData);

//       bool auxReady = (digitalRead(AUX_PIN) == HIGH);
//       if (auxReady) {
//         auxLowSince = 0;
//       } else {
//         if (auxLowSince == 0) auxLowSince = now;
//         if (now - auxLowSince > 20) auxReady = true;
//       }

//       if (auxReady) {
//         portENTER_CRITICAL(&joyTxMux);
//         joystickSerial.write((uint8_t*)&txData, sizeof(txData));
//         portEXIT_CRITICAL(&joyTxMux);
//       }

//       if (now - lastPrintTime >= 150) {
//         lastPrintTime = now;
//         if (xSemaphoreTake(serialMutex, 0) == pdTRUE) {
//           Serial.printf("T:%d R:%d P:%d Y:%d | CRC:0x%02X\n",
//                         txData.throttle, txData.roll, txData.pitch, txData.yaw, txData.checksum);
//           xSemaphoreGive(serialMutex);
//         }
//       }
//     }
//     vTaskDelay(1 / portTICK_PERIOD_MS);
//   }
// }

// // ============================================================
// //  Task 2: Telemetry RX (Core 0)
// // ============================================================
// void TaskTelemetryCode(void * pvParameters) {
//   unsigned long lastStat = 0;
//   for(;;) {
//     if (rxState != S_SYNC1 && (millis() - rxLastByteMs) > 500) rxState = S_SYNC1;
//     while (telemetrySerial.available()) {
//       processLoraByte(telemetrySerial.read());
//     }
//     if (rxGood > 0 && (millis() - lastGoodRxMs) > 500) {
//       digitalWrite(LED_BUILTIN_PIN, LOW);
//     }
//     if (millis() - lastStat > 5000) {
//       lastStat = millis();
//       if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//         Serial.printf("[STAT] good=%lu bad=%lu\n", rxGood, rxBad);
//         xSemaphoreGive(serialMutex);
//       }
//     }
//     vTaskDelay(5 / portTICK_PERIOD_MS);
//   }
// }

// // ============================================================
// //  Task 3: WebSocket TX (Core 0)
// // ============================================================
// void TaskWebSocketCode(void * pvParameters) {
//   if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
// Serial.print("Connecting to WiFi...");
// xSemaphoreGive(serialMutex);
// }
// WiFi.setSleep(false);
// esp_wifi_set_ps(WIFI_PS_NONE);
// WiFi.begin(ssid, password);
// while (WiFi.status() != WL_CONNECTED) {
// vTaskDelay(500 / portTICK_PERIOD_MS);
// if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
// Serial.print(".");
// xSemaphoreGive(serialMutex);
// }
// }
// if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
// Serial.println("\nWiFi Connected!");
// Serial.print("Controller IP: ");
// Serial.println(WiFi.localIP());
// Serial.printf("Connecting to WebSocket Server at ws://%s:%d\n", ws_server_ip, ws_server_port);
// xSemaphoreGive(serialMutex);
// }
// // ⚡ الاتصال بالمكتبة الجديدة
// bool connected = webSocket.connect(ws_server_ip, ws_server_port, "/");
// if (connected) {
// if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
// Serial.println("✅ WebSocket Connected to PC Server!");
// xSemaphoreGive(serialMutex);
// }
// } else {
// if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
// Serial.println("❌ WebSocket Connection Failed!");
// xSemaphoreGive(serialMutex);
// }
// }
// unsigned long lastWsSend = 0;
// for(;;) {
// webSocket.poll(); // ⚡ دالة الـ Loop بالمكتبة الجديدة
// // إرسال البيانات كل ثانية
// if (webSocket.available() && (millis() - lastWsSend >= 1000)) {
// lastWsSend = millis();
// StaticJsonDocument<256> doc;
// if (xSemaphoreTake(telemetryMutex, portMAX_DELAY) == pdTRUE) {
// doc["lat"] = webData.lat;
// doc["lng"] = webData.lng;
// doc["alt"] = webData.alt;
// doc["spd"] = webData.speed;
// doc["cpm"] = webData.cpm;
// doc["usv"] = webData.uSv;
// doc["temp"] = webData.temp;
// doc["pres"] = webData.press;
// doc["hum"] = webData.hum;
// doc["pol"] = webData.pol;
// doc["gas"] = webData.gas;
// xSemaphoreGive(telemetryMutex);
// }
// String jsonString;
// serializeJson(doc, jsonString);
// webSocket.send(jsonString); // ⚡ دالة الإرسال بالمكتبة الجديدة
// if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
// Serial.print("Sent: ");
// Serial.println(jsonString);
// xSemaphoreGive(serialMutex);
// }
// }
// vTaskDelay(10 / portTICK_PERIOD_MS);
// }
// }
// // ============================================================
// //  Setup
// // ============================================================
// void setup() {
// Serial.begin(115200);
// delay(100);
// serialMutex = xSemaphoreCreateMutex();
// telemetryMutex = xSemaphoreCreateMutex();
// pinMode(LED_BUILTIN_PIN, OUTPUT);
// digitalWrite(LED_BUILTIN_PIN, LOW);
// pinMode(JOY1_Y_PIN, INPUT);
// pinMode(JOY1_X_PIN, INPUT);
// pinMode(JOY2_Y_PIN, INPUT);
// pinMode(JOY2_X_PIN, INPUT);
// pinMode(AUX_PIN, INPUT_PULLUP);
// analogReadResolution(12);
// analogSetAttenuation(ADC_11db);
// joystickSerial.begin(115200, SERIAL_8N1, JOY_RX_PIN, JOY_TX_PIN);
// telemetrySerial.begin(115200, SERIAL_8N1, TEL_RX_PIN, TEL_TX_PIN);
// Serial.println("Controller Ready: FreeRTOS + WiFi + ArduinoWebSockets");
// xTaskCreatePinnedToCore(TaskJoystickCode,  "JoystickTask",  10000, NULL, 5, NULL, 1);
// xTaskCreatePinnedToCore(TaskTelemetryCode, "TelemetryTask", 10000, NULL, 2, NULL, 0);
// xTaskCreatePinnedToCore(TaskWebSocketCode, "WebSocketTask", 10000, NULL, 1, NULL, 0);
// }
// void loop() {
// vTaskDelete(NULL);
// }






























































#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoWebsockets.h>
#include <ArduinoJson.h>
#include <esp_wifi.h>
#include <mutex>

using namespace websockets;

// ============================================================
//  ⚙️ إعدادات الواي فاي والسيرفر
// ============================================================
const char* ssid = "Roj";
const char* password = "RMN12345";
const char* ws_server_ip = "192.168.1.103";
const uint16_t ws_server_port = 8080;

WebsocketsClient webSocket;

// ============================================================
//  Pin Definitions (Controller Side)
// ============================================================
#define LED_BUILTIN_PIN 2
#define JOY_TX_PIN     17
#define JOY_RX_PIN     16
#define AUX_PIN        23

const int JOY1_Y_PIN = 32;
const int JOY1_X_PIN = 33;
const int JOY2_Y_PIN = 34;
const int JOY2_X_PIN = 35;

#define TEL_RX_PIN     14
#define TEL_TX_PIN     12

// ============================================================
//  UART Instances
// ============================================================
HardwareSerial joystickSerial(1);  
HardwareSerial telemetrySerial(2); 

SemaphoreHandle_t serialMutex;
SemaphoreHandle_t telemetryMutex;
portMUX_TYPE joyTxMux = portMUX_INITIALIZER_UNLOCKED;

// ============================================================
//  Structs (Joystick)
// ============================================================
struct __attribute__((packed)) ControlData {
  uint8_t header1 = 0xAA;
  uint8_t header2 = 0x55;
  int16_t throttle;
  int16_t roll;
  int16_t pitch;
  int16_t yaw;
  uint8_t checksum;
};

ControlData txData;
unsigned long lastReadTime  = 0;
unsigned long lastSendTime  = 0;
unsigned long lastPrintTime = 0;
unsigned long auxLowSince   = 0;

float smoothThrottle = 1835;
float smoothYaw      = 1914;
float smoothPitch    = 1695;
float smoothRoll     = 1750;
const float SMOOTH_FACTOR = 0.20f;

int16_t calibrateJoystick(float rawValue, int minVal, int centerVal, int maxVal) {
  int deadband = 30;
  if (abs(rawValue - centerVal) <= deadband) return 1500;
  if (rawValue > centerVal) {
    if (rawValue > maxVal) rawValue = maxVal;
    return 1500 + (int16_t)((rawValue - (centerVal + deadband)) * 500.0 / (maxVal - (centerVal + deadband)));
  }
  if (rawValue < centerVal) {
    if (rawValue < minVal) rawValue = minVal;
    return 1500 - (int16_t)(((centerVal - deadband) - rawValue) * 500.0 / ((centerVal - deadband) - minVal));
  }
  return 1500;
}

uint8_t calculateChecksum(ControlData &data) {
  uint8_t *ptr = (uint8_t*)&data;
  uint8_t crc = 0xFF;
  for (size_t i = 2; i < sizeof(ControlData) - 1; i++) {
    crc ^= ptr[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
    }
  }
  return crc;
}

// ============================================================
//  Structs (Telemetry)
// ============================================================
#define SYNC1 0xBB
#define SYNC2 0xCC

struct __attribute__((packed)) GpsPosition {
  uint8_t  packetId;
  float    latitude;
  float    longitude;
  uint16_t speed_dkmph;
  int16_t  altitude_m;
  uint16_t course_ddeg;
};

struct __attribute__((packed)) TimeRadData {
  uint8_t  packetId;
  uint8_t  year_off;
  uint8_t  month;
  uint8_t  day;
  uint8_t  hour;
  uint8_t  minute;
  uint8_t  second;
  uint8_t  flags;
  uint32_t cpm;
};

struct __attribute__((packed)) GasData {
  uint8_t  packetId;
  int16_t  temp_c_x100;
  uint16_t press_hpa_x10;
  uint16_t humid_x100;
  uint8_t  pollution_pct;
  uint16_t gas_res_kohm;
};

struct WebTelemetry {
  float lat = 0.0;
  float lng = 0.0;
  int16_t alt = 0;
  float speed = 0.0;
  uint32_t cpm = 0;
  float uSv = 0.0;
  float temp = 0.0;
  float press = 0.0;
  float hum = 0.0;
  uint8_t pol = 0;
  uint16_t gas = 0;
} webData;

uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
      else              crc <<= 1;
    }
  }
  return crc;
}

size_t payloadSize(uint8_t id) {
  switch (id) {
    case 1: return sizeof(GpsPosition);
    case 2: return sizeof(TimeRadData);
    case 3: return sizeof(GasData);
    default: return 0;
  }
}

enum RxState { S_SYNC1, S_SYNC2, S_ID, S_PAYLOAD, S_CRC1, S_CRC2 };
RxState rxState = S_SYNC1;
uint8_t rxBuf[64];
size_t rxLen = 0, rxExpected = 0;
uint16_t rxCrc = 0;
unsigned long rxLastByteMs = 0;
unsigned long lastGoodRxMs = 0;
unsigned long rxGood = 0, rxBad = 0;

void resetToSync(uint8_t b) {
  if (b == SYNC1) rxState = S_SYNC2;
  else            rxState = S_SYNC1;
}

void processLoraByte(uint8_t b) {
  rxLastByteMs = millis();
  switch (rxState) {
    case S_SYNC1: if (b == SYNC1) rxState = S_SYNC2; break;
    case S_SYNC2:
      if (b == SYNC2) rxState = S_ID;
      else if (b == SYNC1) rxState = S_SYNC2;
      else rxState = S_SYNC1;
      break;
    case S_ID:
      rxExpected = payloadSize(b);
      if (rxExpected > 0 && rxExpected <= sizeof(rxBuf)) {
        rxBuf[0] = b; rxLen = 1;
        rxState = (rxExpected > 1) ? S_PAYLOAD : S_CRC1;
      } else resetToSync(b);
      break;
    case S_PAYLOAD:
      rxBuf[rxLen++] = b;
      if (rxLen >= rxExpected) rxState = S_CRC1;
      break;
    case S_CRC1: rxCrc = ((uint16_t)b) << 8; rxState = S_CRC2; break;
    case S_CRC2:
      rxCrc |= b;
      if (crc16_ccitt(rxBuf, rxLen) == rxCrc) {
        rxGood++; 
        lastGoodRxMs = millis();
        digitalWrite(LED_BUILTIN_PIN, HIGH);
        uint8_t id = rxBuf[0];
        if (xSemaphoreTake(telemetryMutex, portMAX_DELAY) == pdTRUE) {
          if (id == 1 && rxLen == sizeof(GpsPosition)) {
            GpsPosition tempGps;
            memcpy(&tempGps, rxBuf, rxLen);
            webData.lat = tempGps.latitude;
            webData.lng = tempGps.longitude;
            webData.alt = tempGps.altitude_m;
            webData.speed = tempGps.speed_dkmph / 10.0f;
            
            // ⚡ طباعة للتأكد من وصول الـ GPS
            if (xSemaphoreTake(serialMutex, 0) == pdTRUE) {
              Serial.printf("[POS] lat=%.6f, lng=%.6f, alt=%d\n", webData.lat, webData.lng, webData.alt);
              xSemaphoreGive(serialMutex);
            }
            
          } else if (id == 2 && rxLen == sizeof(TimeRadData)) {
            TimeRadData tempRad;
            memcpy(&tempRad, rxBuf, rxLen);
            webData.cpm = tempRad.cpm;
            webData.uSv = tempRad.cpm / 151.0f;
          } else if (id == 3 && rxLen == sizeof(GasData)) {
            GasData tempGas;
            memcpy(&tempGas, rxBuf, rxLen);
            webData.temp = tempGas.temp_c_x100 / 100.0f;
            webData.press = tempGas.press_hpa_x10 / 10.0f;
            webData.hum = tempGas.humid_x100 / 100.0f;
            webData.pol = tempGas.pollution_pct;
            webData.gas = tempGas.gas_res_kohm;
          }
          xSemaphoreGive(telemetryMutex);
        }
        rxState = S_SYNC1;
      } else { rxBad++; resetToSync(b); }
      break;
  }
}

// ============================================================
//  Task 1: Joystick TX (Core 1)
// ============================================================
void TaskJoystickCode(void * pvParameters) {
  for(;;) {
    unsigned long now = millis();

    if (now - lastReadTime >= 1) {
      lastReadTime = now;
      smoothThrottle = (SMOOTH_FACTOR * analogRead(JOY1_Y_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothThrottle);
      smoothYaw      = (SMOOTH_FACTOR * analogRead(JOY1_X_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothYaw);
      smoothPitch    = (SMOOTH_FACTOR * analogRead(JOY2_Y_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothPitch);
      smoothRoll     = (SMOOTH_FACTOR * analogRead(JOY2_X_PIN)) + ((1.0f - SMOOTH_FACTOR) * smoothRoll);
    }

    if (now - lastSendTime >= 10) {
      lastSendTime = now;
      txData.throttle = calibrateJoystick(smoothThrottle, 445, 1835, 3240);
      txData.yaw      = calibrateJoystick(smoothYaw,      250, 1914, 3367);
      txData.pitch    = calibrateJoystick(smoothPitch,    440, 1695, 3380);
      txData.roll     = calibrateJoystick(smoothRoll,     350, 1750, 3210);
      txData.checksum = calculateChecksum(txData);

      bool auxReady = (digitalRead(AUX_PIN) == HIGH);
      if (auxReady) {
        auxLowSince = 0;
      } else {
        if (auxLowSince == 0) auxLowSince = now;
        if (now - auxLowSince > 20) auxReady = true;
      }

      if (auxReady) {
        portENTER_CRITICAL(&joyTxMux);
        joystickSerial.write((uint8_t*)&txData, sizeof(txData));
        portEXIT_CRITICAL(&joyTxMux);
      }

      if (now - lastPrintTime >= 150) {
        lastPrintTime = now;
        if (xSemaphoreTake(serialMutex, 0) == pdTRUE) {
          Serial.printf("T:%d R:%d P:%d Y:%d | CRC:0x%02X\n",
                        txData.throttle, txData.roll, txData.pitch, txData.yaw, txData.checksum);
          xSemaphoreGive(serialMutex);
        }
      }
    }
    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
}

// ============================================================
//  Task 2: Telemetry RX (Core 0)
// ============================================================
void TaskTelemetryCode(void * pvParameters) {
  unsigned long lastStat = 0;
  for(;;) {
    if (rxState != S_SYNC1 && (millis() - rxLastByteMs) > 500) rxState = S_SYNC1;
    while (telemetrySerial.available()) {
      processLoraByte(telemetrySerial.read());
    }
    if (rxGood > 0 && (millis() - lastGoodRxMs) > 500) {
      digitalWrite(LED_BUILTIN_PIN, LOW);
    }
    if (millis() - lastStat > 5000) {
      lastStat = millis();
      if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
        Serial.printf("[STAT] good=%lu bad=%lu\n", rxGood, rxBad);
        xSemaphoreGive(serialMutex);
      }
    }
    vTaskDelay(5 / portTICK_PERIOD_MS);
  }
}

// ============================================================
//  Task 3: WebSocket TX (Core 0) - معدل
// ============================================================
void TaskWebSocketCode(void * pvParameters) {
  if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
    Serial.print("Connecting to WiFi...");
    xSemaphoreGive(serialMutex);
  }
  
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.begin(ssid, password);
  
  while (WiFi.status() != WL_CONNECTED) {
    vTaskDelay(500 / portTICK_PERIOD_MS);
    if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
      Serial.print(".");
      xSemaphoreGive(serialMutex);
    }
  }
  
  if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
    Serial.println("\nWiFi Connected!");
    Serial.print("Controller IP: ");
    Serial.println(WiFi.localIP());
    Serial.printf("Connecting to WebSocket Server at ws://%s:%d\n", ws_server_ip, ws_server_port);
    xSemaphoreGive(serialMutex);
  }

  bool connected = webSocket.connect(ws_server_ip, ws_server_port, "/");
  if (connected) {
    if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
      Serial.println("✅ WebSocket Connected to PC Server!");
      xSemaphoreGive(serialMutex);
    }
  } else {
    if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
      Serial.println("❌ WebSocket Connection Failed!");
      xSemaphoreGive(serialMutex);
    }
  }

  unsigned long lastWsSend = 0;

  for(;;) {
    webSocket.poll();

    // ⚡ إرسال البيانات كل ثانية
    if (millis() - lastWsSend >= 1000) {
      lastWsSend = millis();
      
      StaticJsonDocument<256> doc;
      if (xSemaphoreTake(telemetryMutex, portMAX_DELAY) == pdTRUE) {
        doc["lat"] = webData.lat;
        doc["lng"] = webData.lng;
        doc["alt"] = webData.alt;
        doc["spd"] = webData.speed;
        doc["cpm"] = webData.cpm;
        doc["usv"] = webData.uSv;
        doc["temp"] = webData.temp;
        doc["pres"] = webData.press;
        doc["hum"] = webData.hum;
        doc["pol"] = webData.pol;
        doc["gas"] = webData.gas;
        xSemaphoreGive(telemetryMutex);
      }
      
      char jsonBuffer[256];
      serializeJson(doc, jsonBuffer, sizeof(jsonBuffer));
      
      // ⚡ محاولة الإرسال
      bool sent = webSocket.send(jsonBuffer); 
      
      if (sent) {
        if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
          Serial.print("Sent: ");
          Serial.println(jsonBuffer);
          xSemaphoreGive(serialMutex);
        }
      } else {
        // ⚡ إذا فشل الإرسال، نحاول إعادة الاتصال
        if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
          Serial.println("❌ WebSocket Send Failed! Reconnecting...");
          xSemaphoreGive(serialMutex);
        }
        webSocket.connect(ws_server_ip, ws_server_port, "/");
      }
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

// ============================================================
//  Setup
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(100);

  serialMutex = xSemaphoreCreateMutex();
  telemetryMutex = xSemaphoreCreateMutex();

  pinMode(LED_BUILTIN_PIN, OUTPUT);
  digitalWrite(LED_BUILTIN_PIN, LOW);
  pinMode(JOY1_Y_PIN, INPUT);
  pinMode(JOY1_X_PIN, INPUT);
  pinMode(JOY2_Y_PIN, INPUT);
  pinMode(JOY2_X_PIN, INPUT);
  pinMode(AUX_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  joystickSerial.begin(115200, SERIAL_8N1, JOY_RX_PIN, JOY_TX_PIN);
  telemetrySerial.begin(115200, SERIAL_8N1, TEL_RX_PIN, TEL_TX_PIN);

  Serial.println("Controller Ready: FreeRTOS + WiFi + ArduinoWebSockets");

  xTaskCreatePinnedToCore(TaskJoystickCode,  "JoystickTask",  10000, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(TaskTelemetryCode, "TelemetryTask", 10000, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(TaskWebSocketCode, "WebSocketTask", 15000, NULL, 1, NULL, 0);
}

void loop() {
  vTaskDelete(NULL);
}