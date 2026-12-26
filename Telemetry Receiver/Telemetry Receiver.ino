




// #include <Arduino.h>

// int LED = 2;

// // ─── نفس بنية الإرسال والاستقبال (11 بايت) ───
// struct __attribute__((packed)) ControlData {
//   uint8_t header1;   // 0xAA
//   uint8_t header2;   // 0x55
//   int16_t throttle;
//   int16_t roll;
//   int16_t pitch;
//   int16_t yaw;
//   uint8_t checksum;  // CRC8
// };
// static_assert(sizeof(ControlData) == 11, "Frame must be 11 bytes");

// ControlData rxData;
// uint32_t validPackets = 0, crcErrors = 0, headerErrors = 0, rangeErrors = 0;
// unsigned long lastValidRxTime = 0, lastPrintTime = 0;

// uint8_t calculateChecksum(const ControlData &data) {
//   const uint8_t *ptr = (const uint8_t*)&data;
//   uint8_t crc = 0xFF;
//   for (size_t i = 2; i < sizeof(ControlData) - 1; i++) {
//     crc ^= ptr[i];
//     for (int b = 0; b < 8; b++) {
//       crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
//     }
//   }
//   return crc;
// }

// // ─── إعدادات UART إلى Flight Controller ───
// #define FC_TX_PIN 32   // GPIO 32 = TX
// #define FC_RX_PIN 35   // GPIO 35 = RX (اختياري)
// HardwareSerial fcSerial(1);

// void setup() {
//   Serial.begin(115200);
//   Serial2.begin(115200, SERIAL_8N1, 16, 17); // LoRa
//   Serial2.setTimeout(2);
//   fcSerial.begin(115200, SERIAL_8N1, FC_RX_PIN, FC_TX_PIN); // FC
//   pinMode(LED, OUTPUT);
//   digitalWrite(LED, LOW);
//   Serial.println("RX + FC Forwarder (11-byte CRC8 frame) Ready");
// }

// static uint8_t frame[sizeof(ControlData)];
// static size_t framePos = 0;

// void loop() {
//   while (Serial2.available()) {
//     uint8_t b = Serial2.read();

//     if (framePos == 0 && b != 0xAA) { headerErrors++; continue; }
//     frame[framePos++] = b;

//     if (framePos == 2 && frame[1] != 0x55) {
//       headerErrors++;
//       if (b == 0xAA) { frame[0] = b; framePos = 1; }
//       else { framePos = 0; }
//       continue;
//     }

//     if (framePos < sizeof(ControlData)) continue;

//     memcpy(&rxData, frame, sizeof(ControlData));
//     framePos = 0;

//     if (rxData.checksum != calculateChecksum(rxData)) { crcErrors++; continue; }

//     if (rxData.throttle < 950 || rxData.throttle > 2050 ||
//         rxData.roll     < 950 || rxData.roll     > 2050 ||
//         rxData.pitch    < 950 || rxData.pitch    > 2050 ||
//         rxData.yaw      < 950 || rxData.yaw      > 2050) { rangeErrors++; continue; }

//     lastValidRxTime = millis();
//     validPackets++;
//     digitalWrite(LED, HIGH);

//     // ─── إرسال الإطار الكامل 11 بايت إلى FC ───
//     // نعيد بناء الإطار مع CRC محسوب مسبقاً (نفس بنية LoRa)
//     ControlData txFrame;
//     txFrame.header1  = 0xAA;
//     txFrame.header2  = 0x55;
//     txFrame.throttle = rxData.throttle;
//     txFrame.roll     = rxData.roll;
//     txFrame.pitch    = rxData.pitch;
//     txFrame.yaw      = rxData.yaw;
//     txFrame.checksum = calculateChecksum(txFrame);

//     fcSerial.write((uint8_t*)&txFrame, sizeof(txFrame));

//     if (millis() - lastPrintTime >= 200) {
//       lastPrintTime = millis();
//       Serial.printf("OK#%lu → FC: T:%d R:%d P:%d Y:%d | Err H/C/R:%lu/%lu/%lu\n",
//                     (unsigned long)validPackets,
//                     txFrame.throttle, txFrame.roll, txFrame.pitch, txFrame.yaw,
//                     (unsigned long)headerErrors, (unsigned long)crcErrors,
//                     (unsigned long)rangeErrors);
//     }
//   }

//   if (validPackets > 0 && millis() - lastValidRxTime > 500) {
//     digitalWrite(LED, LOW);
//   }
// }

























// #include <TinyGPS++.h>
// #include <Wire.h>
// #include <Adafruit_Sensor.h>
// #include <Adafruit_BME680.h>

// #define LED_PIN        2
// #define GM_PIN         4

// #define GPS_RX_PIN     25
// #define GPS_TX_PIN     26
// #define GPS_BAUD       9600

// #define I2C_SDA        21
// #define I2C_SCL        22

// #define LORA2_RX_PIN   27
// #define LORA2_TX_PIN   13
// #define LORA2_AUX_PIN  14
// #define LORA2_BAUD     115200   // <-- تم التعديل ليتطابق مع E32
// #define USE_AUX_CHECK  1

// #define SYNC1 0xBB
// #define SYNC2 0xCC

// // ============================================================
// //  CRC16-CCITT
// // ============================================================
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

// // ============================================================
// //  Objects
// // ============================================================
// TinyGPSPlus gps;
// Adafruit_BME680 bme;

// volatile unsigned long counts = 0;
// unsigned long cpm = 0;
// unsigned long previousMillisGM = 0;
// double uSv = 0;

// // ============================================================
// //  Structs — 3 حزم متوازنة (15 / 12 / 10 بايت)
// // ============================================================
// struct __attribute__((packed)) GpsPosition {
//   uint8_t  packetId = 1;
//   float    latitude;
//   float    longitude;
//   uint16_t speed_dkmph;   
//   int16_t  altitude_m;    
//   uint16_t course_ddeg;   
// };

// struct __attribute__((packed)) TimeRadData {
//   uint8_t  packetId = 2;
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
//   uint8_t  packetId = 3;
//   int16_t  temp_c_x100;   
//   uint16_t press_hpa_x10; 
//   uint16_t humid_x100;    
//   uint8_t  pollution_pct; 
//   uint16_t gas_res_kohm;  
// };

// GpsPosition gpsPos;
// TimeRadData timeRad;
// GasData     gasData;

// unsigned long lastSend = 0;
// uint8_t sendStep = 0;

// void IRAM_ATTR tube_impulse() { counts++; }

// int16_t clampI16(double v, double lo, double hi) {
//   if (v < lo) v = lo; if (v > hi) v = hi; return (int16_t)v;
// }
// uint16_t clampU16(double v, double lo, double hi) {
//   if (v < lo) v = lo; if (v > hi) v = hi; return (uint16_t)v;
// }
// uint8_t clampU8(double v, double lo, double hi) {
//   if (v < lo) v = lo; if (v > hi) v = hi; return (uint8_t)v;
// }

// void loraSend(const uint8_t* data, size_t len) {
//   if (len == 0 || len > 60) return;
// #if USE_AUX_CHECK
//   unsigned long t0 = millis();
//   while (digitalRead(LORA2_AUX_PIN) == LOW && (millis() - t0) < 1000) delay(1);
// #endif
//   uint16_t crc = crc16_ccitt(data, len);
//   uint8_t buf[64];
//   buf[0] = SYNC1; buf[1] = SYNC2;
//   memcpy(&buf[2], data, len);
//   buf[2 + len] = (uint8_t)(crc >> 8);
//   buf[3 + len] = (uint8_t)(crc & 0xFF);
//   Serial2.write(buf, len + 4);
// }

// void setup() {
//   Serial.begin(115200);
//   delay(100);

//   Wire.begin(I2C_SDA, I2C_SCL);
//   pinMode(GM_PIN, INPUT);
//   attachInterrupt(digitalPinToInterrupt(GM_PIN), tube_impulse, RISING);

//   pinMode(LED_PIN, OUTPUT);
//   digitalWrite(LED_PIN, LOW);

//   Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

// #if USE_AUX_CHECK
//   pinMode(LORA2_AUX_PIN, INPUT);
// #endif
//   Serial2.begin(LORA2_BAUD, SERIAL_8N1, LORA2_RX_PIN, LORA2_TX_PIN);
//   delay(100);

//   if (!bme.begin(0x77)) { if (!bme.begin(0x76)) Serial.println(F("BME680 not found!")); }
//   bme.setTemperatureOversampling(BME680_OS_8X);
//   bme.setHumidityOversampling(BME680_OS_2X);
//   bme.setPressureOversampling(BME680_OS_4X);
//   bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
//   bme.setGasHeater(320, 150);

//   Serial.println("Transmitter Ready — E32 @ 115200");
// }

// void loop() {
//   while (Serial1.available() > 0) gps.encode(Serial1.read());

//   if (millis() - previousMillisGM >= 15000) {
//     previousMillisGM = millis();
//     noInterrupts();
//     unsigned long c = counts; counts = 0;
//     interrupts();
//     cpm = c * 4;
//     uSv = ((float)cpm / 151.0);
//   }

//   if (millis() - lastSend >= 330) {
//     lastSend = millis();
//     sendStep++;

//     if (sendStep == 1) {
//       gpsPos.latitude    = gps.location.lat();
//       gpsPos.longitude   = gps.location.lng();
//       gpsPos.speed_dkmph = clampU16(gps.speed.kmph() * 10.0, 0, 6553.5);
//       gpsPos.altitude_m  = clampI16(gps.altitude.meters(), -32768, 32767);
//       gpsPos.course_ddeg = clampU16(gps.course.deg() * 10.0, 0, 3600);
//       loraSend((uint8_t*)&gpsPos, sizeof(gpsPos));
//       digitalWrite(LED_PIN, !digitalRead(LED_PIN));
//     } 
//     else if (sendStep == 2) {
//       uint16_t y = gps.date.year();
//       timeRad.year_off = (y >= 2000 && y <= 2255) ? (uint8_t)(y - 2000) : 0;
//       timeRad.month    = gps.date.month();
//       timeRad.day      = gps.date.day();
//       timeRad.hour     = gps.time.hour();
//       timeRad.minute   = gps.time.minute();
//       timeRad.second   = gps.time.second();
//       timeRad.flags    = gps.location.isValid() ? 0x01 : 0x00;
//       timeRad.cpm      = cpm;
//       loraSend((uint8_t*)&timeRad, sizeof(timeRad));
//     } 
//     else {
//       if (bme.performReading()) {
//         float gasResK = bme.gas_resistance / 1000.0f;
//         float pollutionLevel = 0;
//         if (gasResK < 50.0f) {
//           pollutionLevel = (1.0f - (gasResK / 50.0f)) * 100.0f;
//           if (pollutionLevel > 100.0f) pollutionLevel = 100.0f;
//           if (pollutionLevel < 0.0f)   pollutionLevel = 0.0f;
//         }
//         gasData.temp_c_x100   = clampI16(bme.temperature * 100.0,  -32768, 32767);
//         gasData.press_hpa_x10 = clampU16((bme.pressure / 100.0) * 10.0, 0, 65535);
//         gasData.humid_x100    = clampU16(bme.humidity * 100.0, 0, 65535);
//         gasData.pollution_pct = clampU8(pollutionLevel, 0, 100);
//         gasData.gas_res_kohm  = clampU16(gasResK, 0, 65535);
//       }
//       loraSend((uint8_t*)&gasData, sizeof(gasData));
//       sendStep = 0;
//     }
//   }
// }






// #include <Arduino.h>
// #include <TinyGPS++.h>
// #include <Wire.h>
// #include <Adafruit_Sensor.h>
// #include <Adafruit_BME680.h>
// #include <ESP32_SerialRMT.h>
// #include <SoftwareSerial.h>

// // ============================================================
// //  Pin Definitions
// // ============================================================
// #define LED_PIN        2
// #define GM_PIN         4

// #define FC_TX_PIN      32
// #define FC_RX_PIN      35

// #define JOY_RX_PIN     16
// #define JOY_TX_PIN     17

// #define SENSOR_RX_PIN  27
// #define SENSOR_TX_PIN  13

// #define GPS_RX_PIN     25
// #define GPS_TX_PIN     26

// #define I2C_SDA        21
// #define I2C_SCL        22

// // ============================================================
// //  UART Instances
// // ============================================================
// HardwareSerial fcSerial(1);       // Flight Controller
// HardwareSerial sensorSerial(2);   // Sensors E32 (LoRa)
// SerialRMT joystickSerial;         // Joystick E32 (RMT UART)
// SoftwareSerial gpsSerial;         // GPS (EspSoftwareSerial)

// // ============================================================
// //  Objects & Variables (Sensors)
// // ============================================================
// TinyGPSPlus gps;
// Adafruit_BME680 bme;

// // ⚡ إعدادات الحساس الجديدة (FreeRTOS Safe)
// volatile uint32_t pulseCount = 0;
// portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
// unsigned long cpm = 0;
// double uSv = 0;

// // إعدادات النافذة المنزلقة للإشعاع (15 ثانية)
// #define RAD_WINDOW_SEC 15
// uint16_t rad_counts_per_sec[RAD_WINDOW_SEC] = {0};
// uint8_t rad_index = 0;
// unsigned long last_rad_sec = 0;

// #define SYNC1 0xBB
// #define SYNC2 0xCC

// struct __attribute__((packed)) GpsPosition {
//   uint8_t  packetId = 1;
//   float    latitude;
//   float    longitude;
//   uint16_t speed_dkmph;   
//   int16_t  altitude_m;    
//   uint16_t course_ddeg;   
// };

// struct __attribute__((packed)) TimeRadData {
//   uint8_t  packetId = 2;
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
//   uint8_t  packetId = 3;
//   int16_t  temp_c_x100;   
//   uint16_t press_hpa_x10; 
//   uint16_t humid_x100;    
//   uint8_t  pollution_pct; 
//   uint16_t gas_res_kohm;  
// };

// GpsPosition gpsPos;
// TimeRadData timeRad;
// GasData     gasData;

// unsigned long lastSend = 0;
// uint8_t sendStep = 0;

// // ============================================================
// //  Variables (Joystick)
// // ============================================================
// struct __attribute__((packed)) ControlData {
//   uint8_t header1;   // 0xAA
//   uint8_t header2;   // 0x55
//   int16_t throttle;
//   int16_t roll;
//   int16_t pitch;
//   int16_t yaw;
//   uint8_t checksum;  // CRC8
// };
// static_assert(sizeof(ControlData) == 11, "Frame must be 11 bytes");

// ControlData rxData;
// uint32_t validPackets = 0, crcErrors = 0, headerErrors = 0, rangeErrors = 0;
// unsigned long lastValidRxTime = 0, lastPrintTime = 0;
// bool failSafeTriggered = false;

// // ============================================================
// //  Task Handles & Mutex
// // ============================================================
// TaskHandle_t TaskJoystick;
// TaskHandle_t TaskSensors;
// SemaphoreHandle_t serialMutex;

// // ============================================================
// //  Helper Functions
// // ============================================================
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

// uint8_t calculateChecksum(const ControlData &data) {
//   const uint8_t *ptr = (const uint8_t*)&data;
//   uint8_t crc = 0xFF;
//   for (size_t i = 2; i < sizeof(ControlData) - 1; i++) {
//     crc ^= ptr[i];
//     for (int b = 0; b < 8; b++) {
//       crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
//     }
//   }
//   return crc;
// }

// int16_t clampI16(double v, double lo, double hi) {
//   if (v < lo) v = lo; if (v > hi) v = hi; return (int16_t)v;
// }
// uint16_t clampU16(double v, double lo, double hi) {
//   if (v < lo) v = lo; if (v > hi) v = hi; return (uint16_t)v;
// }
// uint8_t clampU8(double v, double lo, double hi) {
//   if (v < lo) v = lo; if (v > hi) v = hi; return (uint8_t)v;
// }

// // ⚡ المقاطعة بالطريقة الآمنة للـ ESP32
// void IRAM_ATTR tube_impulse() {
//   portENTER_CRITICAL_ISR(&mux);
//   pulseCount++;
//   portEXIT_CRITICAL_ISR(&mux);
// }

// void loraSend(const uint8_t* data, size_t len) {
//   if (len == 0 || len > 60) return;
//   uint16_t crc = crc16_ccitt(data, len);
//   uint8_t buf[64];
//   buf[0] = SYNC1; buf[1] = SYNC2;
//   memcpy(&buf[2], data, len);
//   buf[2 + len] = (uint8_t)(crc >> 8);
//   buf[3 + len] = (uint8_t)(crc & 0xFF);
//   sensorSerial.write(buf, len + 4);
// }

// // ============================================================
// //  Task 1: Joystick RX & FC Forwarder (Core 1 - High Priority)
// // ============================================================
// void TaskJoystickCode(void * pvParameters) {
//   static uint8_t frame[sizeof(ControlData)];
//   static size_t framePos = 0;

//   for(;;) {
//     while (joystickSerial.available()) {
//       uint8_t b = joystickSerial.read();

//       if (framePos == 0 && b != 0xAA) { headerErrors++; continue; }
//       frame[framePos++] = b;

//       if (framePos == 2 && frame[1] != 0x55) {
//         headerErrors++;
//         if (b == 0xAA) { frame[0] = b; framePos = 1; }
//         else { framePos = 0; }
//         continue;
//       }

//       if (framePos < sizeof(ControlData)) continue;

//       memcpy(&rxData, frame, sizeof(ControlData));
//       framePos = 0;

//       if (rxData.checksum != calculateChecksum(rxData)) { crcErrors++; continue; }

//       if (rxData.throttle < 950 || rxData.throttle > 2050 ||
//           rxData.roll     < 950 || rxData.roll     > 2050 ||
//           rxData.pitch    < 950 || rxData.pitch    > 2050 ||
//           rxData.yaw      < 950 || rxData.yaw      > 2050) { rangeErrors++; continue; }

//       lastValidRxTime = millis();
//       validPackets++;
//       failSafeTriggered = false;
//       digitalWrite(LED_PIN, HIGH);

//       // Forward to FC
//       ControlData txFrame;
//       txFrame.header1  = 0xAA;
//       txFrame.header2  = 0x55;
//       txFrame.throttle = rxData.throttle;
//       txFrame.roll     = rxData.roll;
//       txFrame.pitch    = rxData.pitch;
//       txFrame.yaw      = rxData.yaw;
//       txFrame.checksum = calculateChecksum(txFrame);

//       fcSerial.write((uint8_t*)&txFrame, sizeof(txFrame));

//       if (millis() - lastPrintTime >= 200) {
//         lastPrintTime = millis();
//         if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//           Serial.printf("OK#%lu -> FC: T:%d R:%d P:%d Y:%d | Err H/C/R:%lu/%lu/%lu\n",
//                         (unsigned long)validPackets,
//                         txFrame.throttle, txFrame.roll, txFrame.pitch, txFrame.yaw,
//                         (unsigned long)headerErrors, (unsigned long)crcErrors,
//                         (unsigned long)rangeErrors);
//           xSemaphoreGive(serialMutex);
//         }
//       }
//     }

//     // Fail-Safe Logic (If no valid packet for 500ms)
//     if (validPackets > 0 && millis() - lastValidRxTime > 500 && !failSafeTriggered) {
//       failSafeTriggered = true;
//       digitalWrite(LED_PIN, LOW);
      
//       ControlData failSafe;
//       failSafe.header1  = 0xAA;
//       failSafe.header2  = 0x55;
//       failSafe.throttle = 1000; // Min throttle
//       failSafe.roll     = 1500; // Center
//       failSafe.pitch    = 1500; // Center
//       failSafe.yaw      = 1500; // Center
//       failSafe.checksum = calculateChecksum(failSafe);
      
//       fcSerial.write((uint8_t*)&failSafe, sizeof(failSafe));
//       if (xSemaphoreTake(serialMutex, portMAX_DELAY) == pdTRUE) {
//         Serial.println("!!! FAIL-SAFE TRIGGERED: Sending neutral values to FC !!!");
//         xSemaphoreGive(serialMutex);
//       }
//     }

//     vTaskDelay(1 / portTICK_PERIOD_MS); // Yield to other tasks
//   }
// }

// // ============================================================
// //  Task 2: Sensors TX (Core 0 - Normal Priority)
// // ============================================================
// void TaskSensorsCode(void * pvParameters) {
//   for(;;) {
//     // 1. GPS Read
//     while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());

//     // 2. Radiation (Sliding Window - 15 Seconds)
//     if (millis() - last_rad_sec >= 1000) {
//       last_rad_sec = millis();
      
//       // ⚡ قراءة النبضات بالطريقة الآمنة (Critical Section)
//       portENTER_CRITICAL(&mux);
//       uint32_t current_counts = pulseCount; 
//       pulseCount = 0;
//       portEXIT_CRITICAL(&mux);
      
//       // تحديث النافذة المنزلقة
//       rad_counts_per_sec[rad_index] = current_counts;
//       rad_index = (rad_index + 1) % RAD_WINDOW_SEC;
      
//       // حساب المجموع الكلي في النافذة (15 ثانية)
//       unsigned long total_in_window = 0;
//       for(int i = 0; i < RAD_WINDOW_SEC; i++) {
//         total_in_window += rad_counts_per_sec[i];
//       }
      
//       // حساب CPM: المجموع في 15 ثانية * 4 = المجموع في 60 ثانية
//       cpm = total_in_window * (60 / RAD_WINDOW_SEC);
//       uSv = ((float)cpm / 151.0);
//     }

//     // 3. Send Telemetry Packets
//     if (millis() - lastSend >= 330) {
//       lastSend = millis();
//       sendStep++;

//       if (sendStep == 1) {
//         gpsPos.latitude    = gps.location.lat();
//         gpsPos.longitude   = gps.location.lng();
//         gpsPos.speed_dkmph = clampU16(gps.speed.kmph() * 10.0, 0, 6553.5);
//         gpsPos.altitude_m  = clampI16(gps.altitude.meters(), -32768, 32767);
//         gpsPos.course_ddeg = clampU16(gps.course.deg() * 10.0, 0, 3600);
//         loraSend((uint8_t*)&gpsPos, sizeof(gpsPos));
//       } 
//       else if (sendStep == 2) {
//         uint16_t y = gps.date.year();
//         timeRad.year_off = (y >= 2000 && y <= 2255) ? (uint8_t)(y - 2000) : 0;
//         timeRad.month    = gps.date.month();
//         timeRad.day      = gps.date.day();
//         timeRad.hour     = gps.time.hour();
//         timeRad.minute   = gps.time.minute();
//         timeRad.second   = gps.time.second();
//         timeRad.flags    = gps.location.isValid() ? 0x01 : 0x00;
//         timeRad.cpm      = cpm; // سيتم إرسال أحدث قيمة محدثة كل ثانية
//         loraSend((uint8_t*)&timeRad, sizeof(timeRad));
//       } 
//       else {
//         if (bme.performReading()) {
//           float gasResK = bme.gas_resistance / 1000.0f;
//           float pollutionLevel = 0;
//           if (gasResK < 50.0f) {
//             pollutionLevel = (1.0f - (gasResK / 50.0f)) * 100.0f;
//             if (pollutionLevel > 100.0f) pollutionLevel = 100.0f;
//             if (pollutionLevel < 0.0f)   pollutionLevel = 0.0f;
//           }
//           gasData.temp_c_x100   = clampI16(bme.temperature * 100.0,  -32768, 32767);
//           gasData.press_hpa_x10 = clampU16((bme.pressure / 100.0) * 10.0, 0, 65535);
//           gasData.humid_x100    = clampU16(bme.humidity * 100.0, 0, 65535);
//           gasData.pollution_pct = clampU8(pollutionLevel, 0, 100);
//           gasData.gas_res_kohm  = clampU16(gasResK, 0, 65535);
//         }
//         loraSend((uint8_t*)&gasData, sizeof(gasData));
//         sendStep = 0;
//       }
//     }

//     vTaskDelay(5 / portTICK_PERIOD_MS); // Yield to other tasks
//   }
// }

// // ============================================================
// //  Setup
// // ============================================================
// void setup() {
//   Serial.begin(115200);
//   delay(100);

//   serialMutex = xSemaphoreCreateMutex();

//   pinMode(LED_PIN, OUTPUT);
//   digitalWrite(LED_PIN, LOW);
  
//   // ⚡ الإعدادات الصحيحة التي أثبتها كود التشخيص
//   pinMode(GM_PIN, INPUT);
//   attachInterrupt(digitalPinToInterrupt(GM_PIN), tube_impulse, RISING);

//   Wire.begin(I2C_SDA, I2C_SCL);
  
//   // Initialize UARTs
//   fcSerial.begin(115200, SERIAL_8N1, FC_RX_PIN, FC_TX_PIN);
//   sensorSerial.begin(115200, SERIAL_8N1, SENSOR_RX_PIN, SENSOR_TX_PIN);
//   joystickSerial.begin(115200, JOY_RX_PIN, JOY_TX_PIN); 
//   gpsSerial.begin(9600, SWSERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

//   // Initialize BME680
//   if (!bme.begin(0x77)) { if (!bme.begin(0x76)) Serial.println(F("BME680 not found!")); }
//   bme.setTemperatureOversampling(BME680_OS_8X);
//   bme.setHumidityOversampling(BME680_OS_2X);
//   bme.setPressureOversampling(BME680_OS_4X);
//   bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
//   bme.setGasHeater(320, 150);

//   Serial.println("Drone System Ready: FreeRTOS Dual-Core Active (MUX Safe)");

//   // Create FreeRTOS Tasks
//   xTaskCreatePinnedToCore(
//     TaskJoystickCode,   // Task function
//     "JoystickTask",     // Task name
//     10000,              // Stack size
//     NULL,               // Parameters
//     5,                  // Priority (High)
//     &TaskJoystick,      // Task handle
//     1                   // Core 1
//   );

//   xTaskCreatePinnedToCore(
//     TaskSensorsCode,    // Task function
//     "SensorsTask",      // Task name
//     10000,              // Stack size
//     NULL,               // Parameters
//     1,                  // Priority (Normal)
//     &TaskSensors,       // Task handle
//     0                   // Core 0
//   );
// }

// void loop() {
//   // Empty. All work is done in FreeRTOS Tasks.
//   vTaskDelete(NULL);
// }
















































// #include <Arduino.h>
// #include <TinyGPS++.h>
// #include <Wire.h>
// #include <Adafruit_Sensor.h>
// #include <Adafruit_BME680.h>
// #include <ESP32_SerialRMT.h>

// // ============================================================
// //  Pin Definitions (نفس التوصيلات الملحومة تماماً)
// // ============================================================
// #define LED_PIN        2
// #define GM_PIN         4

// #define FC_TX_PIN      32
// #define FC_RX_PIN      35

// #define JOY_RX_PIN     16
// #define JOY_TX_PIN     17

// #define SENSOR_RX_PIN  27
// #define SENSOR_TX_PIN  13

// #define GPS_RX_PIN     25
// #define GPS_TX_PIN     26

// #define I2C_SDA        21
// #define I2C_SCL        22

// // ============================================================
// //  UART Instances
// // ============================================================
// HardwareSerial joystickSerial(2);   // Joystick E32 (Hardware UART 2)
// HardwareSerial gpsSerial(1);        // GPS (Hardware UART 1)
// SerialRMT sensorSerial;             // Sensors E32 (RMT TX Only)
// SerialRMT fcSerial;                 // Flight Controller (RMT TX Only)

// // ============================================================
// //  Objects & Variables (Sensors)
// // ============================================================
// TinyGPSPlus gps;
// Adafruit_BME680 bme;
// bool bmeMeasuring = false;

// volatile uint32_t pulseCount = 0;
// portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
// unsigned long cpm = 0;
// double uSv = 0;

// #define RAD_WINDOW_SEC 15
// uint16_t rad_counts_per_sec[RAD_WINDOW_SEC] = {0};
// uint8_t rad_index = 0;
// unsigned long last_rad_sec = 0;

// #define SYNC1 0xBB
// #define SYNC2 0xCC

// struct __attribute__((packed)) GpsPosition {
//   uint8_t  packetId = 1;
//   float    latitude;
//   float    longitude;
//   uint16_t speed_dkmph;   
//   int16_t  altitude_m;    
//   uint16_t course_ddeg;   
// };

// struct __attribute__((packed)) TimeRadData {
//   uint8_t  packetId = 2;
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
//   uint8_t  packetId = 3;
//   int16_t  temp_c_x100;   
//   uint16_t press_hpa_x10; 
//   uint16_t humid_x100;    
//   uint8_t  pollution_pct; 
//   uint16_t gas_res_kohm;  
// };

// GpsPosition gpsPos;
// TimeRadData timeRad;
// GasData     gasData;

// unsigned long lastSend = 0;
// uint8_t sendStep = 0;

// // ============================================================
// //  Variables (Joystick)
// // ============================================================
// struct __attribute__((packed)) ControlData {
//   uint8_t header1;   // 0xAA
//   uint8_t header2;   // 0x55
//   int16_t throttle;
//   int16_t roll;
//   int16_t pitch;
//   int16_t yaw;
//   uint8_t checksum;  // CRC8
// };
// static_assert(sizeof(ControlData) == 11, "Frame must be 11 bytes");

// ControlData rxData;
// uint32_t validPackets = 0, crcErrors = 0, headerErrors = 0, rangeErrors = 0;
// unsigned long lastValidRxTime = 0;
// bool failSafeTriggered = false;

// // ============================================================
// //  Task Handles
// // ============================================================
// TaskHandle_t TaskJoystick;
// TaskHandle_t TaskSensors;

// // ============================================================
// //  Helper Functions
// // ============================================================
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

// uint8_t calculateChecksum(const ControlData &data) {
//   const uint8_t *ptr = (const uint8_t*)&data;
//   uint8_t crc = 0xFF;
//   for (size_t i = 2; i < sizeof(ControlData) - 1; i++) {
//     crc ^= ptr[i];
//     for (int b = 0; b < 8; b++) {
//       crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
//     }
//   }
//   return crc;
// }

// int16_t clampI16(double v, double lo, double hi) {
//   if (v < lo) v = lo; if (v > hi) v = hi; return (int16_t)v;
// }
// uint16_t clampU16(double v, double lo, double hi) {
//   if (v < lo) v = lo; if (v > hi) v = hi; return (uint16_t)v;
// }
// uint8_t clampU8(double v, double lo, double hi) {
//   if (v < lo) v = lo; if (v > hi) v = hi; return (uint8_t)v;
// }

// void IRAM_ATTR tube_impulse() {
//   portENTER_CRITICAL_ISR(&mux);
//   pulseCount++;
//   portEXIT_CRITICAL_ISR(&mux);
// }

// void loraSend(const uint8_t* data, size_t len) {
//   if (len == 0 || len > 60) return;
//   uint16_t crc = crc16_ccitt(data, len);
//   uint8_t buf[64];
//   buf[0] = SYNC1; buf[1] = SYNC2;
//   memcpy(&buf[2], data, len);
//   buf[2 + len] = (uint8_t)(crc >> 8);
//   buf[3 + len] = (uint8_t)(crc & 0xFF);
//   sensorSerial.write(buf, len + 4);
// }

// // ============================================================
// //  Task 1: Joystick RX & FC Forwarder (Core 1 - High Priority)
// // ============================================================
// void TaskJoystickCode(void * pvParameters) {
//   static uint8_t frame[sizeof(ControlData)];
//   static size_t framePos = 0;

//   for(;;) {
//     while (joystickSerial.available()) {
//       uint8_t b = joystickSerial.read();

//       if (framePos == 0 && b != 0xAA) { headerErrors++; continue; }
//       frame[framePos++] = b;

//       if (framePos == 2 && frame[1] != 0x55) {
//         headerErrors++;
//         if (b == 0xAA) { frame[0] = b; framePos = 1; }
//         else { framePos = 0; }
//         continue;
//       }

//       if (framePos < sizeof(ControlData)) continue;

//       memcpy(&rxData, frame, sizeof(ControlData));
//       framePos = 0;

//       if (rxData.checksum != calculateChecksum(rxData)) { crcErrors++; continue; }

//       if (rxData.throttle < 950 || rxData.throttle > 2050 ||
//           rxData.roll     < 950 || rxData.roll     > 2050 ||
//           rxData.pitch    < 950 || rxData.pitch    > 2050 ||
//           rxData.yaw      < 950 || rxData.yaw      > 2050) { rangeErrors++; continue; }

//       lastValidRxTime = millis();
//       validPackets++;
//       failSafeTriggered = false;
//       digitalWrite(LED_PIN, HIGH); // مضيء = اتصال سليم

//       // Forward to FC
//       ControlData txFrame;
//       txFrame.header1  = 0xAA;
//       txFrame.header2  = 0x55;
//       txFrame.throttle = rxData.throttle;
//       txFrame.roll     = rxData.roll;
//       txFrame.pitch    = rxData.pitch;
//       txFrame.yaw      = rxData.yaw;
//       txFrame.checksum = calculateChecksum(txFrame);

//       fcSerial.write((uint8_t*)&txFrame, sizeof(txFrame));
//     }

//     if (millis() - lastValidRxTime > 500) {
//       digitalWrite(LED_PIN, LOW); // مطفأ = انقطاع اتصال

//       if (validPackets > 0 && !failSafeTriggered) {
//         failSafeTriggered = true;
//         ControlData failSafe;
//         failSafe.header1  = 0xAA;
//         failSafe.header2  = 0x55;
//         failSafe.throttle = 1000;
//         failSafe.roll     = 1500;
//         failSafe.pitch    = 1500;
//         failSafe.yaw      = 1500;
//         failSafe.checksum = calculateChecksum(failSafe);
//         fcSerial.write((uint8_t*)&failSafe, sizeof(failSafe));
//       }
//     }

//     vTaskDelay(1 / portTICK_PERIOD_MS);
//   }
// }

// // ============================================================
// //  Task 2: Sensors TX (Core 0 - Normal Priority)
// // ============================================================
// void TaskSensorsCode(void * pvParameters) {
//   for(;;) {
//     // 1. GPS Read
//     while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());

//     // 2. Radiation (Sliding Window - 15 Seconds)
//     if (millis() - last_rad_sec >= 1000) {
//       last_rad_sec = millis();
      
//       portENTER_CRITICAL(&mux);
//       uint32_t current_counts = pulseCount; 
//       pulseCount = 0;
//       portEXIT_CRITICAL(&mux);
      
//       rad_counts_per_sec[rad_index] = current_counts;
//       rad_index = (rad_index + 1) % RAD_WINDOW_SEC;
      
//       unsigned long total_in_window = 0;
//       for(int i = 0; i < RAD_WINDOW_SEC; i++) {
//         total_in_window += rad_counts_per_sec[i];
//       }
      
//       cpm = total_in_window * (60 / RAD_WINDOW_SEC);
//       uSv = ((float)cpm / 151.0);
//     }

//     // 3. قراءة BME680 في الخلفية بدون تجميد المعالج
//     if (!bmeMeasuring) {
//       bme.beginReading();
//       bmeMeasuring = true;
//     } else if (bme.remainingReadingMillis() == 0) {
//       if (bme.endReading()) {
//         float gasResK = bme.gas_resistance / 1000.0f;
//         float pollutionLevel = 0;
//         if (gasResK < 50.0f) {
//           pollutionLevel = (1.0f - (gasResK / 50.0f)) * 100.0f;
//           if (pollutionLevel > 100.0f) pollutionLevel = 100.0f;
//           if (pollutionLevel < 0.0f)   pollutionLevel = 0.0f;
//         }
//         gasData.temp_c_x100   = clampI16(bme.temperature * 100.0,  -32768, 32767);
//         gasData.press_hpa_x10 = clampU16((bme.pressure / 100.0) * 10.0, 0, 65535);
//         gasData.humid_x100    = clampU16(bme.humidity * 100.0, 0, 65535);
//         gasData.pollution_pct = clampU8(pollutionLevel, 0, 100);
//         gasData.gas_res_kohm  = clampU16(gasResK, 0, 65535);
//       }
//       bmeMeasuring = false;
//     }

//     // 4. Send Telemetry Packets
//     if (millis() - lastSend >= 330) {
//       lastSend = millis();
//       sendStep++;

//       if (sendStep == 1) {
//         gpsPos.latitude    = gps.location.lat();
//         gpsPos.longitude   = gps.location.lng();
//         gpsPos.speed_dkmph = clampU16(gps.speed.kmph() * 10.0, 0, 6553.5);
//         gpsPos.altitude_m  = clampI16(gps.altitude.meters(), -32768, 32767);
//         gpsPos.course_ddeg = clampU16(gps.course.deg() * 10.0, 0, 3600);
//         loraSend((uint8_t*)&gpsPos, sizeof(gpsPos));
//       } 
//       else if (sendStep == 2) {
//         uint16_t y = gps.date.year();
//         timeRad.year_off = (y >= 2000 && y <= 2255) ? (uint8_t)(y - 2000) : 0;
//         timeRad.month    = gps.date.month();
//         timeRad.day      = gps.date.day();
//         timeRad.hour     = gps.time.hour();
//         timeRad.minute   = gps.time.minute();
//         timeRad.second   = gps.time.second();
//         timeRad.flags    = gps.location.isValid() ? 0x01 : 0x00;
//         timeRad.cpm      = cpm;
//         loraSend((uint8_t*)&timeRad, sizeof(timeRad));
//       } 
//       else {

// loraSend((uint8_t*)&gasData, sizeof(gasData));
// sendStep = 0;
// }
// }
// vTaskDelay(5 / portTICK_PERIOD_MS);
// }
// }
// // ============================================================
// //  Setup
// // ============================================================
// void setup() {
// pinMode(LED_PIN, OUTPUT);
// digitalWrite(LED_PIN, LOW);
// pinMode(GM_PIN, INPUT);
// attachInterrupt(digitalPinToInterrupt(GM_PIN), tube_impulse, RISING);
// Wire.begin(I2C_SDA, I2C_SCL);
// // Initialize UARTs
// // Serial.printf("OK:%lu | HdrErr:%lu | CrcErr:%lu | RngErr:%lu\n", validPackets, headerErrors, crcErrors, rangeErrors);

// joystickSerial.begin(115200, SERIAL_8N1, JOY_RX_PIN, JOY_TX_PIN);
// joystickSerial.setTimeout(2);
// gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
// sensorSerial.begin(115200, -1, SENSOR_TX_PIN);
// fcSerial.begin(115200, -1, FC_TX_PIN);
// // Initialize BME680
// if (!bme.begin(0x77)) { bme.begin(0x76); }
// bme.setTemperatureOversampling(BME680_OS_8X);
// bme.setHumidityOversampling(BME680_OS_2X);
// bme.setPressureOversampling(BME680_OS_4X);
// bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
// bme.setGasHeater(320, 150);
// xTaskCreatePinnedToCore(
// TaskJoystickCode,
// "JoystickTask",
// 10000,
// NULL,
// 5,
// &TaskJoystick,
// 1
// );
// xTaskCreatePinnedToCore(
// TaskSensorsCode,
// "SensorsTask",
// 10000,
// NULL,
// 1,
// &TaskSensors,
// 0
// );
// }
// void loop() {
// vTaskDelete(NULL);
// Serial.printf("OK:%lu | HdrErr:%lu | CrcErr:%lu | RngErr:%lu\n", validPackets, headerErrors, crcErrors, rangeErrors);
// }






























#include <Arduino.h>
#include <TinyGPS++.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME680.h>
#include <ESP32_SerialRMT.h>

// ============================================================
//  Pin Definitions 
// ============================================================
#define LED_PIN        2
#define GM_PIN         4
#define FC_TX_PIN      32
#define FC_RX_PIN      35
#define JOY_RX_PIN     16
#define JOY_TX_PIN     17
#define SENSOR_RX_PIN  27
#define SENSOR_TX_PIN  13
#define GPS_RX_PIN     23
#define GPS_TX_PIN     22
#define I2C_SDA        18
#define I2C_SCL        19

// ============================================================
//  UART Instances
// ============================================================
HardwareSerial joystickSerial(2);   
HardwareSerial gpsSerial(1);        
SerialRMT sensorSerial;             
SerialRMT fcSerial;                 

// ============================================================
//  Objects & Variables
// ============================================================
TinyGPSPlus gps;
Adafruit_BME680 bme;
bool bmeMeasuring = false;

volatile uint32_t pulseCount = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
unsigned long cpm = 0;
double uSv = 0;

#define RAD_WINDOW_SEC 15
uint16_t rad_counts_per_sec[RAD_WINDOW_SEC] = {0};
uint8_t rad_index = 0;
unsigned long last_rad_sec = 0;

#define SYNC1 0xBB
#define SYNC2 0xCC

struct __attribute__((packed)) GpsPosition {
  uint8_t  packetId = 1;
  float    latitude;
  float    longitude;
  uint16_t speed_dkmph;   
  int16_t  altitude_m;    
  uint16_t course_ddeg;   
};

struct __attribute__((packed)) TimeRadData {
  uint8_t  packetId = 2;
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
  uint8_t  packetId = 3;
  int16_t  temp_c_x100;   
  uint16_t press_hpa_x10; 
  uint16_t humid_x100;    
  uint8_t  pollution_pct; 
  uint16_t gas_res_kohm;  
};

GpsPosition gpsPos;
TimeRadData timeRad;
GasData     gasData;

unsigned long lastSend = 0;
uint8_t sendStep = 0;

struct __attribute__((packed)) ControlData {
  uint8_t header1;   
  uint8_t header2;   
  int16_t throttle;
  int16_t roll;
  int16_t pitch;
  int16_t yaw;
  uint8_t checksum;  
};
static_assert(sizeof(ControlData) == 11, "Frame must be 11 bytes");

ControlData rxData;
uint32_t validPackets = 0, crcErrors = 0, headerErrors = 0, rangeErrors = 0;
unsigned long lastValidRxTime = 0;
bool failSafeTriggered = false;

TaskHandle_t TaskJoystick;
TaskHandle_t TaskSensors;

// ============================================================
//  Helper Functions
// ============================================================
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

uint8_t calculateChecksum(const ControlData &data) {
  const uint8_t *ptr = (const uint8_t*)&data;
  uint8_t crc = 0xFF;
  for (size_t i = 2; i < sizeof(ControlData) - 1; i++) {
    crc ^= ptr[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
    }
  }
  return crc;
}

int16_t clampI16(double v, double lo, double hi) { if (v < lo) v = lo; if (v > hi) v = hi; return (int16_t)v; }
uint16_t clampU16(double v, double lo, double hi) { if (v < lo) v = lo; if (v > hi) v = hi; return (uint16_t)v; }
uint8_t clampU8(double v, double lo, double hi) { if (v < lo) v = lo; if (v > hi) v = hi; return (uint8_t)v; }

void IRAM_ATTR tube_impulse() {
  portENTER_CRITICAL_ISR(&mux);
  pulseCount++;
  portEXIT_CRITICAL_ISR(&mux);
}

void loraSend(const uint8_t* data, size_t len) {
  if (len == 0 || len > 60) return;
  uint16_t crc = crc16_ccitt(data, len);
  uint8_t buf[64];
  buf[0] = SYNC1; buf[1] = SYNC2;
  memcpy(&buf[2], data, len);
  buf[2 + len] = (uint8_t)(crc >> 8);
  buf[3 + len] = (uint8_t)(crc & 0xFF);
  sensorSerial.write(buf, len + 4);
}

// ============================================================
//  Task 1: Joystick RX & FC Forwarder
// ============================================================
void TaskJoystickCode(void * pvParameters) {
  static uint8_t frame[sizeof(ControlData)];
  static size_t framePos = 0;

  for(;;) {
    while (joystickSerial.available()) {
      uint8_t b = joystickSerial.read();

      if (framePos == 0 && b != 0xAA) { headerErrors++; continue; }
      frame[framePos++] = b;

      if (framePos == 2 && frame[1] != 0x55) {
        headerErrors++;
        if (b == 0xAA) { frame[0] = b; framePos = 1; }
        else { framePos = 0; }
        continue;
      }

      if (framePos < sizeof(ControlData)) continue;

      memcpy(&rxData, frame, sizeof(ControlData));
      framePos = 0;

      if (rxData.checksum != calculateChecksum(rxData)) { crcErrors++; continue; }

      if (rxData.throttle < 950 || rxData.throttle > 2050 ||
          rxData.roll     < 950 || rxData.roll     > 2050 ||
          rxData.pitch    < 950 || rxData.pitch    > 2050 ||
          rxData.yaw      < 950 || rxData.yaw      > 2050) { rangeErrors++; continue; }

      lastValidRxTime = millis();
      validPackets++;
      failSafeTriggered = false;
      digitalWrite(LED_PIN, HIGH); 

      ControlData txFrame;
      txFrame.header1  = 0xAA;
      txFrame.header2  = 0x55;
      txFrame.throttle = rxData.throttle;
      txFrame.roll     = rxData.roll;
      txFrame.pitch    = rxData.pitch;
      txFrame.yaw      = rxData.yaw;
      txFrame.checksum = calculateChecksum(txFrame);
      fcSerial.write((uint8_t*)&txFrame, sizeof(txFrame));
    }

    if (millis() - lastValidRxTime > 500) {
      digitalWrite(LED_PIN, LOW);
      if (validPackets > 0 && !failSafeTriggered) {
        failSafeTriggered = true;
        ControlData failSafe;
        failSafe.header1  = 0xAA;
        failSafe.header2  = 0x55;
        failSafe.throttle = 1000;
        failSafe.roll     = 1500;
        failSafe.pitch    = 1500;
        failSafe.yaw      = 1500;
        failSafe.checksum = calculateChecksum(failSafe);
        fcSerial.write((uint8_t*)&failSafe, sizeof(failSafe));
      }
    }
    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
}

// ============================================================
//  Task 2: Sensors TX (مع إضافة ديباج للـ GPS)
// ============================================================
void TaskSensorsCode(void * pvParameters) {
  static unsigned long lastGpsDebug = 0;
  
  for(;;) {
    // 1. GPS Read
    while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());

    // 🛠️ كود الديباج (سيطبع كل ثانيتين)
    if (millis() - lastGpsDebug > 2000) {
      lastGpsDebug = millis();
      Serial.printf("GPS DEBUG -> Chars: %lu | Fix: %d | Lat: %.6f | Lng: %.6f\n",
                    gps.charsProcessed(), gps.location.isValid(),
                    gps.location.lat(), gps.location.lng());
    }

    // 2. Radiation (لم نلمسه)
    if (millis() - last_rad_sec >= 1000) {
      last_rad_sec = millis();
      portENTER_CRITICAL(&mux);
      uint32_t current_counts = pulseCount; 
      pulseCount = 0;
      portEXIT_CRITICAL(&mux);
      
      rad_counts_per_sec[rad_index] = current_counts;
      rad_index = (rad_index + 1) % RAD_WINDOW_SEC;
      
      unsigned long total_in_window = 0;
      for(int i = 0; i < RAD_WINDOW_SEC; i++) {
        total_in_window += rad_counts_per_sec[i];
      }
      cpm = total_in_window * (60 / RAD_WINDOW_SEC);
      uSv = ((float)cpm / 151.0);
    }

    // 3. BME680 (لم نلمسه)
    if (!bmeMeasuring) {
      bme.beginReading();
      bmeMeasuring = true;
    } else if (bme.remainingReadingMillis() == 0) {
      if (bme.endReading()) {
        float gasResK = bme.gas_resistance / 1000.0f;
        float pollutionLevel = 0;
        if (gasResK < 50.0f) {
          pollutionLevel = (1.0f - (gasResK / 50.0f)) * 100.0f;
          if (pollutionLevel > 100.0f) pollutionLevel = 100.0f;
          if (pollutionLevel < 0.0f)   pollutionLevel = 0.0f;
        }
        gasData.temp_c_x100   = clampI16(bme.temperature * 100.0,  -32768, 32767);
        gasData.press_hpa_x10 = clampU16((bme.pressure / 100.0) * 10.0, 0, 65535);
        gasData.humid_x100    = clampU16(bme.humidity * 100.0, 0, 65535);
        gasData.pollution_pct = clampU8(pollutionLevel, 0, 100);
        gasData.gas_res_kohm  = clampU16(gasResK, 0, 65535);
      }
      bmeMeasuring = false;
    }

    // 4. Send Telemetry Packets
    if (millis() - lastSend >= 330) {
      lastSend = millis();
      sendStep++;

      if (sendStep == 1) {
        gpsPos.latitude    = gps.location.lat();
        gpsPos.longitude   = gps.location.lng();
        gpsPos.speed_dkmph = clampU16(gps.speed.kmph() * 10.0, 0, 6553.5);
        gpsPos.altitude_m  = clampI16(gps.altitude.meters(), -32768, 32767);
        gpsPos.course_ddeg = clampU16(gps.course.deg() * 10.0, 0, 3600);
        loraSend((uint8_t*)&gpsPos, sizeof(gpsPos));
      } 
      else if (sendStep == 2) {
        uint16_t y = gps.date.year();
        timeRad.year_off = (y >= 2000 && y <= 2255) ? (uint8_t)(y - 2000) : 0;
        timeRad.month    = gps.date.month();
        timeRad.day      = gps.date.day();
        timeRad.hour     = gps.time.hour();
        timeRad.minute   = gps.time.minute();
        timeRad.second   = gps.time.second();
        timeRad.flags    = gps.location.isValid() ? 0x01 : 0x00;
        timeRad.cpm      = cpm;
        loraSend((uint8_t*)&timeRad, sizeof(timeRad));
      } 
      else {
        loraSend((uint8_t*)&gasData, sizeof(gasData));
        sendStep = 0;
      }
    }
    vTaskDelay(5 / portTICK_PERIOD_MS);
  }
}

// ============================================================
//  Setup
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(100);
  
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(GM_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(GM_PIN), tube_impulse, RISING);
  Wire.begin(I2C_SDA, I2C_SCL);

  // ⚠️ إذا لم يعمل، جرب تغيير 9600 إلى 38400
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  joystickSerial.begin(115200, SERIAL_8N1, JOY_RX_PIN, JOY_TX_PIN);
  joystickSerial.setTimeout(2);
  
  sensorSerial.begin(115200, -1, SENSOR_TX_PIN);
  fcSerial.begin(115200, -1, FC_TX_PIN);

  if (!bme.begin(0x77)) { bme.begin(0x76); }
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150);

  xTaskCreatePinnedToCore(TaskJoystickCode, "JoystickTask", 10000, NULL, 5, &TaskJoystick, 1);
  xTaskCreatePinnedToCore(TaskSensorsCode,  "SensorsTask",  10000, NULL, 1, &TaskSensors,  0);
}

void loop() {
  vTaskDelete(NULL);
}




