/*********************************************************
   Thư viện RainMaker
 *********************************************************/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_GFX.h>
#include <DHT.h>

// ==== RainMaker Libraries ====
#include <RMaker.h>
#include <RMakerDevice.h>
#include <RMakerNode.h>
#include <RMakerParam.h>
#include <RMakerType.h>
#include <RMakerUtils.h>
#include <WiFi.h>
#include <WiFiProv.h>
#include <esp_rmaker_core.h>           // Thêm header này
#include <esp_rmaker_standard_types.h> // Thêm header này
#include <esp_rmaker_standard_params.h> // Thêm header này

/*********************************************************
   Định nghĩa thông số OLED
 *********************************************************/
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1  

/*********************************************************
   Định nghĩa cảm biến DHT, chân, relay
 *********************************************************/
#define DHT_SENSOR_PIN 2
#define DHTTYPE DHT22
#define LDR_PIN        33    // Cảm biến ánh sáng
#define ANALOG_PIN     25    // Chân kết nối cảm biến độ ẩm đất
#define DRY_VALUE      4095  // Giá trị khi đất khô
#define WET_VALUE      1700  // Giá trị khi đất ướt
#define RELAY_LIGHT    4     // Relay điều khiển đèn
#define RELAY_FAN      5     // Relay điều khiển quạt
#define RELAY_PUMP     18    // Relay điều khiển máy bơm

#define BUTTON_LIGHT   15    // Nút nhấn đèn
#define BUTTON_FAN     14    // Nút nhấn quạt
#define BUTTON_PUMP    13    // Nút nhấn máy bơm
#define BUTTON_MODE    12    // Nút chuyển chế độ
#define BUTTON_PAGE    27    // Nút chuyển trang

/*********************************************************
   Dùng cho Provisioning (giữ nguyên từ ví dụ RainMaker)
   gpio_0 sẽ là nút bấm provision
 *********************************************************/
#if CONFIG_IDF_TARGET_ESP32C3 || CONFIG_IDF_TARGET_ESP32C6
static int gpio_0 = 9; // dành cho ESP32C3/ESP32C6
#else
static int gpio_0 = 0; // dành cho ESP32
#endif

/*********************************************************
   Khai báo OLED, DHT
 *********************************************************/
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
DHT dht(DHT_SENSOR_PIN, DHTTYPE);
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
/*********************************************************
   Các biến sử dụng Queue cho FreeRTOS
 *********************************************************/
SemaphoreHandle_t rainmakerMutex;
SemaphoreHandle_t displayMutex;
SemaphoreHandle_t stateMutex;
QueueHandle_t umidade;
QueueHandle_t temperatura;
QueueHandle_t anhSang;
QueueHandle_t doUmid;
QueueHandle_t buttonQueue; // Queue để lưu mã nút bấm
TimerHandle_t sensorTimer;
TimerHandle_t lcdTimer;
bool lastFanState = false;
bool lastPumpState = false;
bool lastLightState = false;

/*********************************************************
   Các biến trạng thái
 *********************************************************/
bool manualMode = false;
bool lightState = false;
bool fanState   = false;
bool pumpState  = false;
bool page       = false; // false = Trang 1 (Cảm biến), true = Trang 2 (Trạng thái)
bool lastPage   = false;

unsigned long lastUpdateFan = 0;
unsigned long lastUpdatePump = 0;
unsigned long lastUpdateLight = 0;
const unsigned long updateInterval = 5000; // 5 giây giữa mỗi lần cập nhật
// Thêm vào phần khai báo biến toàn cục
unsigned long lastLightPress = 0;
unsigned long lastFanPress = 0;
unsigned long lastPumpPress = 0;
unsigned long lastModePress = 0;
unsigned long lastPagePress = 0;
const unsigned long debounceDelay = 500; // 200ms debounce time

volatile bool buttonLightPressed = false;
volatile bool buttonFanPressed = false;
volatile bool buttonPumpPressed = false;
volatile bool buttonModePressed = false;
volatile bool buttonPagePressed = false;
/*********************************************************
   RainMaker cấu hình
 *********************************************************/
// Tên dịch vụ & mã pop để provisioning
const char *service_name = "PROV_1234";
const char *pop          = "abcd1234";

// Khai báo 3 thiết bị RainMaker (Light, Fan, Pump)
static Device *light_device = NULL;
static Device *fan_device   = NULL;
static Device *pump_device  = NULL;
static Device *auto_device = NULL;
static Device *sensor_device = NULL;

/*********************************************************
   Xử lý sự kiện provisioning (giữ nguyên ví dụ)
 *********************************************************/
void sysProvEvent(arduino_event_t *sys_event) {
  switch (sys_event->event_id) {
    case ARDUINO_EVENT_PROV_START:
#if CONFIG_IDF_TARGET_ESP32S2
      Serial.printf("\nProvisioning Started with name \"%s\" and PoP \"%s\" on SoftAP\n", service_name, pop);
      WiFiProv.printQR(service_name, pop, "softap");
#else
      Serial.printf("\nProvisioning Started with name \"%s\" and PoP \"%s\" on BLE\n", service_name, pop);
      WiFiProv.printQR(service_name, pop, "ble");
#endif
      break;
    case ARDUINO_EVENT_PROV_INIT:
      WiFiProv.disableAutoStop(10000);
      break;
    case ARDUINO_EVENT_PROV_CRED_SUCCESS:
      // Tự động dừng provisioning sau khi cấp Wi-Fi thành công
      WiFiProv.endProvision();
      break;
    default:
      break;
  }
}

/*********************************************************
   Callback khi nhận lệnh điều khiển từ ESP RainMaker
 *********************************************************/
void write_callback(Device *device, Param *param, const param_val_t val, void *priv_data, write_ctx_t *ctx) {
  const char *device_name = device->getDeviceName();
  const char *param_name  = param->getParamName();

  // Kiểm tra tên thiết bị
  if (strcmp(device_name, "Light") == 0) {
    // Chỉ có tham số "Power"
    if (strcmp(param_name, "Power") == 0) {
      lightState = val.val.b;
      digitalWrite(RELAY_LIGHT, lightState ? HIGH : LOW);
      Serial.printf("[RainMaker] Light -> %s\n", lightState ? "ON" : "OFF");
      param->updateAndReport(val); 
    }
  } 
  else if (strcmp(device_name, "Fan") == 0) {
    if (strcmp(param_name, "Power") == 0) {
      fanState = val.val.b;
      digitalWrite(RELAY_FAN, fanState ? HIGH : LOW);
      Serial.printf("[RainMaker] Fan   -> %s\n", fanState ? "ON" : "OFF");
      param->updateAndReport(val);
    }
  }
  else if (strcmp(device_name, "Pump") == 0) {
    if (strcmp(param_name, "Power") == 0) {
      pumpState = val.val.b;
      digitalWrite(RELAY_PUMP, pumpState ? HIGH : LOW);
      Serial.printf("[RainMaker] Pump  -> %s\n", pumpState ? "ON" : "OFF");
      param->updateAndReport(val);
    }
  }
  else if (strcmp(device_name, "Auto") == 0) {
    if (strcmp(param_name, "Power") == 0) {
      if (xSemaphoreTake(stateMutex, 100)) {
        manualMode = !val.val.b; // Auto = true -> manualMode = false, Auto = false -> manualMode = true
        Serial.printf("[RainMaker] Auto -> %s\n", val.val.b ? "ON" : "OFF");
        param->updateAndReport(val);
        xSemaphoreGive(stateMutex);
      } else {
        Serial.println("[Error] Failed to take stateMutex in write_callback");
      }
    }
  }
}
/*********************************************************
   Task điều khiển relay quạt & bơm
 *********************************************************/
// Thêm biến trạng thái để nhớ thiết bị đã bật hay tắt


/*********************************************************
   Task điều khiển thiết bị (đèn, quạt, bơm)
 *********************************************************/

void controlDevices(void *parametro) {
  float temp, hum, lightLevel, moist;
  while (true) {
    bool tempReceived = xQueueReceive(temperatura, &temp, 200);
    bool humReceived = xQueueReceive(umidade, &hum, 200);
    bool lightReceived = xQueueReceive(anhSang, &lightLevel, 200);
    bool moistReceived = xQueueReceive(doUmid, &moist, 200);
    if (tempReceived && humReceived && lightReceived && moistReceived) {
      if (xSemaphoreTake(stateMutex, 100)) {
        if (!manualMode) {
          // === Tự động điều khiển Fan ===
          if (temp > 32.0) {
            fanState = true;
          } else if (temp < 29.0) {
            fanState = false;
          }

          // === Tự động điều khiển Pump ===
          if (hum < 38.0 || moist < 30.0) {
            pumpState = true;
          } else if (hum > 45.0 || moist > 60.0) {
            pumpState = false;
          }

          // === Tự động điều khiển Light ===
          if (lightLevel < 40.0) {
            lightState = true;
          } else if (lightLevel > 60) {
            lightState = false;
          }
        }
        xSemaphoreGive(stateMutex);
      }

      // Cập nhật relay và báo RainMaker khi có thay đổi
      if (fanState != lastFanState) {
        digitalWrite(RELAY_FAN, fanState ? HIGH : LOW);
        lastFanState = fanState;
        Serial.print("[Auto] Fan => "); Serial.println(fanState ? "ON" : "OFF");

        if (fan_device && millis() - lastUpdateFan > updateInterval) {
          if (xSemaphoreTake(rainmakerMutex, 100)) {
            fan_device->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, fanState);
            xSemaphoreGive(rainmakerMutex);
            lastUpdateFan = millis();
          }
        }
      }

      // PUMP
      if (pumpState != lastPumpState) {
        digitalWrite(RELAY_PUMP, pumpState ? HIGH : LOW);
        lastPumpState = pumpState;
        Serial.print("[Auto] Pump => "); Serial.println(pumpState ? "ON" : "OFF");

        if (pump_device && millis() - lastUpdatePump > updateInterval) {
          if (xSemaphoreTake(rainmakerMutex, 100)) {
            pump_device->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, pumpState);
            xSemaphoreGive(rainmakerMutex);
            lastUpdatePump = millis();
          }
        }
      }

      // LIGHT
      if (lightState != lastLightState) {
        digitalWrite(RELAY_LIGHT, lightState ? HIGH : LOW);
        lastLightState = lightState;
        Serial.print("[Auto] Light => "); Serial.println(lightState ? "ON" : "OFF");

        if (light_device && millis() - lastUpdateLight > updateInterval) {
          if (xSemaphoreTake(rainmakerMutex, 100)) {
            light_device->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, lightState);
            xSemaphoreGive(rainmakerMutex);
            lastUpdateLight = millis();
          }
        }
      }
    }
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}



/*********************************************************\
  Task điều khiển tại chỗ
 *********************************************************/
void buttonHandlerTask(void *parametro) {
  int button;
  while (true) {
    if (xQueueReceive(buttonQueue, &button, portMAX_DELAY) == pdTRUE) {
      switch (button) {
        case 1: // Nút đèn
          if (millis() - lastLightPress > debounceDelay) {
            lastLightPress = millis();
            if (xSemaphoreTake(stateMutex, 100)) {
              if (manualMode) { // Chỉ cho phép khi ở chế độ thủ công
                lightState = !lightState;
                digitalWrite(RELAY_LIGHT, lightState ? HIGH : LOW);
                if (light_device && xSemaphoreTake(rainmakerMutex, 100)) {
                  Serial.print("[Publish] Light => "); Serial.println(lightState ? "ON" : "OFF");
                  light_device->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, lightState);
                  xSemaphoreGive(rainmakerMutex);
                }
                Serial.print("[Button] Light => "); Serial.println(lightState ? "ON" : "OFF");
              }
              xSemaphoreGive(stateMutex);
            }
          }
          break;

        case 2: // Nút quạt
          if (millis() - lastFanPress > debounceDelay) {
            lastFanPress = millis();
            if (xSemaphoreTake(stateMutex, 100)) {
              if (manualMode) { // Chỉ cho phép khi ở chế độ thủ công
                fanState = !fanState;
                digitalWrite(RELAY_FAN, fanState ? HIGH : LOW);
                if (fan_device && xSemaphoreTake(rainmakerMutex, 100)) {
                  Serial.print("[Publish] Fan => "); Serial.println(fanState ? "ON" : "OFF");
                  fan_device->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, fanState);
                  xSemaphoreGive(rainmakerMutex);
                }
                Serial.print("[Button] Fan => "); Serial.println(fanState ? "ON" : "OFF");
              }
              xSemaphoreGive(stateMutex);
            }
          }
          break;

        case 3: // Nút máy bơm
          if (millis() - lastPumpPress > debounceDelay) {
            lastPumpPress = millis();
            if (xSemaphoreTake(stateMutex, 100)) {
              if (manualMode) { // Chỉ cho phép khi ở chế độ thủ công
                pumpState = !pumpState;
                digitalWrite(RELAY_PUMP, pumpState ? HIGH : LOW);
                if (pump_device && xSemaphoreTake(rainmakerMutex, 100)) {
                  Serial.print("[Publish] Pump => "); Serial.println(pumpState ? "ON" : "OFF");
                  pump_device->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, pumpState);
                  xSemaphoreGive(rainmakerMutex);
                }
                Serial.print("[Button] Pump => "); Serial.println(pumpState ? "ON" : "OFF");
              }
              xSemaphoreGive(stateMutex);
            }
          }
          break;

        case 4: // Nút chế độ
          if (millis() - lastModePress > debounceDelay) {
            lastModePress = millis();
            if (xSemaphoreTake(stateMutex, 100)) {
              manualMode = !manualMode;
              Serial.print("[Button] Mode => "); Serial.println(manualMode ? "Manual" : "Auto");
              if (xSemaphoreTake(rainmakerMutex, 100)) {
                auto_device->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, !manualMode);
                if (!manualMode) {
                  fan_device->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, fanState);
                  pump_device->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, pumpState);
                  light_device->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, lightState);
                  lastFanState = fanState;
                  lastPumpState = pumpState;
                  lastLightState = lightState;
                }
                xSemaphoreGive(rainmakerMutex);
              }
              xSemaphoreGive(stateMutex);
            }
          }
          break;

        case 5: // Nút chuyển trang
          if (millis() - lastPagePress > debounceDelay) {
            lastPagePress = millis();
            if (xSemaphoreTake(stateMutex, 100)) {
              page = !page;
              Serial.print("[Button] Page => "); Serial.println(page ? "Device Status" : "Sensor Data");
              xSemaphoreGive(stateMutex);
            }
          }
          break;

        default:
          break;
      }
    }
  }
}




/*********************************************************
   Task cập nhật OLED
 *********************************************************/
void printLCDCallback(TimerHandle_t xTimer) {
  float umid = 0.0, temp = 0.0, lightLevel = 0.0;
  float moisture = 0.0;
  bool modeCopy = false, fanCopy = false, pumpCopy = false, lightCopy = false;
  uint8_t pageCopy = 0;

  if (xSemaphoreTake(displayMutex, 100)) {
    display.clearDisplay();

    portENTER_CRITICAL(&mux);
    modeCopy  = manualMode;
    fanCopy   = fanState;
    pumpCopy  = pumpState;
    lightCopy = lightState;
    pageCopy  = page;
    portEXIT_CRITICAL(&mux);

    bool umidUpdated = (xQueueReceive(umidade, &umid, 100 / portTICK_PERIOD_MS) == pdTRUE);
    bool tempUpdated = (xQueueReceive(temperatura, &temp, 100 / portTICK_PERIOD_MS) == pdTRUE);
    bool lightUpdated = (xQueueReceive(anhSang, &lightLevel, 100 / portTICK_PERIOD_MS) == pdTRUE);
    bool moistureUpdated = (xQueueReceive(doUmid, &moisture, 100 / portTICK_PERIOD_MS) == pdTRUE);

    if (pageCopy == 0) {

      display.setCursor(0, 0);
      display.print("Umid: ");  display.print(umid);      display.print(" %");
      display.setCursor(0, 10);
      display.print("Temp: ");  display.print(temp);      display.print(" C");
      display.setCursor(0, 20);
      display.print("Light: "); display.print(lightLevel);display.print(" %");
      display.setCursor(0, 30);
      display.print("Soil: ");  display.print(moisture);  display.print(" %");
    } else {

      display.setCursor(0, 0);
      display.print("Mode: ");  display.print(modeCopy ? "Manual" : "Auto");
      display.setCursor(0, 10);
      display.print("Fan: ");   display.print(fanCopy   ? "ON" : "OFF");
      display.setCursor(0, 20);
      display.print("Pump: ");  display.print(pumpCopy  ? "ON" : "OFF");
      display.setCursor(0, 30);
      display.print("Light: "); display.print(lightCopy ? "ON" : "OFF");
    }

    display.display();
    xSemaphoreGive(displayMutex);
  }
}

void provisioningTask(void *pvParameters) {
  while (true) {
    // Kiểm tra nút provisioning trên gpio_0
    if (digitalRead(gpio_0) == LOW) {
      delay(100);
      int startTime = millis();
      while (digitalRead(gpio_0) == LOW) {
        delay(50);
      }
      int endTime = millis();
      // Nhấn giữ >10s => factory reset
      if ((endTime - startTime) > 10000) {
        Serial.println("[Provision] Factory Reset");
        RMakerFactoryReset(2);
      } 
      // Nhấn giữ >3s => Wi-Fi reset
      else if ((endTime - startTime) > 3000) {
        Serial.println("[Provision] Wi-Fi Reset");
        RMakerWiFiReset(2);
      } 
      // Bấm ngắn => Không làm gì (theo code gốc)
      else {
        Serial.println("[Provision] Short press - no action here");
      }
    }
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

void sensorTimerCallback(TimerHandle_t xTimer) {
  float h = dht.readHumidity();
  float t = dht.readTemperature();
  int adcValue = analogRead(LDR_PIN);
  float lightLevel = (4095 - adcValue) / 4095.0 * 100.0;
  int analogValue = analogRead(ANALOG_PIN);
  float moisturePercent = map(analogValue, DRY_VALUE, WET_VALUE, 0, 100);
  moisturePercent = constrain(moisturePercent, 0, 100);

  Serial.print("Humidity: "); Serial.print(h); Serial.println(" %");
  Serial.print("Temperature: "); Serial.print(t); Serial.println(" C");
  Serial.print("Light Level: "); Serial.print(lightLevel); Serial.println(" %");
  Serial.print("Soil Moisture: "); Serial.print(moisturePercent); Serial.println(" %");

  if (isnan(h) || isnan(t)) {
    Serial.println("Failed to read from DHT sensor!");
  } else {
    xQueueOverwrite(umidade, &h);
    xQueueOverwrite(temperatura, &t);
    if (sensor_device != NULL && xSemaphoreTake(rainmakerMutex, 100)) {
      sensor_device->updateAndReportParam("Temperature", t);
      sensor_device->updateAndReportParam("Humidity", h);
      xSemaphoreGive(rainmakerMutex);
    }
  }

  xQueueOverwrite(anhSang, &lightLevel);
  xQueueOverwrite(doUmid, &moisturePercent);
  if (sensor_device != NULL && xSemaphoreTake(rainmakerMutex, 100)) {
    sensor_device->updateAndReportParam("LightLevel", lightLevel);
    sensor_device->updateAndReportParam("SoilMoisture", moisturePercent);
    xSemaphoreGive(rainmakerMutex);
  }
}

void IRAM_ATTR buttonLightISR() {
  int button = 1; // Mã cho nút đèn
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  xQueueSendToBackFromISR(buttonQueue, &button, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void IRAM_ATTR buttonFanISR() {
  int button = 2; // Mã cho nút quạt
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  xQueueSendToBackFromISR(buttonQueue, &button, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void IRAM_ATTR buttonPumpISR() {
  int button = 3; // Mã cho nút máy bơm
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  xQueueSendToBackFromISR(buttonQueue, &button, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void IRAM_ATTR buttonModeISR() {
  int button = 4; // Mã cho nút chế độ
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  xQueueSendToBackFromISR(buttonQueue, &button, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void IRAM_ATTR buttonPageISR() {
  int button = 5; // Mã cho nút chuyển trang
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  xQueueSendToBackFromISR(buttonQueue, &button, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
/*********************************************************
   setup() - Khởi tạo OLED, queue, task, RainMaker...
 *********************************************************/
void setup() {
  Serial.begin(115200);

  // OLED
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 allocation failed"));
    for(;;);
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);

  // DHT
  dht.begin();

  // Khởi tạo Queue
  umidade    = xQueueCreate(1, sizeof(float));
  temperatura= xQueueCreate(1, sizeof(float));
  anhSang    = xQueueCreate(1, sizeof(float));
  doUmid = xQueueCreate(1, sizeof(float));
  

  // Pin Relay
  pinMode(RELAY_LIGHT, OUTPUT);
  pinMode(RELAY_FAN,   OUTPUT);
  pinMode(RELAY_PUMP,  OUTPUT);

  // Pin Button
  pinMode(BUTTON_LIGHT, INPUT_PULLUP);
  pinMode(BUTTON_FAN,   INPUT_PULLUP);
  pinMode(BUTTON_PUMP,  INPUT_PULLUP);
  pinMode(BUTTON_MODE,  INPUT_PULLUP);
  pinMode(BUTTON_PAGE,  INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(BUTTON_LIGHT), buttonLightISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(BUTTON_FAN), buttonFanISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PUMP), buttonPumpISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(BUTTON_MODE), buttonModeISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PAGE), buttonPageISR, FALLING);

  // Pin cho provisioning
  pinMode(gpio_0, INPUT_PULLUP);

  stateMutex = xSemaphoreCreateMutex();
  rainmakerMutex = xSemaphoreCreateMutex();
  displayMutex = xSemaphoreCreateMutex();
  if (stateMutex == NULL || rainmakerMutex == NULL || displayMutex == NULL) {
    Serial.println("Failed to create mutexes");
    while (true);
  }
  buttonQueue = xQueueCreate(10, sizeof(int)); // Queue chứa 10 phần tử, mỗi phần tử là một int
  if (buttonQueue == NULL) {
    Serial.println("Failed to create button queue");
    while (true);
  }
    // Tạo các task
  sensorTimer = xTimerCreate("SensorTimer", pdMS_TO_TICKS(2000), pdTRUE, (void *)0, sensorTimerCallback);
  if (sensorTimer != NULL) {
    xTimerStart(sensorTimer, 0);
  } else {
    Serial.println("Failed to create sensor timer");
  }
  lcdTimer = xTimerCreate("LCDTimer", pdMS_TO_TICKS(1000), pdTRUE, (void*)0, printLCDCallback);
  if (lcdTimer != NULL) {
    xTimerStart(lcdTimer, 0);
  }
  xTaskCreate(controlDevices,  "Điều khiển",    2048, NULL, 3, NULL);
  xTaskCreate(buttonHandlerTask, "Nút nhấn", 4096, NULL, 1, NULL);
  xTaskCreate(provisioningTask, "ProvisioningTask", 2048, NULL, 2, NULL);


  /********************************************************
     Phần khởi tạo RainMaker
  ********************************************************/
  // Khởi tạo Node RainMaker
  Node my_node = RMaker.initNode("ESP RainMaker Node");
  
  // Tạo thiết bị Light
  light_device = new Device("Light", "esp.device.light", nullptr);
  light_device->addNameParam();
  light_device->addPowerParam(false); 
  light_device->assignPrimaryParam(light_device->getParamByName(ESP_RMAKER_DEF_POWER_NAME));
  light_device->addCb(write_callback);
  my_node.addDevice(*light_device);

  // Tạo thiết bị Fan
  fan_device = new Device("Fan", "esp.device.fan", nullptr);
  fan_device->addNameParam();
  fan_device->addPowerParam(false);
  fan_device->assignPrimaryParam(fan_device->getParamByName(ESP_RMAKER_DEF_POWER_NAME));
  fan_device->addCb(write_callback);
  my_node.addDevice(*fan_device);

  // Tạo thiết bị Pump
  pump_device = new Device("Pump", "esp.device.pump", nullptr);
  pump_device->addNameParam();
  pump_device->addPowerParam(false);
  pump_device->assignPrimaryParam(pump_device->getParamByName(ESP_RMAKER_DEF_POWER_NAME));
  pump_device->addCb(write_callback);
  my_node.addDevice(*pump_device);

  // Tạo thiết bị Auto
  auto_device = new Device("Auto", "esp.device.switch", nullptr);
  auto_device->addNameParam();
  auto_device->addPowerParam(false); // Mặc định là tắt
  auto_device->assignPrimaryParam(auto_device->getParamByName(ESP_RMAKER_DEF_POWER_NAME));
  auto_device->addCb(write_callback);
  my_node.addDevice(*auto_device);

  // Tạo thiết bị Sensors
  sensor_device = new Device("Sensors", "esp.device.sensors", nullptr);
  sensor_device->addNameParam();
  
  // Khởi tạo các giá trị param_val_t và thêm tham số với properties
  param_val_t temp_val;
  temp_val.type = RMAKER_VAL_TYPE_FLOAT;  // Đã sửa từ ESP_RMAKER_VAL_TYPE_FLOAT
  temp_val.val.f = 0.0f;

  param_val_t hum_val;
  hum_val.type = RMAKER_VAL_TYPE_FLOAT;   // Đã sửa từ ESP_RMAKER_VAL_TYPE_FLOAT
  hum_val.val.f = 0.0f;

  param_val_t light_val;
  light_val.type = RMAKER_VAL_TYPE_FLOAT; // Đã sửa từ ESP_RMAKER_VAL_TYPE_FLOAT
  light_val.val.f = 0.0f;

  param_val_t soil_val;
  soil_val.type = RMAKER_VAL_TYPE_FLOAT;
  soil_val.val.f = 0.0f;

  // Thêm tham số Temperature
  Param temp_param("Temperature", "esp.param.temperature", temp_val, PROP_FLAG_READ);
  sensor_device->addParam(temp_param);

  // Thêm tham số Humidity
  Param hum_param("Humidity", "esp.param.humidity", hum_val, PROP_FLAG_READ);
  sensor_device->addParam(hum_param);

  // Thêm tham số LightLevel
  Param light_param("LightLevel", "esp.param.brightness", light_val, PROP_FLAG_READ);
  sensor_device->addParam(light_param);

  Param soil_param("SoilMoisture", "esp.param.humidity", soil_val, PROP_FLAG_READ);
  sensor_device->addParam(soil_param);
  
  my_node.addDevice(*sensor_device);

  // Các tính năng tùy chọn
  RMaker.enableOTA(OTA_USING_TOPICS);
  RMaker.enableTZService();
  RMaker.enableSchedule();
  RMaker.enableScenes();

  // Bắt đầu RainMaker
  RMaker.start();

  // Bắt sự kiện provisioning
  WiFi.onEvent(sysProvEvent);

  // Bắt đầu provisioning
#if CONFIG_IDF_TARGET_ESP32S2
  WiFiProv.beginProvision(NETWORK_PROV_SCHEME_SOFTAP, 
                          NETWORK_PROV_SCHEME_HANDLER_NONE, 
                          NETWORK_PROV_SECURITY_1, pop, service_name);
#else
  WiFiProv.beginProvision(NETWORK_PROV_SCHEME_BLE, 
                          NETWORK_PROV_SCHEME_HANDLER_FREE_BTDM, 
                          NETWORK_PROV_SECURITY_1, pop, service_name);
#endif
}

void loop() {
}