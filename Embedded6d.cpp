// Daniel and Kaleb
// Embedded Systems
// Project Deliverable: Automated House

#include <Arduino.h>
#include <ezButton.h>
#include <ESP32Servo.h>
#include <Adafruit_SHT31.h>
#include <Adafruit_SSD1306.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Time.h>
#include <Wire.h>
#include <FS.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <WiFi.h>
#include <time.h>
#include <SD.h>

#define ADC_VREF       3.3  // 3.3V
#define ADC_RESOLUTION 4095.0
#define DEBOUNCE_TIME  50    // Time in milliseconds to debounce button presses
#define INDOOR_SWITCH  14    // Pin number for the indoor switch
#define OUTDOOR_BUTTON 26    // Pin number for the outdoor button
#define INDOOR_LED     32    // Pin number for the indoor LED
#define OUTDOOR_LED    15    // Pin number for the outdoor LED
#define HALL_SENSOR_PIN    34    // Pin number for the magnetic hall effect sensor
#define BUZZER         33    // Pin number for the buzzer
#define LONG_PRESS_TIME 1000 // Time in milliseconds for a long press
#define MESSAGE_LENGTH 50    // Maximum length of message strings
#define FILTER_LEN  15
#define LIGHT_SENSOR_PIN 36  // ESP32 pin GIOP36 (ADC0)
#define INDOOR_IR 25        
#define OUTDOOR_IR 35
#define servoPin 2
#define LIGHT_THRESHOLD 1000 // Define threshold for darkness
#define ALARM_TIMEOUT_MS 10000  // 10 seconds
#define BEEP_INTERVAL_MS 1000    // 1 second for beep intervals
#define POLLING_MS       1000
#define SDA_PIN 21
#define SCL_PIN 22
#define SCREEN_WIDTH 128 // OLED width, in pixels
#define SCREEN_HEIGHT 64 // OLED height, in pixels
#define OLED_I2C_ADDRESS 0x3C // Replace 0x3C with the detected address if different
#define SD_CS_PIN 5
#define HALL_SENSOR_THRESHOLD 1500 

Adafruit_SHT31 sht31 = Adafruit_SHT31();  // Create an instance for the SHT31 sensor
File logFile;
LiquidCrystal_I2C lcd(0x27, 16, 2);  // LCD with address 0x27, 16 columns, 2 rows
Adafruit_SSD1306 oled(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire); // -1 means no reset pin


bool doorState = true; // Initialize the door state (true = opened)
char alarmStateText[MESSAGE_LENGTH] = "Inactive"; // Initial state of the alarm
char garageStateText[MESSAGE_LENGTH] = "Closed"; // Initialize the garage state

// Enumeration for different message types
typedef enum {
    MESSAGE_OUTDOOR,
    MESSAGE_INDOOR,
    MESSAGE_DOOR,
    MESSAGE_ALARM,
    MESSAGE_DELAY,
    MESSAGE_LIGHT_SENSOR
} messageType_t;

// Enumeration for different alarm event types
typedef enum {
    ALARM_EVENT_LONGPRESS,
    ALARM_EVENT_DOOR
} alarmEventType_t;

// Implemenation of Garage door tasks
typedef enum{
  OPENING,
  CLOSING,
  OPENED,
  CLOSED
}garageState_t;

// Structure to hold message details
typedef struct {
  char text[MESSAGE_LENGTH];    // Message text
  messageType_t type;           // Type of message
} Message;

// Global queue variables for different tasks
QueueHandle_t alarmQueue;
QueueHandle_t buttonQueue;
QueueHandle_t switchQueue;
QueueHandle_t messageQueue;
QueueHandle_t lightSensorQueue;
QueueHandle_t readINSensor;
QueueHandle_t readOUTSensor;
QueueHandle_t indoorSensorQueue;
QueueHandle_t outdoorSensorQueue;
TaskHandle_t toneTaskHandle;
TimerHandle_t intruderBeepTimer;
TimerHandle_t intruderNoBeepTimer;
TimerHandle_t alarmTimeoutTimer;
TimerHandle_t lightPollingTimer;
QueueHandle_t sdQueue;
TaskHandle_t sdCardLoggerHandle;
TaskHandle_t envMonitorHandle;


// Function prototypes for the tasks
void checkButton(void *parameter);
void checkDoor(void *parameter);
void checkSwitch(void *parameter);
void toggleIndoorLED(void *parameter);
void toggleOutdoorLED(void *parameter);
void toneTask(void *pvParameters);
void checkAlarm(void *parameter);
void printMessages(void *parameter);
void printDelay(void *parameter);
void displayTemperatureHumidity(void *parameter);
uint32_t readADC_Avg_temp(int ADC_Raw);
uint32_t readADC_Avg_light(int ADC_Raw);
void readIndoorSensorTask(void *pvParameters);
void readOutdoorSensorTask(void *pvParameters);
void triggerIndoorPresenceISR();
void triggerOutdoorPresenceISR();
void garageDoorTask(void *parameter);
void intruderBeepCallback(TimerHandle_t intruderBeepTimer);
void intruderNoBeepCallback(TimerHandle_t intruderNoBeepTimer);
void alarmTimeoutCallback(TimerHandle_t alarmTimeoutTimer);
void lightPollingCallback(TimerHandle_t lightPollingTimer);
void updateOLED(bool doorState, const char* alarmState, const char* garageState);
void sdCardLoggerTask(void* pvParameters);
void environmentMonitorTask(void* pvParameters);

// WiFi credentials
const char* ssid = "iPhone (4)";
const char* password = "Pianist1234";

// Time-related variables
const char* ntpServer = "pool.ntp.org";
const long gmtOffset_sec = 0;
const int daylightOffset_sec = 3600;

// Function to get current time as a string
String getCurrentTime() {
    struct tm timeinfo;
    if (!getLocalTime(&timeinfo)) {
        return "N/A";
    }
    char timeStr[20];
    strftime(timeStr, sizeof(timeStr), "%Y-%m-%d %H:%M:%S", &timeinfo);
    return String(timeStr);
}


void setup() {
Serial.begin(9600);

    // Connect to Wi-Fi
    Serial.println("Connecting to Wi-Fi...");
    WiFi.begin(ssid, password);
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
    }
    Serial.println("\nWiFi connected.");

    // Initialize NTP and fetch time
    configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
    // printLocalTime();

    // Disconnect Wi-Fi (optional if no longer needed)
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);

    // Create queues for inter-task communication
  buttonQueue  = xQueueCreate(5, sizeof(bool));
  switchQueue  = xQueueCreate(5, sizeof(bool));
  alarmQueue   = xQueueCreate(5, sizeof(alarmEventType_t));
  messageQueue = xQueueCreate(10, sizeof(Message));
  lightSensorQueue = xQueueCreate(10, sizeof(bool));
  readINSensor = xQueueCreate(5, sizeof(bool));
  readOUTSensor = xQueueCreate(5, sizeof(bool));
  indoorSensorQueue = xQueueCreate(5, sizeof(bool));
  outdoorSensorQueue = xQueueCreate(5, sizeof(bool));
  sdQueue = xQueueCreate(10, sizeof(char[MESSAGE_LENGTH]));

  // Set up ADC for TMP36 sensor
  analogSetAttenuation(ADC_11db);
  pinMode(INDOOR_LED, OUTPUT);
  pinMode(OUTDOOR_LED, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  pinMode(LIGHT_SENSOR_PIN, INPUT);
  pinMode(INDOOR_IR, INPUT_PULLUP);
  pinMode(OUTDOOR_IR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(INDOOR_IR), triggerIndoorPresenceISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(OUTDOOR_IR), triggerOutdoorPresenceISR, CHANGE);

  // Initialize I2C with custom SDA and SCL pins
  Wire.begin(SDA_PIN, SCL_PIN); // Set SDA to GPIO 21 and SCL to GPIO 22

  // Initialize SHT31 sensor
    if (!sht31.begin(0x44)) {
        Serial.println("SHT31 not found!");
        while (true);
    }

    // Initialize SD card
    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("SD card initialization failed!");
        while (true);
    }
    logFile = SD.open("/log.txt", FILE_APPEND);
    if (!logFile) {
        Serial.println("Failed to open log file!");
        while (true);
    }
    Serial.println("SD card initialized.");
 
  // Initialize LCD
  lcd.begin(16, 2);  // Initialize the LCD (16 columns, 2 rows)
  lcd.setBacklight(1); // Turn on the backlight
  lcd.print("Initializing...");

  // Initialize SHT31-D sensor
  if (!sht31.begin(0x44)) {
    lcd.clear();
    lcd.print("SHT31 not found!");
    while (1);  // Halt if sensor is not found
  }



  // Create tasks with varying priorities
  xTaskCreate(checkButton, "Check Button", 2000, NULL, 1, NULL);
  xTaskCreate(checkSwitch, "Check Switch", 1000, NULL, 1, NULL);
  xTaskCreate(toggleIndoorLED, "Toggle Indoor LED", 1000, NULL, 2, NULL);
  xTaskCreate(toggleOutdoorLED, "Toggle Outdoor LED", 1000, NULL, 2, NULL);
  xTaskCreate(checkDoor, "Check Door", 2000, NULL, 2, NULL);
  xTaskCreate(checkAlarm, "Check Alarm", 2000, NULL, 3, NULL);
  xTaskCreate(toneTask, "Buzzer", 1000, NULL, 3, &toneTaskHandle);
  xTaskCreate(printMessages, "Print Messages", 2000, NULL, 2, NULL);
  xTaskCreate(printDelay, "Print Delay", 1000, NULL, 2, NULL);
  xTaskCreate(readIndoorSensorTask, "readIndoorSensorTask", 1000, NULL, 1, NULL);
  xTaskCreate(readOutdoorSensorTask, "readOutdoorSensorTask", 1000, NULL, 1, NULL);
  xTaskCreate(garageDoorTask, "GarageDoorTask", 2048, NULL, 3, NULL); // Create task
  xTaskCreate(displayTemperatureHumidity, "Display Temp and Humidity", 2048, NULL, 1, NULL);
  xTaskCreatePinnedToCore(sdCardLoggerTask,"sdCardLoggerTask", 4096, NULL, 2, &sdCardLoggerHandle, 0);
  xTaskCreatePinnedToCore(environmentMonitorTask,"environmentMonitorTask", 2048, NULL, 1, &envMonitorHandle, 1);
  intruderBeepTimer = xTimerCreate("Intruder Beep Timer", pdMS_TO_TICKS(BEEP_INTERVAL_MS), pdTRUE, (void*) 0, intruderBeepCallback);
  intruderNoBeepTimer = xTimerCreate("Intruder Beep Timer", pdMS_TO_TICKS(BEEP_INTERVAL_MS), pdTRUE, (void*) 0, intruderNoBeepCallback);
  alarmTimeoutTimer = xTimerCreate("Alarm Timeout Timer", pdMS_TO_TICKS(ALARM_TIMEOUT_MS), pdFALSE, (void*) 0, alarmTimeoutCallback);
  lightPollingTimer = xTimerCreate("lightPollingTimer", pdMS_TO_TICKS(POLLING_MS), pdTRUE, (void*) 0, lightPollingCallback);
  xTimerStart(lightPollingTimer, 0);

  if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS)) {
    Serial.println("OLED not found");
    while (true); // Halt if OLED initialization fails
}
oled.clearDisplay();
oled.setTextSize(1);
oled.setTextColor(WHITE);
oled.setCursor(0, 0);
oled.print("System Initializing...");
oled.display();
delay(2000); // Show initial message for 2 seconds

    // Set initial door state on OLED
    updateOLED(doorState, alarmStateText, garageStateText);
}

void loop() {
  vTaskDelete(NULL); // Delete setup and loop tasks since they are not needed
}

// Function to append data to SD card
void logToSD(const String& data) {
    if (!logFile) {
        logFile = SD.open("/log.txt", FILE_APPEND);
        if (!logFile) {
            Serial.println("Failed to open log file!");
            return;
        }
    }
    logFile.println(data);
    logFile.flush();
}

// SD Card Logger Task
void sdCardLoggerTask(void* parameter) {
    char logMessage[MESSAGE_LENGTH];
    while (true) {
        if (xQueueReceive(sdQueue, &logMessage, portMAX_DELAY)) {
            String logEntry = getCurrentTime() + " - " + logMessage;
            logToSD(logEntry);
            Serial.println(logEntry); // Optional: print to Serial
        }
    }
}

// Environmental Monitor Task
void environmentMonitorTask(void* parameter) {
    char logMessage[MESSAGE_LENGTH];
    while (true) {
        float temperature = sht31.readTemperature();
        float humidity = sht31.readHumidity();
        if (!isnan(temperature) && !isnan(humidity)) {
            snprintf(logMessage, MESSAGE_LENGTH, "Temp: %.2f C, Humidity: %.2f%%", temperature, humidity);
            xQueueSend(sdQueue, &logMessage, portMAX_DELAY);
        } else {
            snprintf(logMessage, MESSAGE_LENGTH, "Error reading from SHT31 sensor");
            xQueueSend(sdQueue, &logMessage, portMAX_DELAY);
        }
        vTaskDelay(pdMS_TO_TICKS(60000)); // Delay 1 minute
    }
}

void updateOLED(bool doorState, const char* alarmState, const char* garageState) {
    oled.clearDisplay(); // Clear the OLED screen

    oled.setCursor(0, 0);
    oled.print("Door: ");
    oled.print(doorState ? "Open" : "Closed");

    oled.setCursor(0, 10);
    oled.print("Alarm: ");
    oled.print(alarmState);

    oled.setCursor(0, 20);
    oled.print("Garage: ");
    oled.print(garageState);

    oled.display(); // Update the screen with new content
}

void displayTemperatureHumidity(void *parameters) {
    while (true) { // Keep the task running
        float temperatureC = sht31.readTemperature();
        float humidity = sht31.readHumidity();

        if (isnan(temperatureC) || isnan(humidity)) {
            lcd.clear();
            lcd.print("Sensor Error");
            vTaskDelay(pdMS_TO_TICKS(5000)); // Retry after 5 seconds
            continue; // Restart the loop
        }

        float temperatureF = (temperatureC * 9.0 / 5.0) + 32;

        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print("Temp: ");
        lcd.print(temperatureF); // Fahrenheit
        lcd.print(" F");

        lcd.setCursor(0, 1);
        lcd.print("Humidity: ");
        lcd.print(humidity);
        lcd.print(" %");

        vTaskDelay(pdMS_TO_TICKS(20000)); // Wait 20 seconds
    }
}

// Function to initialize the SHT31-D sensor and LCD
void initializeSensorsAndDisplay() {
  // Initialize LCD display
  lcd.begin(16, 2);  // 16x2 LCD
  lcd.print("Initializing...");
  delay(2000);
  lcd.clear();

  // Initialize SHT31-D sensor
  if (!sht31.begin(0x44)) {
    lcd.print("SHT31 not found");
    while (1); // Stop if the sensor is not found
  }

  // Set up the LCD display
  lcd.setCursor(0, 0);
  lcd.print("Temp & Humidity:");
}

// Function to read temperature and humidity from the SHT31-D sensor
void readTemperatureAndHumidity() {
  // Read temperature and humidity
  float temperature = sht31.readTemperature();
  float humidity = sht31.readHumidity();

  // Check if readings are valid
  if (isnan(temperature) || isnan(humidity)) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Sensor Error");
  } else {
    // Display temperature and humidity on LCD
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Temp: ");
    lcd.print(temperature);
    lcd.print(" C");

    lcd.setCursor(0, 1);
    lcd.print("Humidity: ");
    lcd.print(humidity);
    lcd.print(" %");
  }
}

// Garage door task implementation
void garageDoorTask(void *parameter) {
  garageState_t garageState = CLOSED;
  bool garageFull = true;   // Indoor sensor state: true = no object
  bool garageEmpty = true;  // Outdoor sensor state: true = no object
  bool previousGarageFull = true;
  bool previousGarageEmpty = true;
  const TickType_t timeout = pdMS_TO_TICKS(5000); // 5-second timeout for opening/closing
  TickType_t startTime; // Variable to hold the tick count when a transition starts

  Servo servo1;
  servo1.attach(servoPin); // Attach servo to the specified pin
  servo1.write(0);         // Ensure door is closed at initialization

  while (1) {
    // Check sensor queues only if there are messages waiting
    if (uxQueueMessagesWaiting(indoorSensorQueue) > 0) {
      xQueueReceive(indoorSensorQueue, &garageFull, 0);
    }
    if (uxQueueMessagesWaiting(outdoorSensorQueue) > 0) {
      xQueueReceive(outdoorSensorQueue, &garageEmpty, 0);
    }

    switch (garageState) {
    case CLOSED:
        if (!garageEmpty && previousGarageEmpty) { // Outdoor sensor detects a new object
            garageState = OPENING;
            snprintf(garageStateText, MESSAGE_LENGTH, "Opening");
            servo1.write(180); // Start opening
            Serial.println("Garage Door: Opening...");
            startTime = xTaskGetTickCount(); // Record the time the door started opening
        } else {
            snprintf(garageStateText, MESSAGE_LENGTH, "Closed");
        }
        break;

    case OPENING:
        if (servo1.read() == 180) {  // Servo fully opened
            garageState = OPENED;
            snprintf(garageStateText, MESSAGE_LENGTH, "Opened");
            Serial.println("Garage Door: Fully Opened.");
        } else if ((xTaskGetTickCount() - startTime) > timeout) {
            garageState = OPENED;
            snprintf(garageStateText, MESSAGE_LENGTH, "Opened");
            Serial.println("Garage Door: Opening timeout, assuming door is open.");
        }
        break;

    case OPENED:
        if (!garageFull && previousGarageFull) { // Indoor sensor detects a new object
            garageState = CLOSING;
            snprintf(garageStateText, MESSAGE_LENGTH, "Closing");
            servo1.write(0); // Start closing
            Serial.println("Garage Door: Closing...");
            startTime = xTaskGetTickCount(); // Record the time the door started closing
        } else {
            snprintf(garageStateText, MESSAGE_LENGTH, "Opened");
        }
        break;

    case CLOSING:
        if (servo1.read() == 0) {  // Servo fully closed
            garageState = CLOSED;
            snprintf(garageStateText, MESSAGE_LENGTH, "Closed");
            Serial.println("Garage Door: Fully Closed.");
        } else if ((xTaskGetTickCount() - startTime) > timeout) {
            garageState = CLOSED;
            snprintf(garageStateText, MESSAGE_LENGTH, "Closed");
            Serial.println("Garage Door: Closing timeout, assuming door is closed.");
        } else {
            snprintf(garageStateText, MESSAGE_LENGTH, "Closing");
        }
        break;

    default:
        garageState = CLOSED;
        snprintf(garageStateText, MESSAGE_LENGTH, "Closed");
        break;
    }

    // Update previous states
    previousGarageFull = garageFull;
    previousGarageEmpty = garageEmpty;

    // Small delay for task stability
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// Read Indoor Sensor Task
void readIndoorSensorTask(void *pvParameters) {
  bool receivedIndoorState = true; // Initialize to "no object detected"
  for (;;) {
    xQueueReceive(readINSensor, &receivedIndoorState, portMAX_DELAY);
    xQueueSend(indoorSensorQueue, &receivedIndoorState, portMAX_DELAY); // Replaced xQueueOverwrite with xQueueSend
    if (!receivedIndoorState) {
      Serial.println("Indoor Sensor: Object detected");
    } else {
      Serial.println("Indoor Sensor: No object detected");
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

// Read Outdoor Sensor Task
void readOutdoorSensorTask(void *pvParameters) {
  bool receivedOutdoorState = true; // Initialize to "no object detected"
  for (;;) {
    xQueueReceive(readOUTSensor, &receivedOutdoorState, portMAX_DELAY);
    xQueueSend(outdoorSensorQueue, &receivedOutdoorState, portMAX_DELAY); // Replaced xQueueOverwrite with xQueueSend
    if (!receivedOutdoorState) {
      Serial.println("Outdoor Sensor: Object detected");
    } else {
      Serial.println("Outdoor Sensor: No object detected");
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

// Sends data to Indoor Sensor Task
void triggerIndoorPresenceISR() {
  bool indoorState = digitalRead(INDOOR_IR);
  BaseType_t In = pdFALSE;
  xQueueSendFromISR(readINSensor, &indoorState, &In);
  if (In == pdTRUE) {
    portYIELD_FROM_ISR();
  }
}

// Sends data to Outdoor Sensor Task
void triggerOutdoorPresenceISR() {
  bool outdoorState = digitalRead(OUTDOOR_IR);
  BaseType_t Out = pdFALSE;
  xQueueSendFromISR(readOUTSensor, &outdoorState, &Out);
  if (Out == pdTRUE) {
    portYIELD_FROM_ISR();
  }
}



uint32_t readADC_Avg_light(int ADC_Raw)
{
  int i = 0;
  uint32_t Sum = 0;
  static uint32_t AN_Pot1_Buffer[FILTER_LEN] = {0};
static int AN_Pot1_i = 0;
  AN_Pot1_Buffer[AN_Pot1_i++] = ADC_Raw;
  if(AN_Pot1_i == FILTER_LEN)
  {
    AN_Pot1_i = 0;
  }
  for(i=0; i<FILTER_LEN; i++)
  {
    Sum += AN_Pot1_Buffer[i];
  }
  return (Sum/FILTER_LEN);
}

uint32_t readADC_Avg_temp(int ADC_Raw)
{
  int i = 0;
  uint32_t Sum = 0;
  static uint32_t AN_Pot1_Buffer[FILTER_LEN] = {0};
static int AN_Pot1_i = 0;
  AN_Pot1_Buffer[AN_Pot1_i++] = ADC_Raw;
  if(AN_Pot1_i == FILTER_LEN)
  {
    AN_Pot1_i = 0;
  }
  for(i=0; i<FILTER_LEN; i++)
  {
    Sum += AN_Pot1_Buffer[i];
  }
  return (Sum/FILTER_LEN);
}

uint32_t readADC_Avg_temp(int ADC_Raw)
{
  int i = 0;
  uint32_t Sum = 0;
  static uint32_t AN_Pot1_Buffer[FILTER_LEN] = {0};
static int AN_Pot1_i = 0;
  AN_Pot1_Buffer[AN_Pot1_i++] = ADC_Raw;
  if(AN_Pot1_i == FILTER_LEN)
  {
    AN_Pot1_i = 0;
  }
  for(i=0; i<FILTER_LEN; i++)
  {
    Sum += AN_Pot1_Buffer[i];
  }
  return (Sum/FILTER_LEN);
}

uint32_t readADC_Avg_temp(uint32_t currentReading) {
    static const int AVG_WINDOW_SIZE = 10; // Adjust as needed
    static uint32_t readings[AVG_WINDOW_SIZE] = {0};
    static int index = 0;
    static uint32_t total = 0;

    // Subtract the oldest value and add the new reading
    total -= readings[index];
    readings[index] = currentReading;
    total += readings[index];

    // Update the index
    index = (index + 1) % AVG_WINDOW_SIZE;

    // Return the average
    return total / AVG_WINDOW_SIZE;
}


void checkDoor(void *parameter) {
    bool previousDoorState = false; // Assume the door is initially closed
    bool currentDoorState = false;
    Message msg; // Message structure for door state messages
    alarmEventType_t doorEvent = ALARM_EVENT_DOOR; // Event type for door state change

    while (1) {
        // Read Hall sensor value (analog read)
        uint32_t hallSensorReading = analogRead(HALL_SENSOR_PIN);

        // Apply running average
        hallSensorReading = readADC_Avg_temp(hallSensorReading);

        // Compare the reading against the threshold to determine door state
        currentDoorState = hallSensorReading > HALL_SENSOR_THRESHOLD;

        if (currentDoorState != previousDoorState) {
            // If door state changes, send event and update message
            xQueueSend(alarmQueue, &doorEvent, portMAX_DELAY);
            snprintf(msg.text, MESSAGE_LENGTH, "Door: %s", currentDoorState ? "Open" : "Closed");
            msg.type = MESSAGE_DOOR;
            xQueueSend(messageQueue, &msg, 0);

            // Update the OLED display
            doorState = currentDoorState;
            updateOLED(doorState, alarmStateText, garageStateText);

            // Update previous state
            previousDoorState = currentDoorState;
        }

        // Short delay for task polling
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}


// Sends door state messages and flags to the queue
void checkDoor(void *parameter){
  ezButton hallEffectSensor(HALL_SENSOR_PIN); // Initialize hall effect sensor
  hallEffectSensor.setDebounceTime(DEBOUNCE_TIME); // Set debounce time
  bool doorState = !digitalRead(HALL_SENSOR_PIN); // Initial door state (open/closed)
  Message msg; // Message structure to hold the door state message
  snprintf(msg.text, MESSAGE_LENGTH, "Door: %s", doorState ? "Open" : "Closed"); // Create initial message
  msg.type = MESSAGE_DOOR; // Set message type
  xQueueSend(messageQueue, &msg, portMAX_DELAY); // Send initial message to queue
  alarmEventType_t doorEvent = ALARM_EVENT_DOOR; // Event type for door state change
  while (1) {
    hallEffectSensor.loop(); // Update hall effect sensor state
    if (hallEffectSensor.isPressed() || hallEffectSensor.isReleased()) {
      xQueueSend(alarmQueue, &doorEvent, portMAX_DELAY); // Send door event
      doorState = !doorState; // Toggle door state
      snprintf(msg.text, MESSAGE_LENGTH, "Door: %s", doorState ? "Open" : "Closed"); // Create message with new state
      xQueueSend(messageQueue, &msg, 0); // Send updated door state message
      updateOLED(doorState, alarmStateText, garageStateText);
    }
    vTaskDelay(pdMS_TO_TICKS(10)); // Short delay
  }
}

// Sends switch state messages and flags to the queue
void checkSwitch(void *parameter){
  ezButton switch1(INDOOR_SWITCH); // Initialize indoor switch
  switch1.setDebounceTime(DEBOUNCE_TIME); // Set debounce time
  bool switchState = digitalRead(INDOOR_SWITCH); // Initial switch state
  xQueueSend(switchQueue, &switchState, portMAX_DELAY); // Send initial switch state
  alarmEventType_t doorEvent = ALARM_EVENT_DOOR; // Event type for door state
  while (1) {
    switch1.loop(); // Update switch state
    if (switch1.isPressed() || switch1.isReleased()) {
      switchState = !switchState; // Toggle switch state
      xQueueSend(switchQueue, &switchState, portMAX_DELAY); // Send updated switch state
    }
    vTaskDelay(pdMS_TO_TICKS(10)); // Short delay
  }
}

// Toggles Indoor LED and sends messages to a queue
void toggleIndoorLED(void *parameter){
  pinMode(INDOOR_LED, OUTPUT); // Set LED pin as output
  bool switchState = false; // Variable to hold switch state
  xQueueReceive(switchQueue, &switchState, portMAX_DELAY); // Receive initial switch state
  digitalWrite(INDOOR_LED, switchState); // Set LED based on switch state
  Message msg; // Message structure to hold the state message
  snprintf(msg.text, MESSAGE_LENGTH, "Indoor light state: OFF"); // Create initial message
  msg.type = MESSAGE_INDOOR; // Set message type
  xQueueSend(messageQueue, &msg, portMAX_DELAY); // Send initial state message
  while (1) {
    xQueueReceive(switchQueue, &switchState, portMAX_DELAY); // Wait for switch state change
    digitalWrite(INDOOR_LED, switchState); // Update LED state
    snprintf(msg.text, MESSAGE_LENGTH, "Indoor light state: %s",
        switchState ? "ON" : "OFF"); // Create message with current state
    xQueueSend(messageQueue, &msg, 0); // Send updated state message
  }
}

// Toggles the state of the outdoor LED based on button presses
void toggleOutdoorLED(void *parameter) {
  pinMode(OUTDOOR_LED, OUTPUT); // Set the outdoor LED pin as an output
  bool outdoorLightState = false; // Variable to track the state of the outdoor light
  bool buttonPress;

  Message msg; // Create a message structure to hold state information
  snprintf(msg.text, MESSAGE_LENGTH, "Outdoor light state: OFF"); // Prepare the initial message
  msg.type = MESSAGE_OUTDOOR; // Set the message type
  xQueueSend(messageQueue, &msg, portMAX_DELAY); // Send the initial message to the queue

  while (1) {
    if (xQueueReceive(buttonQueue, &buttonPress, portMAX_DELAY)) { // Wait for a button press event
      outdoorLightState = !outdoorLightState; // Toggle the outdoor light state
      // digitalWrite(OUTDOOR_LED, outdoorLightState ? HIGH : LOW); // Update the LED state
      snprintf(msg.text, MESSAGE_LENGTH, "Outdoor light state: %s", outdoorLightState ? "ON" : "OFF");
      xQueueSend(messageQueue, &msg, 0); // Send updated state message to the queue
      xQueueOverwrite(lightSensorQueue, &outdoorLightState);
    }
    vTaskDelay(pdMS_TO_TICKS(10)); // Short delay to allow other tasks to run
  }
}

// Buzzes for 1 second and then is silent for 1 second
void toneTask(void *pvParameters) {
  vTaskSuspend(toneTaskHandle); // Immediately suspend the buzzer task
  pinMode(BUZZER, OUTPUT);
  while (1) {
    digitalWrite(BUZZER, HIGH); // Activate the buzzer
    vTaskDelay(pdMS_TO_TICKS(1000)); // Keep it on for 1 second
    digitalWrite(BUZZER, LOW); // Deactivate the buzzer
    vTaskDelay(pdMS_TO_TICKS(1000)); // Keep it off for 1 second
  }
}

void checkAlarm(void *parameter) {
  bool intruderDetected = false;

  typedef enum {
    ALARM_ACTIVE = 13,
    ALARM_INACTIVE = 27,
    ALARM_INTRUDER = 12
  } alarmState_t;

  pinMode(ALARM_INTRUDER, OUTPUT);
  pinMode(ALARM_INACTIVE, OUTPUT);
  pinMode(ALARM_ACTIVE, OUTPUT);

  digitalWrite(ALARM_INTRUDER, 0);
  digitalWrite(ALARM_ACTIVE, 0);
  digitalWrite(ALARM_INACTIVE, 1);

  bool doorState = !digitalRead(MAGNET_GPIO);
  Message msg;
  alarmState_t prevAlarmState = ALARM_INACTIVE;
  alarmState_t alarmState = ALARM_INACTIVE;
  alarmEventType_t alarmEvent;

  snprintf(msg.text, MESSAGE_LENGTH, "Alarm State: Inactive");
  msg.type = MESSAGE_ALARM;
  xQueueSend(messageQueue, &msg, portMAX_DELAY);

  bool longButton = false;
  while (1) {
    longButton = false;
    xQueueReceive(alarmQueue, &alarmEvent, portMAX_DELAY);

    if (alarmEvent == ALARM_EVENT_LONGPRESS) {
      longButton = true;
    } else if (alarmEvent == ALARM_EVENT_DOOR) {
        doorState = !doorState;
      }

  switch (alarmState) {
    case ALARM_ACTIVE:
      if (longButton) {
        alarmState = ALARM_INACTIVE;
      } else if (doorState) {
          alarmState = ALARM_INTRUDER;
          vTaskResume(toneTaskHandle);
        }
        break;

    case ALARM_INACTIVE:
      if (longButton) {
        alarmState = ALARM_ACTIVE;
        if (doorState) {
          alarmState = ALARM_INTRUDER;
          vTaskResume(toneTaskHandle);
        }
      }
      break;

    case ALARM_INTRUDER:
      if (longButton) {
        alarmState = ALARM_INACTIVE;
        vTaskSuspend(toneTaskHandle);
        digitalWrite(BUZZER, LOW);
      } else if (!doorState) {
          alarmState = ALARM_ACTIVE;
          vTaskSuspend(toneTaskHandle);
          digitalWrite(BUZZER, LOW);
        }
        break;

        default:
          alarmState = ALARM_INACTIVE;
  }

    if (alarmState != prevAlarmState) {
      digitalWrite(prevAlarmState, 0);
      digitalWrite(alarmState, 1);

      snprintf(msg.text, MESSAGE_LENGTH, "Alarm State: %s",
(alarmState == ALARM_ACTIVE) ? "Active" :
(alarmState == ALARM_INACTIVE) ? "Inactive" :
(alarmState == ALARM_INTRUDER) ? "Intruder" : "Unknown");
xQueueSend(messageQueue, &msg, 0);

snprintf(alarmStateText, MESSAGE_LENGTH, "%s",
(alarmState == ALARM_ACTIVE) ? "Active" :
(alarmState == ALARM_INACTIVE) ? "Inactive" :
(alarmState == ALARM_INTRUDER) ? "Intruder" : "Unknown");



      // Update OLED with door and alarm states
      updateOLED(doorState, alarmStateText, garageStateText);

      prevAlarmState = alarmState;
    }
  }
}

// Callback for intruder beep timer
void intruderBeepCallback(TimerHandle_t intruderBeepTimer){
  digitalWrite(BUZZER, HIGH);

  xTimerChangePeriod(intruderNoBeepTimer, pdMS_TO_TICKS(1000),0);
  xTimerStart(intruderNoBeepTimer,0);

}

void intruderNoBeepCallback(TimerHandle_t intruderNoBeepTimer){
  digitalWrite(BUZZER, LOW);
}

// Callback for alarm timeout timer
void alarmTimeoutCallback(TimerHandle_t alarmTimeoutTimer) {
  xTimerStop(intruderBeepTimer, 0);
  xTimerStop(intruderNoBeepTimer, 0);
}

void lightPollingCallback(TimerHandle_t lightPollingTimer) {
    int lightValue = analogRead(LIGHT_SENSOR_PIN);  // Read light sensor value
    bool isDark = lightValue < LIGHT_THRESHOLD;     // Determine if it's dark

    // Set the outdoor LED state
    digitalWrite(OUTDOOR_LED, isDark ? HIGH : LOW);

    // Send a message to the queue about the outdoor LED state
    Message outdoorMsg;
    snprintf(outdoorMsg.text, MESSAGE_LENGTH, "Outdoor light state: %s", isDark ? "ON" : "OFF");
    outdoorMsg.type = MESSAGE_OUTDOOR;
    xQueueSend(messageQueue, &outdoorMsg, portMAX_DELAY);
}



void printMessages(void *parameter) {
    Serial.begin(9600); // Initialize serial communication
    Message recentMessages[MESSAGE_DELAY + 1]; // Array to hold the most recent messages from each producer
    Message msg; // Message structure to hold incoming messages
    while (1) {
        xQueueReceive(messageQueue, &msg, portMAX_DELAY); // Receive a message from the queue
        recentMessages[msg.type] = msg; // Update the most recent message for the corresponding producer

        // If the message indicates a delay, print all recent messages
        if (msg.type == MESSAGE_DELAY) {
            for (int i = 0; i < MESSAGE_DELAY + 1; i++) {
                Serial.println(recentMessages[i].text); // Print each message to the serial monitor
            }
        }
    }
}


// Periodically sends a delay message to the message queue
void printDelay(void *parameter) {
  Message msg; // Message structure for delay message
  msg.type = MESSAGE_DELAY; // Set message type
  snprintf(msg.text, MESSAGE_LENGTH, ""); // Initialize message text
  while (1) {
    xQueueSend(messageQueue, &msg, portMAX_DELAY); // Send the delay message to the queue
    vTaskDelay(pdMS_TO_TICKS(10000)); // Wait for 10 seconds before sending the next delay message
  }
}