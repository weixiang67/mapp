#include <cstdlib>
#undef __ARM_FP

#include "DHT11.h"
#include "keypad.h"
#include "lcd.h"
#include "mbed.h"

#include <chrono>
using namespace std::chrono;

// Hardware Pins
AnalogIn soil_moisture(PB_0);
DigitalOut waterpump(PA_6);
DigitalOut LED(PA_7);
DigitalOut buzzer(PA_1);
PwmOut motor(PA_7);

// Define pins for ultrasonic sensor
DigitalOut Trig(PB_5);    // Trigger pin
InterruptIn Echo(PB_6);   // Echo pin
Timer echoTimer;          // Timer for pulse duration
Timeout echoTimeOutTimer; // Timeout timer

// Define pins for DHT11 & LDR
DHT11 dht11(PB_3);
AnalogIn ldrAnalog(PA_0);
DigitalIn ldrDigital(PD_2);

// Define pins for LED bar
BusOut displayBarPort(PC_7, PC_3, PC_6, PC_2, PC_5, PC_1, PC_4, PC_0);

// Wi-Fi
BufferedSerial esp(PC_10, PC_11, 115200); // ESP-01 TX, RX
BufferedSerial pc(USBTX, USBRX, 9600);    // USB Serial

// Constants
#define MOISTURE_THRESHOLD 50
#define WATER_low 5
#define WATER_standard 10
#define WATER_high 15
#define WAIT_TIME_US_1 20
#define ECHO_TIME_OUT 30
#define MAX_WATER_LEVEL 10.0f // Maximum water level distance (10 cm)
#define MIN_WATER_LEVEL 3.0f  // Minimum valid distance (3 cm)
#define PULSE_WIDTH_90_DEGREE 2400
#define PULSE_WIDTH_N_90_DEGREE 600

// Variables for distance measurement
float objDistance = 0.0f;
bool bDetectingObj = false;
bool bObjDetected = false;
bool bTimeOut = false;
unsigned int echoTime_Obj = 0;
int timer = 0;
int previousElapsedTime = 0;

Ticker timeCount;
// Function Declarations
float readMoisture();
int modeSelect(char key);
// Function sends message, position of the message(line 1, line 2),
// messageID for checking if the message should be rewritten (Reduces flicker on
// the LCD screen)
void displayMessage(const char *line, int pos, int msgID);
void lowIrrigationfunction();
void standardIrrigationfunction();
void highIrrigationfunction();
void manualIrrigationfunction();
void readanddisplay(int linkID, const char *request);
void increasetime();
void sendATCommand();

void increasetime() { timer++; }

// Function to calculate the LED pattern based on the distance
uint8_t calculateLEDPattern(float distance) {
  uint8_t pattern = 0;

  // Adjust the distance if it's less than 3 cm (to avoid timeout)
  if (distance < MIN_WATER_LEVEL) {
    distance = MIN_WATER_LEVEL;
  }

  // Switch case to adjust LED bar based on distance
  switch (static_cast<int>(distance)) {
  case 7:
    pattern = 0b11111110;
    break;
  case 8:
    pattern = 0b11111100;
    break;
  case 9:
    pattern = 0b11111000;
    break;
  case 10:
    pattern = 0b11110000;
    break;
  case 11:
    pattern = 0b11100000;
    break;
  case 12:
    pattern = 0b11000000;
    break;
  case 13:
    pattern = 0b10000000;
    break;
  case 14:
    pattern = 0b00000000; // No water, all LEDs off
    break;
  default:
    pattern = 0b00000000; // Default to off if out of range
    break;
  }

  return pattern;
}

void ISR_EchoTimeOut() {
  bTimeOut = true; // set echo time out flag to be true
}

void ISR_PC6_Echo_High(void) {
  if (bDetectingObj) {
    echoTimer.reset();
    echoTimeOutTimer.attach(&ISR_EchoTimeOut, 30ms);
  }
}

void ISR_PC6_Echo_Low(void) {
  if (bDetectingObj) {
    bObjDetected = true;
    bDetectingObj = false;
    echoTime_Obj =
        duration_cast<microseconds>(echoTimer.elapsed_time()).count();
    echoTimer.reset();
  }
}

// Improved sendATCommand (keeps basic behavior)
bool sendATCommand(const char *cmd, int timeout_ms = 2000) {
  // keep original behavior but ensure we flush input before sending
  char buf[512];
  int index = 0;

  // flush any pending bytes so previous leftovers don't pollute parsing
  char ch;
  while (esp.readable()) esp.read(&ch, 1);

  // Send command with CRLF
  esp.write(cmd, strlen(cmd));
  esp.write("\r\n", 2);

  Timer t;
  t.start();

  while (t.elapsed_time().count() < timeout_ms * 1000) {
    while (esp.readable()) {
      char c;
      esp.read(&c, 1);
      if (index < (int)(sizeof(buf) - 1)) {
        buf[index++] = c;
        buf[index] = '\0';
      } else {
        // Buffer overflow, reset to avoid junk
        index = 0;
        memset(buf, 0, sizeof(buf));
      }

      // Echo ESP response to PC
      pc.write(&c, 1);

      // Check for expected success responses anywhere in buffer
      if (strstr(buf, "\r\nOK\r\n") != NULL || strstr(buf, "ready") != NULL ||
          strstr(buf, "SEND OK") != NULL) {
        return true; // success
      }
      if (strstr(buf, "ERROR") != NULL || strstr(buf, "FAIL") != NULL ||
          strstr(buf, "CLOSED") != NULL) {
        return false; // failure
      }
    }
    thread_sleep_for(10); // small delay to prevent busy wait
  }
  // Timeout
  pc.write("\r\nTimeout waiting for response\r\n", 30);
  return false;
}

// Helper: send AT command and return response into outBuf (safe parsing)
bool sendATCommandExpect(const char *cmd, char *outBuf, size_t outBufSize, int timeout_ms = 2000) {
  // flush input
  char tmp;
  while (esp.readable()) esp.read(&tmp, 1);

  if (cmd && strlen(cmd) > 0) {
    esp.write(cmd, strlen(cmd));
    esp.write("\r\n", 2);
  }

  size_t idx = 0;
  Timer t; t.start();
  while (t.elapsed_time().count() < timeout_ms * 1000) {
    while (esp.readable()) {
      char c;
      esp.read(&c, 1);
      if (idx + 1 < outBufSize) {
        outBuf[idx++] = c;
        outBuf[idx] = '\0';
      } // otherwise drop extra bytes (outBuf limited)
      // echo to pc for debugging
      pc.write(&c, 1);
    }
    // small sleep
    thread_sleep_for(5);
  }
  // true if we captured any response
  return (idx > 0);
}

// Global variables
unsigned char key, outChar;
int currentState = 1;

int currentline1msg = 0, currentline2msg = 0;

char manualMode[] = "Mode: Manual";                     // Message 1
char lowIrrigationMode[] = "Irrigation: Low";           // Message 2
char standardIrrigationMode[] = "Irrigation: Standard"; // Message 3
char highIrrigationMode[] = "Irrigation: High";         // Message 4
char wateringMsg[] = "Watering...";                     // Message 5
char lowWaterMsg[] = "Manual Watering Req.";            // Message 6
char elapsedTimer[] = "Elapsed Time:   ";               // Message 7

int main() {

  lcd_init();
  lcd_Clear();
  pc.write("Initializing ESP-01...\r\n", 25);

if (!sendATCommand("AT", 2000)) {
  pc.write("Failed AT command\n", 18);
  // handle error
}
if (!sendATCommand("AT+CWMODE=1", 2000)) {
  pc.write("Failed CWMODE\n", 14);
  // handle error
}
if (!sendATCommand("AT+CWAUTOCONN=1", 2000)) {
  pc.write("Failed CWAUTOCONN\n", 18);
  // handle error
}
if (!sendATCommand("AT+RST", 7000)) {
  pc.write("Failed reset\n", 13);
  // handle error
}
thread_sleep_for(3000);  // still keep this pause after reset

if (!sendATCommand("AT+CWJAP=\"DESKTOP-6ATIU0E 9942\",\"92B6m/59\"", 8000)) {
  pc.write("Failed to join AP\n", 18);
  // handle error
}

if (!sendATCommand("AT+CIPMUX=1", 2000)) {
  pc.write("Failed CIPMUX\n", 14);
  // handle error
}

if (!sendATCommand("AT+CIPSERVER=0", 2000)) {
  pc.write("Failed CIPSERVER 0\n", 19);
  // handle error
}

if (!sendATCommand("AT+CIPSERVER=1,80", 2000)) {
  pc.write("Failed CIPSERVER 1\n", 19);
  // handle error
}

if (!sendATCommand("AT+CIFSR", 2000)) {
  pc.write("Failed CIFSR\n", 13);
  // handle error
}

pc.write("ESP-01 server running. Visit the IP shown above.\r\n", 53);

  char buf[512];

  lcd_init();

  int i;
  previousElapsedTime = timer;
  timer = 0;
  int isWatering = 0;
  char buffer[4];
  sprintf(buffer, "%3d", timer); // to hold 3-digit timer as string

  Echo.rise(&ISR_PC6_Echo_High);
  Echo.fall(&ISR_PC6_Echo_Low);
  echoTimer.start();

  waterpump = 1;                       // Water pump off
  displayMessage(manualMode, 0x80, 1); // Line 1
  // Step 1: Print "Elapsed Time:" only once
  displayMessage(elapsedTimer, 0xC0, 7);
  timeCount.attach(&increasetime, 1000ms);
  while (1) { // Main loop

    if (esp.readable()) { // Handle incoming HTTP request from ESP-01
      int len = esp.read(buf, sizeof(buf) - 1);
      if (len > 0) {
        buf[len] = '\0';
        pc.write("Received:\r\n", 11);
        pc.write(buf, len);

        char *ipd = strstr(buf, "+IPD,");
        if (ipd != NULL) {
          int id = 0;
          char *dataStart = strchr(ipd, ':');
          if (dataStart != NULL) {
            dataStart++;
            sscanf(ipd, "+IPD,%d", &id);
            readanddisplay(id, dataStart);
          }
        }
      }
    }
    thread_sleep_for(10);

    // Read soil moisture
    float moisture_val = readMoisture();
    printf("Moisture: %.2f%%\n", moisture_val);

    // Handle mode change
    key = getkey();
    if (key != 'z') {
      if (key == '1' &&
          currentState ==
              1) { // Water when key '1' is pressed ONLY when in manual mode
        manualIrrigationfunction();
      } else { // Change mode using a switch with what key is pressed
        waterpump = 0;
        currentState = modeSelect(key);
        buzzer = 1;
        thread_sleep_for(500);
        buzzer = 0;
      } // Button is the interrupt, if button isnt pressed then will always
        // check for condition to water
    } else {
      if (moisture_val < MOISTURE_THRESHOLD) {
        // Handles what should happen when condition to water is met
        switch (currentState) {
        case 1:
          displayMessage(lowWaterMsg, 0x80, 6);
          displayMessage(manualMode, 0xC0, 1);
          if (timer > 0) {
            previousElapsedTime = timer;
          }
          timer = 0;
          break;
        case 2:
          displayMessage(wateringMsg, 0x80, 5);
          displayMessage(lowIrrigationMode, 0xC0, 2);
          if (isWatering == 0) {
            isWatering = 1;
            lowIrrigationfunction();
            if (timer > 0) {
              previousElapsedTime = timer;
            }
            timer = 0;
          }
          break;
        case 3:
          displayMessage(wateringMsg, 0x80, 5);
          displayMessage(standardIrrigationMode, 0xC0, 3);
          if (isWatering == 0) {
            isWatering = 1;
            standardIrrigationfunction();
            if (timer > 0) {
              previousElapsedTime = timer;
            }
            timer = 0;
          }
          break;
        case 4:
          displayMessage(wateringMsg, 0x80, 5);
          displayMessage(highIrrigationMode, 0xC0, 4);
          if (isWatering == 0) {
            isWatering = 1;
            highIrrigationfunction();
            if (timer > 0) {
              previousElapsedTime = timer;
            }
            timer = 0;
          }
          break;
        default:
          currentState = 1;
          displayMessage(lowWaterMsg, 0x80, 6);
          displayMessage(manualMode, 0xC0, 1);
        }
      } else {
        // When no button is pressed and condition to water isnt met
        isWatering = 0;
        displayMessage(elapsedTimer, 0xC0, 7);

        int minutes = timer / 60;
        int seconds = timer % 60;

        char buffer[6]; // Enough for "MM:SS" or "HH:MM" + null terminator

        if (timer <= 5999) {
          // Display MM:SS
          sprintf(buffer, "%02d:%02d", minutes, seconds);
        } else { // continues if MM:SS have reached their maximum
          // Display HH:MM
          int hours = minutes / 60;
          minutes = minutes % 60;
          sprintf(buffer, "%02d:%02d", hours, minutes);
        }

        // Now print buffer on LCD at position 0xC15 (adjust if needed)
        lcd_write_cmd(0xCE);
        for (int i = 0; i < 5; i++) {
          lcd_write_data(buffer[i]);
        }

        // Step 5: Wait and increment
        // elapsed time

        // Display current mode for users to see
        switch (currentState) {
        case 1:
          displayMessage(manualMode, 0x80, 1);
          break;
        case 2:
          displayMessage(lowIrrigationMode, 0x80, 2);
          break;
        case 3:
          displayMessage(standardIrrigationMode, 0x80, 3);
          break;
        case 4:
          displayMessage(highIrrigationMode, 0x80, 4);
          break;
        default:
          currentState = 1;
          displayMessage(manualMode, 0x80, 1);
        }
      }

      // Ultrasonic sensor display
      bObjDetected = false;
      bDetectingObj = false;
      bTimeOut = false;

      Trig = 0;             // Set trigger signal to low first
      thread_sleep_for(25); // Maintain at low for a while

      Trig = 1;
      wait_us(WAIT_TIME_US_1); // Apply a 20us pulse to trigger
      Trig = 0;

      bDetectingObj = true;

      // Wait for the echo signal
      while (!bObjDetected && bDetectingObj && !bTimeOut) {
        __WFI();
      }

      echoTimeOutTimer.detach();

      if (bTimeOut) { // Timeout if no object detected in 30ms
        printf("Echo Time Out!\n");
        continue;
      }

      if ((echoTime_Obj / 1000) >
          25) { // If echo time is greater than 25ms, it's out of range.
        continue;
      }

      // Calculate the distance in centimeters
      objDistance = (0.03432 * echoTime_Obj) / 2;
      //printf("Water level: %.2f cm\n", objDistance);

      // If the distance is less than the minimum, set it to 3 cm to avoid
      // timeout
      if (objDistance < MIN_WATER_LEVEL) {
        objDistance = MIN_WATER_LEVEL;
      }

      // Calculate the LED pattern based on the water level
      uint8_t pattern = calculateLEDPattern(objDistance);

      // Display the LED pattern on the LED bar
      displayBarPort = pattern;
    }

    // thread_sleep_for(1000); // Delay for the next reading
  }
}

// Returns moisture percentage (0–100%)
float readMoisture() { return (100 - (soil_moisture.read() * 100)); }

// LCD printing helper
void displayMessage(const char *msg, int pos, int msgID) {
  if (pos == 0x80) {                // Checks position of the message
    if (msgID != currentline1msg) { // Checks if the message is repeated
      currentline1msg = msgID;
      lcd_write_cmd(pos);
      int i = 0;

      while (msg[i] != '\0' && i < 20) { // Writes full message
        lcd_write_data(msg[i]);
        i++;
      }

      while (i < 20) { // Adds a space for every other position not filled
        lcd_write_data(' ');
        i++;
      }
    }
  } else if (pos == 0xC0) {
    if (msgID != currentline2msg) {
      currentline2msg = msgID;
      lcd_write_cmd(pos);
      int i = 0;

      while (msg[i] != '\0' && i < 20) {
        lcd_write_data(msg[i]);
        i++;
      }

      while (i < 20) {
        lcd_write_data(' ');
        i++;
      }
    }
  }
}

// Handles mode selection from keypad
int modeSelect(char key) {
  switch (key) {
  case 'A':
    displayMessage(manualMode, 0x80, 1);
    return 1;
  case '0':
    displayMessage(lowIrrigationMode, 0x80, 2);
    return 2;
  case 'B':
    displayMessage(standardIrrigationMode, 0x80, 3);
    return 3;
  case 'C':
    displayMessage(highIrrigationMode, 0x80, 4);
    return 4;
  default:
    return currentState;
  }
}

// Irrigation functions
void lowIrrigationfunction() {
  waterpump = 1;         // Turns on pump
  int turns = WATER_low; // Calculate the amount of turns the pump should take
  for (int i = 0; i < turns; i++) {
    motor.pulsewidth_us(PULSE_WIDTH_90_DEGREE); // to 90 degree to the right
    printf("Move to 90 degree position: Right\n");
    thread_sleep_for(1000); // wait for the motor moving to the position

    motor.pulsewidth_us(PULSE_WIDTH_N_90_DEGREE); // to -90 degree to the left
    printf("Move to -90 degree position: Left\n");
    thread_sleep_for(1000);
  }
  waterpump = 0; // Turns off pump
}

void standardIrrigationfunction() {
  waterpump = 1;
  int turns = WATER_standard;
  for (int i = 0; i < turns; i++) {
    motor.pulsewidth_us(PULSE_WIDTH_90_DEGREE); // to 90 degree to the right
    printf("Move to 90 degree position: Right\n");
    thread_sleep_for(1000); // wait for the motor moving to the position

    motor.pulsewidth_us(PULSE_WIDTH_N_90_DEGREE); // to -90 degree to the left
    printf("Move to -90 degree position: Left\n");
    thread_sleep_for(1000);
  }
  waterpump = 0;
}

void highIrrigationfunction() {
  waterpump = 1;
  int turns = WATER_high;
  for (int i = 0; i < turns; i++) {
    motor.pulsewidth_us(PULSE_WIDTH_90_DEGREE); // to 90 degree to the right
    printf("Move to 90 degree position: Right\n");
    thread_sleep_for(1000); // wait for the motor moving to the position

    motor.pulsewidth_us(PULSE_WIDTH_N_90_DEGREE); // to -90 degree to the left
    printf("Move to -90 degree position: Left\n");
    thread_sleep_for(1000);
  }
  waterpump = 0;
}

void manualIrrigationfunction() {
  previousElapsedTime = timer;
  waterpump = 1;
  int stop = 0;
  char key1;
  while (true) {
    for (int r = 0; r < 10; r++) {
      motor.pulsewidth_us(PULSE_WIDTH_90_DEGREE); // to 90 degree to the right
      printf("Move to 90 degree position: Right\n");
      thread_sleep_for(100); // wait for the motor moving to the position
      key1 = getkey();
      if (key1 == '1') {
        waterpump = 0;
        stop = 1;
      }
    }
    for (int r = 0; r < 10; r++) {
      motor.pulsewidth_us(PULSE_WIDTH_N_90_DEGREE); // to -90 degree to the left
      printf("Move to -90 degree position: Left\n");
      thread_sleep_for(100);
      key1 = getkey();
      if (key1 == '1') {
        waterpump = 0;
        stop = 1;
      }
    }
    if (stop == 1) {
      timer = 0;
      break;
    }
  }
}

void formatElapsedTime(int totalSeconds, char* buffer, int bufsize) {
    int minutes = totalSeconds / 60;
    int seconds = totalSeconds % 60;
    if (totalSeconds <= 5999) {  // under 100 minutes
        snprintf(buffer, bufsize, "%02d:%02d (MM:SS)", minutes, seconds);
    } else {
        int hours = minutes / 60;
        minutes = minutes % 60;
        snprintf(buffer, bufsize, "(%02d:%02d)", hours, minutes);
    }
}

int cachedTemp = 0;
int cachedHum = 0;
int lastDHTReadTime = 0; // in seconds
bool dhtAvailable = false;

void readanddisplay(int linkID, const char *request) {
  char cmd[128];
  // response buffer for building HTTP payload (same size you used)
  char response[2048];
  pc.write("Building response...\r\n", 23);

  // --- Build JSON or HTML exactly as before (unchanged logic) ---
  // Calculate water level percentage from objDistance
  float waterLevelCm = objDistance;
  if (waterLevelCm < 7.0) waterLevelCm = 7.0;
  if (waterLevelCm > 14.0) waterLevelCm = 14.0;
  int waterLevelPercent = (int)(((14.0 - waterLevelCm) / (14.0 - 7.0)) * 100.0f);

  if (strstr(request, "GET /data") != NULL) {
    int currentTime = timer;
    if ((currentTime - lastDHTReadTime) > 30 || !dhtAvailable) {
      int result = dht11.readTemperatureHumidity(cachedTemp, cachedHum);
      if (result == 0) {
        lastDHTReadTime = currentTime;
        dhtAvailable = true;
      } else {
        dhtAvailable = false;
        pc.write("DHT11 read failed, using previous value.\r\n", 41);
      }
    }
    float ldrValue = ldrAnalog.read();
    int brightnessPercent = (int)((1.0f - ldrValue) * 100.0f);
    int lightDetected = ldrDigital.read();
    float moisture = readMoisture();

    // Prepare formatted elapsed time strings
    char currentElapsedStr[16];
    char previousElapsedStr[16];
    formatElapsedTime(timer, currentElapsedStr, sizeof(currentElapsedStr));
    formatElapsedTime(previousElapsedTime, previousElapsedStr, sizeof(previousElapsedStr));

    if (dhtAvailable) {
      snprintf(response, sizeof(response),
               "HTTP/1.1 200 OK\r\n"
               "Content-Type: application/json\r\n"
               "Connection: close\r\n"
               "Cache-Control: no-cache, no-store, must-revalidate\r\n"
               "Pragma: no-cache\r\n"
               "Expires: 0\r\n\r\n"
               "{\"temperature\":%d,\"humidity\":%d,\"brightness\":%d,\"light_detected\":%d,"
               "\"current_elapsed\":%d,\"previous_elapsed\":%d,"
               "\"current_elapsed_fmt\":\"%s\",\"previous_elapsed_fmt\":\"%s\","
               "\"moisture\":%.2f,\"water_level\":%d}",
               cachedTemp, cachedHum, brightnessPercent, lightDetected, timer,
               previousElapsedTime, currentElapsedStr, previousElapsedStr,
               moisture, waterLevelPercent);
    } else {
      snprintf(response, sizeof(response),
               "HTTP/1.1 500 Internal Server Error\r\n"
               "Content-Type: text/plain\r\n"
               "Connection: close\r\n"
               "Cache-Control: no-cache\r\n\r\n"
               "Sensor Error");
    }

  } else {
    // Serve HTML (exactly like yours but with cache headers)
    snprintf(response, sizeof(response),
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/html\r\n"
        "Connection: close\r\n"
        "Cache-Control: no-cache, no-store, must-revalidate\r\n"
        "Pragma: no-cache\r\n"
        "Expires: 0\r\n\r\n"
        "<html><head><title>Verti-plant Monitor</title>"
        "<style>"
        "body{font-family:sans-serif;background:#f9f9f9;padding:20px;}"
        "h1{color:#333;}"
        "p{background:#fff;padding:10px;border-radius:5px;"
        "box-shadow:0 1px 3px rgba(0,0,0,0.1);max-width:400px;}"
        "</style>"
        "<script>"
        "let isFetching=false;"
        "function updateData(){"
        "if(isFetching)return;"
        "isFetching=true;"
        "fetch('/data',{cache:'no-store'}).then(res=>res.json()).then(data=>{"
        "document.getElementById('temp').textContent=data.temperature;"
        "document.getElementById('hum').textContent=data.humidity+' %%';"
        "document.getElementById('bright').textContent=data.brightness+' %%';"
        "document.getElementById('light').textContent=data.light_detected==0?'Bright':'Dark';"
        "document.getElementById('currentElapsed').textContent=data.current_elapsed_fmt;"
        "document.getElementById('previousElapsed').textContent=data.previous_elapsed_fmt;"
        "document.getElementById('moisture').textContent=data.moisture.toFixed(1)+' %%';"
        "document.getElementById('waterLevel').textContent=data.water_level+' %%';"
        "isFetching=false; }).catch(err=>{ console.warn('Fetch failed',err); isFetching=false; });"
        "}"
        "setInterval(updateData,15000);"
        "window.onload=updateData;"
        "</script></head><body>"
        "<h1>Verti-plant Dashboard</h1>"
        "<p>&#x1F321;&#xFE0F; Temperature: <span id='temp'>--</span> &deg;C</p>"
        "<p>&#x1F4A7; Humidity: <span id='hum'>--</span></p>"
        "<p>&#x2600;&#xFE0F; Brightness: <span id='bright'>--</span> (<span id='light'>--</span>)</p>"
        "<p>&#x1F331; Moisture: <span id='moisture'>--</span></p>"
        "<p>&#x1F30A; Water Level: <span id='waterLevel'>--</span></p>"
        "<p>&#x23F1;&#xFE0F; Current Elapsed Time: <span id='currentElapsed'>--</span></p>"
        "<p>&#x23EE;&#xFE0F; Previous Elapsed Time: <span id='previousElapsed'>--</span></p>"
        "</body></html>");
  }

  // --- Send over ESP-01 safely ---
  int len = strlen(response);

  // 1) flush any stray incoming bytes
  char tmp;
  while (esp.readable()) esp.read(&tmp, 1);

  // 2) Request CIPSEND and wait for '>' prompt response
  snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%d,%d", linkID, len);
  char atResp[1024];
  memset(atResp, 0, sizeof(atResp));
  // ask for send (wait up to 2 seconds for '>' or "ERROR")
  sendATCommandExpect(cmd, atResp, sizeof(atResp), 2000);

  // If response contains '>' then it's ready to receive payload.
  bool hasPrompt = (strstr(atResp, ">") != NULL);

  if (!hasPrompt) {
    // As fallback, try a bit longer to read (some firmwares respond later)
    memset(atResp, 0, sizeof(atResp));
    sendATCommandExpect(NULL, atResp, sizeof(atResp), 1000); // just read
    hasPrompt = (strstr(atResp, ">") != NULL);
  }

  if (!hasPrompt) {
    // If no prompt, try a final attempt: send the command and wait longer
    memset(atResp, 0, sizeof(atResp));
    sendATCommandExpect(cmd, atResp, sizeof(atResp), 4000);
    hasPrompt = (strstr(atResp, ">") != NULL);
  }

  if (!hasPrompt) {
    pc.write("No '>' prompt from ESP, abort sending payload\r\n", 47);
    // attempt to close gracefully and return
    snprintf(cmd, sizeof(cmd), "AT+CIPCLOSE=%d", linkID);
    sendATCommand(cmd, 1000);
    return;
  }

  // 3) Send payload in smaller chunks
  int sent = 0;
  const int CHUNK = 256; // safe chunk for AT buffer
  while (sent < len) {
    int chunkSize = (len - sent > CHUNK) ? CHUNK : (len - sent);
    esp.write(response + sent, chunkSize);
    sent += chunkSize;
    thread_sleep_for(10); // small gap to allow ESP to process
  }

  // 4) Wait for SEND OK / OK / Unlink (up to 2s)
  memset(atResp, 0, sizeof(atResp));
  sendATCommandExpect(NULL, atResp, sizeof(atResp), 2000);

  if (strstr(atResp, "SEND OK") == NULL && strstr(atResp, "OK") == NULL &&
      strstr(atResp, "Unlink") == NULL) {
    // try a bit more time if not found
    memset(atResp, 0, sizeof(atResp));
    sendATCommandExpect(NULL, atResp, sizeof(atResp), 2000);
  }

  // 5) close the connection
  snprintf(cmd, sizeof(cmd), "AT+CIPCLOSE=%d", linkID);
  // allow a slightly longer timeout for close
  sendATCommand(cmd, 1200);

  // final flush
  while (esp.readable()) esp.read(&tmp, 1);
}