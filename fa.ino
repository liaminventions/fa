// ********************************** //
// ******  FILABOT AUTOMATION  ****** //
// ********************************** //
//                     waverider 2026 //
// - arduino side -                   //

// This system is designed to automate a Filabot full recycling setup
// to run semi-automously; providing a more efficient and accurate process.  

#include <SCServo.h>
#include <Arduino_FreeRTOS.h>
#include <semphr.h>
#include <ItemCommand.h>
#include <ItemInput.h>
#include <ItemInputCharset.h>
#include <ItemSubMenu.h>
#include <ItemBack.h>
#include <ItemLabel.h>
// #include <ItemRange.h>
#include <ItemBool.h>
#include <LcdMenu.h>
#include <MenuScreen.h>
#include <SimpleRotary.h>
#include <LiquidCrystal.h>
#include <display/LiquidCrystalAdapter.h>
#include <input/SimpleRotaryAdapter.h>
#include "renderer.h"

// ..let's not mess with this rn, it works
#include <avr/wdt.h>

void wdt_init(void) __attribute__((naked)) __attribute__((section(".init3")));
void wdt_init(void) {
    MCUSR = 0;
    wdt_disable();
}

void nativeDelay(uint32_t ms) {
    while (ms--) {
        delayMicroseconds(1000);
    }
}
//

// target diameter (mm)
float targetDiameter = 1.75;

void updateDiameter(float d) {
  targetDiameter = d;
}

SemaphoreHandle_t lcdMutex;

// lcd setup
#define LCD_ROWS 2
#define LCD_COLS 16

// lcd pins
const int rs = 12, en = 11, d4 = 5, d5 = 4, d6 = 3, d7 = 2;

// input charset
const char* charset = "ABCDEFGHIJKLMNOPQRSTUVWXYZ";

// init objects
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);
Renderer renderer(new LiquidCrystalAdapter(&lcd, LCD_COLS, LCD_ROWS), LCD_COLS, LCD_ROWS);
LcdMenu menu(renderer);
SimpleRotary encoder(7, 6, 8);
SimpleRotaryAdapter rotaryInput(&menu, &encoder);
SMS_STS st; // bus servo controller

// servo ids
int SPOOL_ID = 1;
int EXT_ID = 2;

// loading target knob positions
float extLoad = 20.0;
float spoolLoad = 12.0;

void updateSpoolLoad(float s) {
  spoolLoad = s;
}

void updateExtLoad(float e) {
  extLoad = e;
}

// servo speeds
double spoolSpeed = 2500.0;
double extSpeed = 250.0;

double spoolRecVSpeed = 3000.0;
double extRecVSpeed = 2500.0;

// callback declarations
void calibrateServos();
void loadStart();
void stop();  
void automateStart();
void startupAnim();
void servoTest();
void voltTest();

// menu screens
extern MenuScreen* calibrateScreen;
extern MenuScreen* loadScreen;
extern MenuScreen* beginScreen;
extern MenuScreen* warnScreen;
extern MenuScreen* loadingScreen;
extern MenuScreen* automatingScreen;
extern MenuScreen* settingsScreen;
extern MenuScreen* debugScreen;

//clang-format off
MENU_SCREEN(mainScreen, mainItems,
            ITEM_SUBMENU("calibrate", calibrateScreen),
            ITEM_SUBMENU("load", loadScreen),
            ITEM_SUBMENU("settings", settingsScreen),
            ITEM_SUBMENU("debug", debugScreen),
            // ITEM_COMMAND("idle", openIdle),
            ITEM_COMMAND("unlock servos", unlockServos),
//             ITEM_BOOL("torque", false, "on", "off", [](const bool value) {
//               int val = value ? 1 : 0;
//               st.EnableTorque(SPOOL_ID, val);
//               st.EnableTorque(EXT_ID, val);
// })
);

MENU_SCREEN(calibrateScreen, calibrateItems,
            ITEM_BASIC("!!TURN ALL"),
            ITEM_BASIC("MACHINES OFF!!"),
            ITEM_SUBMENU("info", warnScreen),
            ITEM_COMMAND("go", calibrateServos),
            // ITEM_COMMAND("go v2", calibrateServosV2),
            ITEM_BACK());
MENU_SCREEN(loadScreen, loadItems,
            ITEM_BASIC("turn all on"),
            ITEM_BASIC("& set heat."),
            ITEM_SUBMENU("start", beginScreen),
            ITEM_BACK(".."));
MENU_SCREEN(beginScreen, beginItems,
            ITEM_LABEL("temp ready?"),
            ITEM_COMMAND("yes, extrude", loadStart),
            ITEM_BACK(".."));
MENU_SCREEN(warnScreen, warnItems,
            ITEM_BASIC("during"),
            ITEM_BASIC("calibration,"),
            ITEM_BASIC("if any part of"),
            ITEM_BASIC("the machine"),
            ITEM_BASIC("is on, this"),
            ITEM_BASIC("will cause "),
            ITEM_BASIC("severe damage"),
            ITEM_BASIC("as you will"),
            ITEM_BASIC("rotate all"),
            ITEM_BASIC("knobs."),
            ITEM_BASIC(""),
            ITEM_BACK("return"));
MENU_SCREEN(loadingScreen, loadingItems,
            ITEM_LABEL("EXTRUDING..."),
            ITEM_COMMAND("DONE?", automateStart),
            ITEM_COMMAND("STOP", stop));
MENU_SCREEN(automatingScreen, automatingItems,
            ITEM_LABEL("AUTOMATING..."),
            ITEM_COMMAND("STOP", stop));
MENU_SCREEN(settingsScreen, settingsItems,
            ITEM_LABEL("settings"),
            // ITEM_RANGE("diameter", 1.75f, 0.05f, 0.1f, 3.0f, updateDiameter, "%.2f", 1, true),
            // ITEM_RANGE("spoolLoad", 12.0f, 1.0f, 0.0f, 100.0f, updateSpoolLoad, "%.0f", 1, true),
            // ITEM_RANGE("extLoad", 20.0f, 1.0f, 0.0f, 100.0f, updateExtLoad, "%.0f", 1, true),
            ITEM_BACK());
MENU_SCREEN(debugScreen, debugItems,
            ITEM_COMMAND("diamSensor", diamTest),
            ITEM_COMMAND("servoTest", servoTest),
            ITEM_COMMAND("voltMeter", voltTest),
            ITEM_COMMAND("step spooler", stepSpooler),
            ITEM_BACK());
// clang-format on

// servos

// servo vars
byte ID[2];
s16 Position[2];
u16 Speed[2];
byte ACC[2];

// servo telemetry / feedback  
int SpoolPos;
int SpoolSpeed;
int SpoolLoad;
int SpoolVoltage;
int SpoolTemper;
int SpoolMove;
int SpoolCurrent;

int ExtPos;
int ExtSpeed;
int ExtLoad;
int ExtVoltage;
int ExtTemper;
int ExtMove;
int ExtCurrent;

// calibration vars
int spoolMost;
int spoolLeast;
int extMost;
int extLeast;

// voltSensor + diameter sensor receiving

double volts;
double mm;

const byte MAX_LEN = 32;
char buf[MAX_LEN];
byte idx = 0;

bool gotLine = false;
char line[MAX_LEN];

// serial data buffers
char dBuf[10];
char vBuf[10];

void pollSerialLine() {  
  while (Serial2.available()) {    
    char c = (char)Serial2.read();

    if (c == '\n') {      
      buf[idx] = '\0';      
      //strncpy(line, buf, MAX_LEN);      
      parseLine(buf);
      gotLine = true;     
      idx = 0;      
      return; // handle one line per call    
    } else if (c != '\r') {     
      if (idx < MAX_LEN - 1) 
        buf[idx++] = c;     
      else idx = 0; // overflow -> reset    
    }  
  }
}

void parseLine(char* line) {
  char* commaPos = strchr(line, ',');
  if (commaPos != nullptr) {
    *commaPos = '\0';
    volts = atof(line);
    mm = atof(commaPos + 1);
  }
}  

// CONTROL SYSTEM
// ** TODO: TUNE **

// distance from filameasure to hotend tip (in mm)
const double DEAD_DISTANCE = 685.8;

// tune this to before it droops / hits cooler:
float SPOOLER_MIN_SAFE = 5.2; // Lowest safe operating knob value
// tune this to before it snaps:
float SPOOLER_MAX_SAFE = 70.0; // Highest safe operating knob value

// based on datasheet of spooler, mm/s
// but may adjust later using max_safe instead of knob max
// and use a tachometer to get a real-life measurement
const float FILAMENT_SPEED_AT_MAX_KNOB = 198.97; 

double ProcessGain = 0.009; // change in mm diameter per one unit change of the knob value
float tau = 10.0;            // time constant in seconds
float integralTime = 10.0;   // integral windup time in seconds

// rtos control task
volatile bool run = false;
volatile bool calibrating = true;
TaskHandle_t controlTaskHandle = NULL;

const uint64_t TICK_PERIOD_MS = 20;
const TickType_t PERIOD_TICKS = pdMS_TO_TICKS(TICK_PERIOD_MS); // 50Hz control loop

// const uint64_t CONTROL_PERIOD_MS = 1000;
// const TickType_t CONTROL_PERIOD_TICKS = pdMS_TO_TICKS(CONTROL_PERIOD_MS); // tick every updateDelay
// const double CONTROL_DT = 1.0;

bool toggleState = false;
uint16_t toggleCounter = 0;
uint16_t tickCounter = 0;
uint16_t controlCounter = 0;
// how many cycles for each toggle
const uint16_t TOGGLE_CYCLES = (10000 / TICK_PERIOD_MS); 
const uint16_t TICK_CYCLES = 16; 

// Variable Dead-Time Dominant Process PI Controller with Lambda calculation
double spoolerKnobValue = 0.0;
double extruderKnobValue = 0.0;

// enable Integral term
bool enI = false;

unsigned long lastUpdateTime = 0;
unsigned long dynamicRefreshPeriod = 1000; 
double integralSum = 0.0;

// enable Deadband
bool enDB = false;

float DEADBAND = 0.1;  // Don't move if within ±0.05mm of target

int controlSystem() {
    //Serial.println("running control sys !!");

    // effective speed bounded safely
    float effectiveKnob = spoolerKnobValue;
    if (effectiveKnob < SPOOLER_MIN_SAFE) effectiveKnob = SPOOLER_MIN_SAFE;
    if (effectiveKnob > SPOOLER_MAX_SAFE) effectiveKnob = SPOOLER_MAX_SAFE;

    Serial.print("effectiveKnob=");
    Serial.println(effectiveKnob);

    // calculate real-time speed and dead time
    float currentSpeedMMs = (effectiveKnob / 100.0) * FILAMENT_SPEED_AT_MAX_KNOB;
    float calculatedDeadTime = DEAD_DISTANCE / currentSpeedMMs; 
    
    // recalculate 4 times per deadtime
    float sampleTimeSec = calculatedDeadTime / 4.0;
    dynamicRefreshPeriod = sampleTimeSec * 1000.0; 

    // Safety clamps on the timer window (200ms to 4s)
    if (dynamicRefreshPeriod < 200)  dynamicRefreshPeriod = 200;
    if (dynamicRefreshPeriod > 4000) dynamicRefreshPeriod = 4000;

    // 5. Calculate error (Fat filament = speed up puller)
    float error = mm - targetDiameter; 

    // Use filtered diameter
    //double filteredMm = getFilteredDiameter();
    //float error = filteredMm - targetDiameter; 

    // Deadband
    if (enDB) {
      if (fabs(error) < DEADBAND) {
          error = 0.0;
      }  
    }  

    // 6. Recalculate Lambda gains
    float lambda = calculatedDeadTime; 
    float Kc = tau / (ProcessGain * (calculatedDeadTime + lambda));

    float propTerm = (Kc * error);

    Serial.print("Kc="); Serial.println(Kc, 4);
    Serial.print("P="); Serial.print(propTerm, 4);

    float newKnobOutput = 0.0;
    if(enI) {
      float Ki = Kc * (sampleTimeSec / integralTime);
      float potentialIntegral = integralSum + (Ki * error);

      newKnobOutput = propTerm + potentialIntegral;

      if (newKnobOutput > SPOOLER_MAX_SAFE) {
        newKnobOutput = SPOOLER_MAX_SAFE;
      } else if (newKnobOutput < SPOOLER_MIN_SAFE) {
        newKnobOutput = SPOOLER_MIN_SAFE;
      } else {
        integralSum = potentialIntegral; 
      }  

      Serial.print("Ki="); Serial.println(Ki, 4);
    } else {
      newKnobOutput = propTerm;

      if (newKnobOutput > SPOOLER_MAX_SAFE) {
        newKnobOutput = SPOOLER_MAX_SAFE;
      } else if (newKnobOutput < SPOOLER_MIN_SAFE) {
        newKnobOutput = SPOOLER_MIN_SAFE;
      }
    }    

    Serial.print("Error="); Serial.println(error, 4);
    Serial.print("Lambda="); Serial.println(lambda, 2);
    Serial.print("Calculated Dead Time="); Serial.println(calculatedDeadTime, 2);
    Serial.print("Output=");Serial.println(newKnobOutput, 2);
    
    return calcPos(SPOOL_ID, newKnobOutput);
}

const double WARN_VOLTAGE = 60.0;
const double MAX_SAFE_VOLTAGE = 80.0;

bool warning = false;
bool critical = false;

void safety() {
  if (volts >= MAX_SAFE_VOLTAGE) {
    Position[1] = extLeast;
    Position[0] = spoolLeast;
    Speed[0] = spoolRecVSpeed;
    Speed[1] = extRecVSpeed;
    st.SyncWritePosEx(ID, 2, Position, Speed, ACC);  
    critical = true;
    suspendControlTask();
  } else if (volts >= WARN_VOLTAGE) {
    warning = true;
    // TODO: ADD POP-UP
    // menu.hide();
    // clearScreen();
  } else {
    warning = false;
  }
}

void handleRPI() {
    //Serial2.println("PING");
    pollSerialLine();
    if (gotLine) {    
      gotLine = false;
      // convert lines to doubles  
      dtostrf(volts, 0, 2, vBuf);
      dtostrf(mm, 0 , 3, dBuf);
      //Serial2.print("r");
      //Serial2.print(vBuf);
      //Serial2.print(",");
      //Serial2.println(dBuf);
      safety();
    }  
}

const byte numChars = 16;
char receivedChars[numChars];
byte ndx = 0;

// Processes the current hardware buffer and updates variables instantly
void processSerialInTick() {
  char endMarker = '\n';
  char rc;
  
  // Drain the hardware buffer completely during this specific tick
  while (Serial.available() > 0) {
    rc = Serial.read();

    if (rc != endMarker) {
      if (rc != '\r') { // Ignore carriage returns
        receivedChars[ndx] = rc;
        ndx++;
        if (ndx >= numChars) {
          ndx = numChars - 1; // Prevent buffer overflow
        }
      }
    } else {
      receivedChars[ndx] = '\0'; // Terminate the string
      ndx = 0;                  // Reset index for the next message
      
      // Parse instantly using fast RAM-based conversion
      char command = receivedChars[0];
      float value = atof(&receivedChars[1]); 

      // Gain
      if (command == 'p' || command == 'P') {
        ProcessGain = value;
      } 
      // Min safe knob value
      else if (command == 'm') {
        SPOOLER_MIN_SAFE = value;
      }
      // Max safe knob value
      else if (command == 'M') {
        SPOOLER_MAX_SAFE = value;
      }  
      // Deadband tolerance
      else if (command == 'd') {
        DEADBAND = value;
      }
      // Enable/Diable Deadband (D1 = enable, D0 = disable)
      else if (command == 'D') {
        enDB = (value != 0);
      }
      // Time constant (tau)
      else if (command == 't') {
        tau = value;
      }
      // Integral Windup time
      else if (command == 'i') {
        integralTime = value;
      }
      // Enable/Disable Integral term (I1 = enable, I0 = disable)
      else if (command == 'I') {
        enI = (value != 0);
        integralSum = 0.0;  // Reset integrator when switching modes
      }
    }
  }
}

      static unsigned long lastPrint = 0;


void runControlCycle() {
    handleRPI();

    // if(critical) {
    //   return;
    // }

    //Serial.print("r");
    //Serial.println(volts);
    // sample speed and accel
    Speed[0] = spoolSpeed;
    Speed[1] = extSpeed;
    ACC[0] = 50;
    ACC[1] = 50;

    if(!calibrating) { 
        // toggleCounter++; 
        controlCounter++;
    }  

    tickCounter++;

    // if (toggleCounter >= TOGGLE_CYCLES) {
    //     toggleCounter = 0;
    //     toggleState = !toggleState;
    //     if(toggleState) {
    //         Position[0] = spoolMost;
    //         Position[1] = extLeast;
    //         // 2 is length of ID
    //         st.SyncWritePosEx(ID, 2, Position, Speed, ACC);  
    //         // st.WritePosEx(SPOOL_ID, 4096, 1500, 50);  
    //     } else {
    //         Position[0] = spoolLeast;
    //         Position[1] = extMost;
    //         st.SyncWritePosEx(ID, 2, Position, Speed, ACC);  
    //         // st.WritePosEx(SPOOL_ID, 0, 1500, 50);  
    //     }  
    // }  

    // if (millis() - lastPrint > 500) {
    //   Serial.print("controlCounter=");
    //   Serial.print(controlCounter);
    //   Serial.print("vs_thres=");
    //   Serial.println(double(dynamicRefreshPeriod / TICK_PERIOD_MS));
    //   Serial.print("run=");
    //   Serial.print(run);
    //   Serial.print(" | mm=");
    //   Serial.println(mm);
    //   lastPrint = millis();
    // }

    if (controlCounter >= (dynamicRefreshPeriod / TICK_PERIOD_MS)) {
        controlCounter = 0;        
        int cs = controlSystem();
        Serial.print(";FIRING CONTROL! Output:");
        Serial.print("controlOut=");
        Serial.println(cs);
        st.WritePosEx(SPOOL_ID, cs, spoolSpeed, 50);
    }

    if (tickCounter >= TICK_CYCLES) {
        tickCounter = 0;

        if(st.FeedBack(SPOOL_ID)!=-1){
            SpoolPos = st.ReadPos(SPOOL_ID);
            // SpoolSpeed = st.ReadSpeed(SPOOL_ID);
            // SpoolLoad = st.ReadLoad(SPOOL_ID);
            // SpoolVoltage = st.ReadVoltage(SPOOL_ID);
            // SpoolTemper = st.ReadTemper(SPOOL_ID);
            // SpoolMove = st.ReadMove(SPOOL_ID);
            // SpoolCurrent = st.ReadCurrent(SPOOL_ID);
        }

        if(st.FeedBack(EXT_ID)!=-1){
            ExtPos = st.ReadPos(EXT_ID);
            // ExtSpeed = st.ReadSpeed(EXT_ID);
            // ExtLoad = st.ReadLoad(EXT_ID);
            // ExtVoltage = st.ReadVoltage(EXT_ID);
            // ExtTemper = st.ReadTemper(EXT_ID);
            // ExtMove = st.ReadMove(EXT_ID);
            // ExtCurrent = st.ReadCurrent(EXT_ID);
        }

        Serial.print("SpoolPos=");
        Serial.println(SpoolPos);
        // Serial.print("SpoolSpeed:");
        // Serial.println(SpoolSpeed);
        // Serial.print("SpoolLoad:");
        // Serial.println(SpoolLoad);
        // Serial.print("SpoolVoltage:");
        // Serial.println(SpoolVoltage);
        // Serial.print("SpoolTemper:");
        // Serial.println(SpoolTemper);
        // Serial.print("SpoolMove:");
        // Serial.println(SpoolMove);
        // Serial.print("SpoolCurrent:");
        // Serial.println(SpoolCurrent);

        Serial.print("ExtPos=");
        Serial.println(ExtPos);
        // Serial.print("ExtSpeed:");
        // Serial.println(ExtSpeed);
        // Serial.print("ExtLoad:");
        // Serial.println(ExtLoad);
        // Serial.print("ExtVoltage:");
        // Serial.println(ExtVoltage);
        // Serial.print("ExtTemper:");
        // Serial.println(ExtTemper);
        // Serial.print("ExtMove:");
        // Serial.println(ExtMove);
        // Serial.print("ExtCurrent:");
        // Serial.println(ExtCurrent);
        
        Serial.print("mm=");
        Serial.println(mm);

        Serial.print("targetDiameter=");
        Serial.println(targetDiameter);

        spoolerKnobValue = posFromServo(SPOOL_ID, SpoolPos);
        extruderKnobValue = posFromServo(EXT_ID, ExtPos);

        Serial.print("spoolerKnobValue=");
        Serial.println(spoolerKnobValue);
        Serial.print("extruderKnobValue=");
        Serial.println(extruderKnobValue);
        Serial.print("dynamicRefreshPeriod=");
        Serial.println(dynamicRefreshPeriod);

        processSerialInTick();

        Serial.print("ProcessGain=");
        Serial.println(ProcessGain, 4);
        Serial.print("SPOOLER_MIN_SAFE=");
        Serial.println(SPOOLER_MIN_SAFE, 4);
        Serial.print("SPOOLER_MAX_SAFE=");
        Serial.println(SPOOLER_MAX_SAFE, 4);
        Serial.print("DEADBAND=");
        Serial.println(DEADBAND, 4);
        Serial.print("enDB=");
        Serial.println(enDB);
        Serial.print("tau=");
        Serial.println(tau, 4);
        Serial.print("integralTime=");
        Serial.println(integralTime, 4);
        Serial.print("enI=");
        Serial.println(enI, 4);
    }
    
}  

// subroutines

// clear screen
void clearScreen() {
    lcd.setCursor(0,1);
    lcd.print("                ");
    lcd.setCursor(0,0);
    lcd.print("                ");
}  

void pc(int row, char* text) {
  lcd.setCursor(0, row);
  // Print 16 spaces to completely wipe a standard 16x2 line
  lcd.print("                "); 
  lcd.setCursor(0, row);
  lcd.print(text);
}

// idle screen

bool idleMode = true;
bool isIdle = false;

// dedicated idle/monitoring task
void monitorDisplayTask(void *pvParameters) {
  TickType_t xLastWakeTime;
  const TickType_t xFrequency = pdMS_TO_TICKS(500); // Refresh every 500ms
  xLastWakeTime = xTaskGetTickCount();

  for (;;) {
    if (isIdle) {
      if (xSemaphoreTake(lcdMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        // Check if idle time has expired (non-blocking)
        //clearScreen();
        lcd.setCursor(0,0);
        lcd.print("*");
        char idleBuf[10];
        dtostrf(spoolerKnobValue, 3, 1, idleBuf);
        lcd.setCursor(1,0);
        lcd.print(idleBuf);
        lcd.print(" ");
        lcd.setCursor(7,0);
        if(warning) {
          lcd.print("!");
        }
        lcd.setCursor(8,0);
        if(critical) {
          lcd.print("!");
        } else {
          lcd.print(" ");
        }
        lcd.setCursor(0,1);
        lcd.print("-");
        memset(idleBuf, 0, sizeof(idleBuf));
        dtostrf(extruderKnobValue, 3, 1, idleBuf);
        lcd.setCursor(1,1);
        lcd.print(idleBuf);
        lcd.print(" ");

        lcd.setCursor(9,0);
        memset(idleBuf, 0, sizeof(idleBuf));
        dtostrf(volts, 3, 2, idleBuf);
        lcd.print(idleBuf);
        lcd.setCursor(15,0);
        lcd.print("V");

        lcd.setCursor(7,1);
        memset(idleBuf, 0, sizeof(idleBuf));
        dtostrf(mm, 3, 3, idleBuf);
        lcd.print(idleBuf);
        lcd.print("mm");
      }
        xSemaphoreGive(lcdMutex);
      }

    // Yield control cleanly to other FreeRTOS tasks
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void controlTask(void* pvParameters) {
    (void)pvParameters;
    TickType_t lastWakeTime;

    // infinite loop
    for (;;) {
        // Refresh wake time immediately upon task resumption
        lastWakeTime = xTaskGetTickCount();

        if (run) {
          runControlCycle();
        }
        vTaskDelayUntil(&lastWakeTime, PERIOD_TICKS);

        // // Park until resumed again
        // vTaskSuspend(NULL);
    }
}  

void resumeControlTask() {
  run = true;
  vTaskResume(controlTaskHandle);
}

void suspendControlTask() {
  run = false;
  vTaskSuspend(controlTaskHandle);
}

bool wasRunning = false;

void openIdle() {
  nativeDelay(1000);
  menu.hide();
  if(run) {
    wasRunning = true;
  } else {
    wasRunning = false;
    resumeControlTask();
  }
  isIdle = true;
}

void buttonCheckTask(void *pvParameters) {
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t checkInterval = pdMS_TO_TICKS(50);
  
  while (1) {
    uint8_t pressType = encoder.pushType(LONG_PRESS_DURATION); 
    
    if (pressType == 1) {
      if (xSemaphoreTake(lcdMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        menu.process(ENTER);
        renderer.setStartTime(millis());
        xSemaphoreGive(lcdMutex);
      }
    } else if (pressType == 2) {
      if (xSemaphoreTake(lcdMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        menu.process(BACK);
        renderer.setStartTime(millis());
        xSemaphoreGive(lcdMutex);
      }
    }
    
    vTaskDelayUntil(&lastWakeTime, checkInterval);
  }
}


// setup
void setup() {
    idleMode = true;
    Serial.begin(115200);
    Serial.println(F(";BOOT"));
    Serial1.begin(1000000);
    Serial2.begin(115200);
    st.pSerial = &Serial1;
    while(!Serial1) {}
    Serial.println(";Serial 1 active");
    while(!Serial2) {}
    Serial.println(";Serial 2 active");
    Serial2.println("PING");
    pinMode(LED_BUILTIN, OUTPUT);

    lcdMutex = xSemaphoreCreateMutex();

    // Create tasks
    calibrating = true;  
    run = false;

    xTaskCreate(monitorDisplayTask, "monitorTask", 256, NULL, tskIDLE_PRIORITY + 1, NULL);
    xTaskCreate(buttonCheckTask, "buttons", 256, NULL, tskIDLE_PRIORITY + 2, NULL);
    xTaskCreate(controlTask, "control", 512, NULL, tskIDLE_PRIORITY + 1, &controlTaskHandle);
    vTaskSuspend(controlTaskHandle);

    Serial.print(F("TaskState="));
    Serial.println(eTaskGetState(controlTaskHandle));
    
    // startup ui
    renderer.begin();
    startupAnim();

    // set up servos
    // check if they are active
    if (!isServoActive(SPOOL_ID)) {return;}
    if (!isServoActive(EXT_ID)) {return;}
    ID[0] = SPOOL_ID;
    ID[1] = EXT_ID;

    // enable torque
    st.EnableTorque(SPOOL_ID, 1);
    st.EnableTorque(EXT_ID, 1);

    // edit spool eprom
    st.unLockEprom(SPOOL_ID);  
    // Servo Mode
    st.writeByte(SPOOL_ID, SMS_STS_MODE, 0);
    // st.writeByte(SPOOL_ID, SMS_STS_MIN_ANGLE_LIMIT_L, 2); 
    // st.writeByte(SPOOL_ID, SMS_STS_MIN_ANGLE_LIMIT_H, 128); 
    // st.writeByte(SPOOL_ID, SMS_STS_MAX_ANGLE_LIMIT_L, 255); 
    // st.writeByte(SPOOL_ID, SMS_STS_MAX_ANGLE_LIMIT_H, 127); 

    // multi-turn mode
    st.writeByte(SPOOL_ID, SMS_STS_MIN_ANGLE_LIMIT_L, 0); 
    st.writeByte(SPOOL_ID, SMS_STS_MIN_ANGLE_LIMIT_H, 0); 
    st.writeByte(SPOOL_ID, SMS_STS_MAX_ANGLE_LIMIT_L, 0); 
    st.writeByte(SPOOL_ID, SMS_STS_MAX_ANGLE_LIMIT_H, 0); 
    // set angle res
    st.writeByte(SPOOL_ID, 30, 2); // 2x
    // set bit4 of phase (special register) to enable feedback scaling
    st.writeByte(SPOOL_ID, 18, 28);
    st.LockEprom(SPOOL_ID);

    // edit extruder eprom
    st.unLockEprom(EXT_ID);  
    // Servo mode
    st.writeByte(EXT_ID, SMS_STS_MODE, 0);
    // st.writeByte(EXT_ID, SMS_STS_MIN_ANGLE_LIMIT_L, 2); 
    // st.writeByte(EXT_ID, SMS_STS_MIN_ANGLE_LIMIT_H, 128); 
    // st.writeByte(EXT_ID, SMS_STS_MAX_ANGLE_LIMIT_L, 255); 
    // st.writeByte(EXT_ID, SMS_STS_MAX_ANGLE_LIMIT_H, 127); 

    // multi-turn mode
    st.writeByte(EXT_ID, SMS_STS_MIN_ANGLE_LIMIT_L, 0); 
    st.writeByte(EXT_ID, SMS_STS_MIN_ANGLE_LIMIT_H, 0); 
    st.writeByte(EXT_ID, SMS_STS_MAX_ANGLE_LIMIT_L, 0); 
    st.writeByte(EXT_ID, SMS_STS_MAX_ANGLE_LIMIT_H, 0); 
    // set angle res
    st.writeByte(EXT_ID, 30, 2); // 2x
    // set bit4 of phase (special register) to enable feedback scaling
    st.writeByte(EXT_ID, 18, 28);
    st.LockEprom(EXT_ID);

    // set current position to 1024 (2048 unscaled, middle)
    // (zeroing the encoders)
    st.EnableTorque(SPOOL_ID, 128);
    st.EnableTorque(EXT_ID, 128);

    menu.setScreen(mainScreen);
}  

//     static unsigned long lastPrint = 0;
//   if (millis() - lastPrint > 1000) {
//     Serial.print(F("Loop stack free: "));
//     Serial.println(freeRam());  // you likely have this function
//     lastPrint = millis();
//   }

// // loop
void loop() {
  // unsigned long start = millis();
  uint8_t rotation = encoder.rotate();
  if (rotation == 1) {
    menu.process(DOWN);
    renderer.setStartTime(millis());
  } else if (rotation == 2) {
    menu.process(UP);
    renderer.setStartTime(millis());
  }

  if (xSemaphoreTake(lcdMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    menu.poll();
    xSemaphoreGive(lcdMutex);
  }

  if(idleMode) {
    
   // Idle timeout check
   unsigned long inactiveTime = millis() - renderer.getStartTime();
   if (inactiveTime >= DISPLAY_TIMEOUT) {
     if(!isIdle) {
       openIdle();
     }
   } else {
     // BUG: this messes with the "idle" button in the menu since it's always keeping the menu showing
     if(!wasRunning) {
       suspendControlTask();
     }
     menu.show();
     isIdle = false;
   }

  }

  // Critical voltage handler
  if(critical) {
      isIdle = false;
      Speed[0] = spoolSpeed;
      Speed[1] = extSpeed;
      menu.hide();
      clearScreen();
      lcd.setCursor(0,0);
      lcd.print("!!  VOLTAGE   !!");
      lcd.setCursor(0,1);
      lcd.print("!!  CRITICAL  !!");
      waitButtonDepress();
      clearScreen();
      st.EnableTorque(SPOOL_ID, 1);
      st.EnableTorque(EXT_ID, 1);
      lcd.setCursor(0,0);
      lcd.print("  Press again   ");
      lcd.setCursor(0,1);
      lcd.print("  to disarm     ");
      waitButtonDepress();
      critical = false;
      st.EnableTorque(SPOOL_ID, 0);
      st.EnableTorque(EXT_ID, 0);
      menu.setScreen(mainScreen);
      menu.show();
    }

    // unsigned long elapsed = millis() - start;
    // if (elapsed > 1) Serial.println(elapsed);  // log if > 1ms
}


// startup animation
void startupAnim() {
    pc(0, "................");
    nativeDelay(300);
    pc(1, "................");
    nativeDelay(300);
    lcd.setCursor(0,0);
    lcd.print("                ");
    lcd.setCursor(0,0);
    lcd.print("FILABOT");
    lcd.setCursor(0,1);
    nativeDelay(600);
    lcd.print("                ");
    lcd.setCursor(0,1);
    lcd.print("AUTOMATION");
    nativeDelay(1500);
    renderer.begin();
    lcd.setCursor(1,2);
    lcd.print("waverider 2026");
    nativeDelay(1000);
    lcd.setCursor(0,0);
    lcd.print("make sure");
    lcd.setCursor(0,1);
    lcd.print("servos at 7.5-8v");
    nativeDelay(1500);
}  

// ping a servo
bool isServoActive(int ID) {
    st.Ping(ID);
    if(ID!=-1){
        Serial.print("Servo ID:");
        Serial.println(ID, DEC);
        return true;
    }else{
        Serial.println("Ping servo ID error!");
        pc(1,"PING ERR");
        return false;
    }  
}

// test a servo
void testServo(int ID, int P0 = 0, int P1 = 4096, int V = 1500, int A = 50) {
    st.WritePosEx(ID, P1, V, A); // rotate to the position of P1 at a speed of V and start and stop the acceleration of A.
    nativeDelay(ceil(((P1-P0)/V)*1000+100));
    st.WritePosEx(ID, P0, V, A); // rotate to the position of P0 at a speed of V and start and stop the acceleration of A.
    nativeDelay(ceil(((P1-P0)/V)*1000+100));
}  

double mapf(double x, double in_min, double in_max, double out_min, double out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// position in double range 0-100 -> actual servo position in servo ticks
// these also map those double-precision ranges to the nearest integer servo position tick
int calcPos(int id, double pos) {
    // pos = 0 -> 100
    // 100 is the knobs largest value, and the servo's least value
    // output = least -> most
    // most is actually a lower number than least,
    // since when the value of the knob increases,
    // the servo's position actually decreases.  

    // clamp and invert
    pos = constrain(pos, 0.0, 100.0);
    // BUG: SHOULD NOT BE INT 11/07/26
    int inverted_pos = 100.0 - pos;

    int most;
    int least;

    // spool  
    if (id == SPOOL_ID) {
        most = spoolMost;
        least = spoolLeast;
    // extruder  
    } else if (id == EXT_ID) {
        most = extMost;
        least = extLeast;
    // error  
    } else {
        return -999999;
    }  

    double mapped = mapf(inverted_pos, 0.0, 100.0, most, least);
    return (int)floor(mapped + 0.5);
}  

// servo ticks -> 0-100 range
double posFromServo(int id, int servo_pos) {
  double most;
    double least;

    if (id == SPOOL_ID) {
        most = (double)spoolMost;
        least = (double)spoolLeast;
    } else if (id == EXT_ID) {
        most = (double)extMost;
        least = (double)extLeast;
    } else {
        return -999999;
    }  

    // Ensure constraints use proper low and high bounds
    double min_val = fmin(most, least);
    double max_val = fmax(most, least);
    servo_pos = constrain(servo_pos, min_val, max_val);

    // Map servo position back to 0-100
    double knob_val = mapf((double)servo_pos, (double)most, (double)least, 0.0, 100.0);

    // Invert 
    return constrain(100.0 - knob_val, 0.0, 100.0);

}

// callback functions

void unlockServos() {
  st.EnableTorque(SPOOL_ID, 0);
  st.EnableTorque(EXT_ID, 0);
}

// servo test
void servoTest() {
    menu.hide();
    clearScreen();
    if (!isServoActive(SPOOL_ID)) {return;}
    if (!isServoActive(EXT_ID)) {return;}
    st.EnableTorque(SPOOL_ID, 1);
    st.EnableTorque(EXT_ID, 1);
    nativeDelay(200);
    pc(0,"testing servo");
    pc(1,"SPOOL (1)");
    testServo(SPOOL_ID);
    pc(1,"EXT (2)");
    testServo(EXT_ID);
    menu.show();
}  

void waitButtonPress() {
    while(digitalRead(8) != 0) {}
}  

void waitButtonDepress() {
    while(digitalRead(8) != 0) {}
    while(digitalRead(8) == 0) {}
}  

void calibrateServos() {  
    calibrating = true;  
    resumeControlTask();
    menu.setScreen(automatingScreen);
    menu.hide();  
    unlockServos();
    lcd.setCursor(0,0);
    pc(0,"spooler>max>");
    pc(1,"press button");
    waitButtonPress();    
    pc(1,"--");
    spoolMost = st.ReadPos(SPOOL_ID);
    Serial.print("spoolMost=");
    Serial.println(spoolMost);
    nativeDelay(200);
    pc(0,"spooler>min>");
    pc(1,"press button");
    waitButtonPress();
    pc(1,"--");
    spoolLeast = st.ReadPos(SPOOL_ID);
    Serial.print("spoolLeast=");
    Serial.println(spoolLeast);
    nativeDelay(1000);
    pc(0,"extruder>max>");
    pc(1,"press button");
    waitButtonPress();
    pc(1,"--");
    extMost = st.ReadPos(EXT_ID);
    Serial.print("extMost=");
    Serial.println(extMost);
    nativeDelay(200);
    pc(0,"extruder>min>");
    pc(1,"press button");
    waitButtonPress();
    pc(1,"--");
    extLeast = st.ReadPos(EXT_ID);
    Serial.print("extLeast=");
    Serial.println(extLeast);
    nativeDelay(1000);
    pc(0,"DONE");
    nativeDelay(1000);
    menu.setScreen(mainScreen);
    suspendControlTask();
    st.EnableTorque(SPOOL_ID, 1);
    st.EnableTorque(EXT_ID, 1);
    menu.show();  
}  

// void calibrateServosV2() {  
//     calibrating = true;  
//     resumeControlTask();
//     menu.setScreen(automatingScreen);
//     menu.hide();  
//     unlockServos();
//     lcd.setCursor(0,0);
//     pc(0,"spooler knob>max");
//     pc(1,"attach>button");
//     waitButtonPress();    
//     pc(1,"--");
//     spoolMost = st.ReadPos(SPOOL_ID);
//     Serial.print("spoolMost:");
//     Serial.println(spoolMost);
//     nativeDelay(1000);
//     pc(0,"spooler>min>");
//     pc(1,"press button");
//     waitButtonPress();
//     pc(1,"--");
//     spoolLeast = st.ReadPos(SPOOL_ID);
//     Serial.print("spoolLeast:");
//     Serial.println(spoolLeast);
//     nativeDelay(1000);
//     pc(0,"extruder>max>");
//     pc(1,"press button");
//     waitButtonPress();
//     pc(1,"--");
//     extMost = st.ReadPos(EXT_ID);
//     Serial.print("extMost:");
//     Serial.println(extMost);
//     nativeDelay(200);
//     pc(0,"extruder>min>");
//     pc(1,"press button");
//     waitButtonPress();
//     pc(1,"--");
//     extLeast = st.ReadPos(EXT_ID);
//     Serial.print("extLeast:");
//     Serial.println(extLeast);
//     nativeDelay(1000);
//     pc(0,"DONE");
//     nativeDelay(1000);
//     menu.setScreen(mainScreen);
//     suspendControlTask();
//     st.EnableTorque(SPOOL_ID, 1);
//     st.EnableTorque(EXT_ID, 1);
//     menu.show();  
// }  

void extrude() {
    pc(0,"EXTRUDING IN");
    pc(1,"5");
    nativeDelay(1000);
    pc(1,"4");
    nativeDelay(1000);
    pc(1,"3");
    nativeDelay(1000);
    pc(1,"2");
    nativeDelay(1000);
    pc(1,"1");
    nativeDelay(1000);
    pc(1,"");
    
    st.WritePosEx(EXT_ID, calcPos(EXT_ID, (u16)extLoad), extSpeed, 25);
    st.WritePosEx(SPOOL_ID, calcPos(SPOOL_ID, (u16)spoolLoad), spoolSpeed, 25);
}  

void loadStart() {
    menu.hide();
    extrude();  
    menu.setScreen(loadingScreen);
    menu.show();
}  

void automateStart() {
    idleMode = false;
    calibrating = false;
    resumeControlTask();
    menu.setScreen(automatingScreen);
}  

void stop() {
    suspendControlTask();
    unlockServos();
    // digitalWrite(LED_BUILTIN, LOW);
    menu.setScreen(mainScreen);
}  

// test voltage sensor
void voltTest() {
  menu.hide();
  clearScreen();
  lcd.setCursor(0,0);
  pc(0,"volts:");
  calibrating = true;  
  resumeControlTask();
  char charBuf[12];
  while(digitalRead(8) != 0) {
    pc(1,vBuf);
    nativeDelay(100);
  }  
  while(digitalRead(8) == 0) {}
  suspendControlTask(); 
  menu.show();
}

// test diameter sensor
void diamTest() {
  menu.hide();
  clearScreen();
  lcd.setCursor(0,0);
  lcd.print("diameter:");
  calibrating = true;  
  resumeControlTask();
  char charBuf[12];
  while(digitalRead(8) != 0) {
    pc(1,dBuf);
    nativeDelay(100);
  }  
  while(digitalRead(8) == 0) {}
  suspendControlTask();
  menu.show();
}

char res[10];

void view() {
  lcd.setCursor(0, 1);
  memset(res, 0, sizeof(res));
  dtostrf(mm, 3, 3, res);
  lcd.print(res);
  lcd.setCursor(10, 1);
  memset(res, 0, sizeof(res));
  dtostrf(volts, 3, 2, res);
  lcd.print(res);
  nativeDelay(100);
}

// step spooler
void stepSpooler() {
  idleMode = false;
  menu.hide();
  clearScreen();
  suspendControlTask();

  extrude();
  st.EnableTorque(EXT_ID, 0);
  clearScreen();

  // calibrating = true;  
  // resumeControlTask();  // Control task runs handleRPI() at 50Hz automatically
  
  lcd.setCursor(0,0);
  lcd.print("press to sample");
  st.WritePosEx(EXT_ID, calcPos(EXT_ID, (u16)extLoad), extSpeed, 25);
  
  int viewCount = 0;

  while(digitalRead(8) != 0) {
    handleRPI();
    if(viewCount >= 10) {
      viewCount = 0;
      view();
    }  
    viewCount++;
    nativeDelay(20);  // Display every 200ms, control task still polling at 50Hz
  }  
  
  double startmm = mm;

  while(digitalRead(8) == 0) {}

  nativeDelay(200);
  
  clearScreen();
  lcd.setCursor(0,0);
  lcd.print("moving +20%");
  st.WritePosEx(SPOOL_ID, calcPos(SPOOL_ID, (u16)(spoolLoad + 20.0)), spoolSpeed, 25);

  viewCount = 0;

  while(digitalRead(8) != 0) {
    handleRPI();
    if(viewCount >= 10) {
      viewCount = 0;
      view();
    }  
    viewCount++;
    nativeDelay(20);
  }  

  double endmm = mm;

  while(digitalRead(8) == 0) {}

  nativeDelay(200);
  
  clearScreen();  
  lcd.setCursor(0,0);
  lcd.print("RESULTS");
  nativeDelay(1000);
  clearScreen();  
  char mm1[10];
  char mm2[10];
  dtostrf(startmm, 6, 3, mm1);
  dtostrf(endmm, 6, 3, mm2);
  pc(0,mm1);
  pc(1,mm2);
  waitButtonDepress();  
  clearScreen();
  double calc = (endmm - startmm)/20.0;
  dtostrf(calc, 6, 3, res);
  pc(0,res);
  char res6[10];
  dtostrf(extruderKnobValue, 3, 2, res6);
  pc(1,res6);  
  waitButtonDepress();  
  unlockServos();
  idleMode = true;
  menu.show();
}
