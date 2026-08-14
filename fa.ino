// ********************************** //
// ******  FILABOT AUTOMATION  ****** //
// ********************************** //
//                     waverider 2026 //
// - arduino side -                   //

// This system is designed to automate a Filabot full recycling setup
// to run semi-automously; providing a more efficient and accurate process.  

#include <SCServo.h>
#if defined(ARDUINO_ARCH_AVR)
#include <Arduino_FreeRTOS.h>
#endif
#include <ItemCommand.h>
#include <ItemInput.h>
#include <ItemInputCharset.h>
#include <ItemSubMenu.h>
#include <ItemBack.h>
#include <ItemLabel.h>
#include <LcdMenu.h>
#include <MenuScreen.h>
#include <SimpleRotary.h>
#include <LiquidCrystal.h>
#include <display/LiquidCrystalAdapter.h>
#include <input/SimpleRotaryAdapter.h>
#include <renderer/CharacterDisplayRenderer.h>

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
double targetDiameter = 1.75;

// loading target knob positions
double extLoad = 8.0;
double spoolLoad = 12.0;

// servo speeds
double spoolSpeed = 2500.0;
double extSpeed = 250.0;

// CONTROL SYSTEM
// TODO: TUNE

// diameter -> spooler 

// > update delay
// (changes to spooler speed are affecting the plastic at the extruder tip,
// so this delay is how long it takes for the filament to cross the airpath/cooling area)
// TODO: make this proportional/related to extruder speed
double updateDelay = 5.00;

// > pid
double kP = 0.50;
double kI = 0.00;

// (pi)
double kD = 0.00;

// END - CONTROL SYSTEM

// lcd setup
#define LCD_ROWS 2
#define LCD_COLS 16

// lcd pins
const int rs = 12, en = 11, d4 = 5, d5 = 4, d6 = 3, d7 = 2;

// input charset
const char* charset = "ABCDEFGHIJKLMNOPQRSTUVWXYZ";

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
            ITEM_SUBMENU("debug", debugScreen));
MENU_SCREEN(calibrateScreen, calibrateItems,
            ITEM_BASIC("!!TURN ALL"),
            ITEM_BASIC("MACHINES OFF!!"),
            ITEM_SUBMENU("info", warnScreen),
            ITEM_COMMAND("go", calibrateServos),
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
            ITEM_BASIC("diameter"),
            ITEM_BACK());
MENU_SCREEN(debugScreen, debugItems,
            ITEM_COMMAND("diamSensor", diamTest),
            ITEM_COMMAND("servoTest", servoTest),
            ITEM_COMMAND("voltMeter", voltTest),
            ITEM_BACK());
// clang-format on

// init objects
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);
CharacterDisplayRenderer renderer(new LiquidCrystalAdapter(&lcd, LCD_COLS, LCD_ROWS), LCD_COLS, LCD_ROWS);
LcdMenu menu(renderer);
SimpleRotary encoder(7, 6, 8);
SimpleRotaryAdapter rotaryInput(&menu, &encoder);
SMS_STS st; // bus servo controller

// servos

// servo ids
int SPOOL_ID = 1;
int EXT_ID = 2;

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

// rtos control task
volatile bool automate = false;
volatile bool calibrating = false;
TaskHandle_t controlTaskHandle = NULL;

const uint64_t TICK_PERIOD_MS = 20;
const TickType_t PERIOD_TICKS = pdMS_TO_TICKS(TICK_PERIOD_MS); // 50Hz control loop

const uint64_t CONTROL_PERIOD_MS = (uint64_t)(updateDelay * 1000.0 + 0.5);
const TickType_t CONTROL_PERIOD_TICKS = pdMS_TO_TICKS(CONTROL_PERIOD_MS); // tick every updateDelay
const float CONTROL_DT = updateDelay;

bool toggleState = false;
uint16_t toggleCounter = 0;
uint16_t tickCounter = 0;
uint16_t controlCounter = 0;
// how many cycles for each toggle
const uint16_t TOGGLE_CYCLES = (10000 / TICK_PERIOD_MS); 
const uint16_t TICK_CYCLES = 16; 
const uint16_t CONTROL_CYCLES = (CONTROL_PERIOD_MS / TICK_PERIOD_MS);

// pid

double error_prev = 0.0;
double integral = 0.0;

int controlSystem() {
    double error = targetDiameter - mm;
    integral = integral + (error * CONTROL_DT);
    double derivative = (error - error_prev) / CONTROL_DT;
    // all terms are inverse because
    // positive error = strand too thin -> *decrease* (-) speed
    // negative error = strand too thick -> *increase* (+) speed
    double output = (-kP * error) + (-kI * integral) + (-kD * derivative);

    // spooler speed 
    int target = calcPos(SPOOL_ID, output);

    error_prev = error;

    return target;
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
    }  
}

void runControlCycle() {
    handleRPI();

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

    if (controlCounter >= CONTROL_CYCLES) {
        controlCounter = 0;
        Position[0] = controlSystem();
        Position[1] = extLoad;
        st.SyncWritePosEx(ID, 2, Position, Speed, ACC);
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

        Serial.print("SpoolPos:");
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

        Serial.print("ExtPos:");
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
        
        Serial.print("mm:");
        Serial.println(mm);

        controlSystem();
    }
    
}

void controlTask(void* pvParameters) {
    (void)pvParameters;
    TickType_t lastWakeTime;

    // infinite loop
    for (;;) {
        // Refresh wake time immediately upon task resumption
        lastWakeTime = xTaskGetTickCount();

        while (automate) {
            runControlCycle();
            vTaskDelayUntil(&lastWakeTime, PERIOD_TICKS);
        }

        // Park until resumed again
        vTaskSuspend(NULL);
    }
}  

// setup
void setup() {
    Serial.begin(115200);
    Serial.println(F(">BOOT<"));
    Serial1.begin(1000000);
    Serial2.begin(115200);
    st.pSerial = &Serial1;
    while(!Serial1) {}
    Serial.println("Serial 1 active");
    while(!Serial2) {}
    Serial.println("Serial 2 active");
    Serial2.println("PING");
    pinMode(LED_BUILTIN, OUTPUT);
    
    // Create task
    xTaskCreate(controlTask, "control", 256, NULL, tskIDLE_PRIORITY + 1, &controlTaskHandle);
    vTaskSuspend(controlTaskHandle); // don't run at all until automate starts
    
    Serial.print(F("Task state: "));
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

// loop
void loop() {
    renderer.updateTimer();
    rotaryInput.observe();
    menu.poll();
}  

// subroutines

// clear screen
void clearScreen() {
    renderer.moveCursor(0,1);
    renderer.drawItem("",0,9);
    renderer.moveCursor(0,0);
    renderer.drawItem("",0,9);
}  

// startup animation
void startupAnim() {
    renderer.drawItem("................", 1, 0);
    nativeDelay(300);
    renderer.moveCursor(0,1);
    renderer.drawItem("................", 1, 1);
    nativeDelay(300);
    renderer.moveCursor(0,0);
    renderer.drawItem("                ", 0, 0);
    renderer.drawItem("FILABOT", 0, 0);
    renderer.moveCursor(0,1);
    nativeDelay(600);
    renderer.drawItem("                ", 0, 1);
    renderer.drawItem("AUTOMATION", 0, 1);
    nativeDelay(1500);
    renderer.begin();
    renderer.moveCursor(1,2);
    renderer.drawItem("waverider 2026", 0, 0);
    nativeDelay(1000);
    renderer.moveCursor(1,2);
    renderer.drawItem("", 0, 9);
    renderer.moveCursor(0,0);
    renderer.drawItem("make sure", 0, 0);
    renderer.moveCursor(0,1);
    renderer.drawItem("servos at 7.56v", 0, 2);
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
        renderer.drawItem("PING ERR",0,2);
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
int posFromServo(int id, int servo_pos) {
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

    // clamp
    servo_pos = constrain(servo_pos, least, most);

    // map
    double knob_val = mapf(servo_pos, most, least, 0.0, 100.0);

    // invert again
    return constrain(100.0 - knob_val, 0.0, 100.0);

}

// callback functions

// servo test
void servoTest() {
    menu.hide();
    clearScreen();
    if (!isServoActive(SPOOL_ID)) {return;}
    if (!isServoActive(EXT_ID)) {return;}
    st.EnableTorque(SPOOL_ID, 1);
    st.EnableTorque(EXT_ID, 1);
    nativeDelay(200);
    renderer.drawItem("testing servo",0,2);
    renderer.moveCursor(0,1);
    renderer.drawItem("SPOOL (1)",0,2);
    testServo(SPOOL_ID);
    renderer.moveCursor(0,1);
    renderer.drawItem("EXT (2)",0,4);
    testServo(EXT_ID);
    menu.show();
}  

void waitButtonPress() {
    while(digitalRead(8) != 0) {}
}  

void calibrateServos() {  
    calibrating = true;  
    automate = true;
    vTaskResume(controlTaskHandle);
    menu.setScreen(automatingScreen);
    menu.hide();  
    st.EnableTorque(SPOOL_ID, 0);
    st.EnableTorque(EXT_ID, 0);
    renderer.moveCursor(0,0);
    renderer.drawItem("spooler>max>",0,0);
    renderer.moveCursor(0,1);
    renderer.drawItem("press button",0,0);
    waitButtonPress();    
    renderer.drawItem("--",0,6);
    spoolMost = st.ReadPos(SPOOL_ID);
    Serial.print("spoolMost:");
    Serial.println(spoolMost);
    nativeDelay(200);
    renderer.moveCursor(0,0);
    renderer.drawItem("spooler>min>",0,0);
    renderer.moveCursor(0,1);
    renderer.drawItem("press button",0,0);
    waitButtonPress();
    renderer.drawItem("--",0,6);
    spoolLeast = st.ReadPos(SPOOL_ID);
    Serial.print("spoolLeast:");
    Serial.println(spoolLeast);
    nativeDelay(1000);
    renderer.moveCursor(0,0);
    renderer.drawItem("extruder>max>",0,0);
    renderer.moveCursor(0,1);
    renderer.drawItem("press button",0,0);
    waitButtonPress();
    renderer.drawItem("--",0,6);
    extMost = st.ReadPos(EXT_ID);
    Serial.print("extMost:");
    Serial.println(extMost);
    nativeDelay(200);
    renderer.moveCursor(0,0);
    renderer.drawItem("extruder>min>",0,0);
    renderer.moveCursor(0,1);
    renderer.drawItem("press button",0,0);
    waitButtonPress();
    renderer.drawItem("--",0,6);
    extLeast = st.ReadPos(EXT_ID);
    Serial.print("extLeast:");
    Serial.println(extLeast);
    nativeDelay(1000);
    renderer.moveCursor(0,0);
    renderer.drawItem("",0,9);
    renderer.drawItem("DONE",0,2);
    // renderer.moveCursor(0,1);
    // renderer.drawItem("",0,9);
    nativeDelay(1000);
    menu.setScreen(mainScreen);
    menu.show();  
    automate = false;  
    calibrating = false; 
    st.EnableTorque(SPOOL_ID, 1);
    st.EnableTorque(EXT_ID, 1);
}  

void loadStart() {
    menu.hide();
    renderer.moveCursor(0,0);
    renderer.drawItem("EXTRUDING IN",0,0);
    renderer.moveCursor(0,1);
    renderer.drawItem("5",0,6);
    nativeDelay(1000);
    renderer.drawItem("4",0,0);
    nativeDelay(1000);
    renderer.drawItem("3",0,0);
    nativeDelay(1000);
    renderer.drawItem("2",0,0);
    nativeDelay(1000);
    renderer.drawItem("1",0,0);
    nativeDelay(1000);
    renderer.drawItem("",0,9);
    
    st.WritePosEx(EXT_ID, calcPos(EXT_ID, extLoad), extSpeed, 25); 
    st.WritePosEx(SPOOL_ID, calcPos(SPOOL_ID, spoolLoad), spoolSpeed, 25); 

    menu.setScreen(loadingScreen);
    menu.show();
}  

void stop() {
    automate = false;
    st.EnableTorque(SPOOL_ID, 0);
    st.EnableTorque(EXT_ID, 0);
    // digitalWrite(LED_BUILTIN, LOW);
    menu.setScreen(mainScreen);
}  

void automateStart() {
    automate = true;
    vTaskResume(controlTaskHandle);
    menu.setScreen(automatingScreen);
}

// test voltage sensor
void voltTest() {
  menu.hide();
  clearScreen();
  renderer.drawItem("volts:",0,0);
  calibrating = true;  
  automate = true;
  vTaskResume(controlTaskHandle);
  char charBuf[12];
  while(digitalRead(8) != 0) {
    renderer.moveCursor(0,1);
    renderer.drawItem(vBuf,0,2);
    nativeDelay(100);
  }
  automate = false;  
  calibrating = false; 
  menu.show();
}

// test diameter sensor
void diamTest() {
  menu.hide();
  clearScreen();
  renderer.drawItem("diameter:",0,0);
  calibrating = true;  
  automate = true;
  vTaskResume(controlTaskHandle);
  char charBuf[12];
  while(digitalRead(8) != 0) {
    renderer.moveCursor(0,1);
    renderer.drawItem(dBuf,0,2);
    nativeDelay(100);
  }
  automate = false;  
  calibrating = false; 
  menu.show();
}
