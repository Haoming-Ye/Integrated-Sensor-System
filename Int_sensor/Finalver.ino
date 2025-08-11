//Include libraries
#include "Adafruit_VL53L0X.h"
#include "MyLD2410.h"
#include <Adafruit_GFX.h>       // Core graphics library
#include <Adafruit_ST7735.h>    // ST7735 driver
#include <Adafruit_BME680.h>    // BME680 library
#include <SPI.h>
#include <Wire.h>

// define the leds and the buzzer
#define LEDpin 12
#define LEDpin1 13
#define buzzer 10

//define two ToF I2C address
#define LOX1_ADDRESS 0x30
#define LOX2_ADDRESS 0x31

//ToF sensor pin mapping
#define SHT_LOX1 0 //ToF1 XSHUNT Pin0
#define SHT_LOX2 4 //ToF2 XSHUNT Pin4
//Presence sensor pin mapping
#define sensorSerial Serial1
#define RX_PIN 16 //RX to TX
#define TX_PIN 17 //TX to RX
//LDR sensor pin mapping
#define LDRPin 36 //LDR pin 36
//MQ3 alcohol sensor pin mapping
#define MQ3Pin 34 //MQ3 pin 34
//LCD pin mapping
#define TFT_CS    15  // Chip Select
#define TFT_DC    2   // Data/Command
#define TFT_RST   32   // Reset

//ToF
Adafruit_VL53L0X lox1 = Adafruit_VL53L0X();// objects for the vl53l0x
Adafruit_VL53L0X lox2 = Adafruit_VL53L0X();
//Presence sensor
#define ENHANCED_MODE
#define LD2410_BAUD_RATE 256000
MyLD2410 sensor(sensorSerial);
unsigned long nextPrint = 0, printEvery = 0;  // print every second
//LCD
Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);
//BME680
Adafruit_BME680 bme;

// for the distance calibration
double a1 = 3.795221542579574e-05;
double b1 = -32.26619967490556;
float discalib1;
double a2 = 2.3683614814343665e-05;
double b2 = -11.482794147831225;
float discalib2;

// define the variables that will be used in the kalman filter
float R1; // Measurement noise for sensor 1 (tuning parameter)
float R2; // Measurement ;  // Process noise
float x = 0.0;       // Initial state estimate (distance)
float P = 1.0;       // Initial uncertainty
float Q = 0.01; // Process noise (tuning parameter)

struct SensorResults {
  //BME Results
  float T;
  float RH;
  float P;
  float G;
  float ToF1;
  float ToF2;
  float ToFFused;
  String LDR;
  String MQ3;
  float HPS_stay;
  float HPS_move;
  float HPS_dist;
};
//Declare Struct
SensorResults SensorData;

// this holds the measurement for ToF
VL53L0X_RangingMeasurementData_t ToF1;
VL53L0X_RangingMeasurementData_t ToF2;

//Presence sensor function
void PresenceSensorData() {
  //Serial.print(sensor.statusString());
  if (sensor.presenceDetected()) {
    Serial.print("Presence distance: ");
    Serial.print(sensor.detectedDistance());
    Serial.print("cm");
    SensorData.HPS_dist = sensor.detectedDistance();
  }
  Serial.println();
  if (sensor.movingTargetDetected()) {
    Serial.print(" MOVING signal = ");
    Serial.print(sensor.movingTargetSignal());
    Serial.print("Moving distance:");
    Serial.print(sensor.movingTargetDistance());
    Serial.print("cm ");
    SensorData.HPS_move = sensor.movingTargetDistance();
    // if (sensor.inEnhancedMode()) {
    //   Serial.print("\n signals->[");
    //   sensor.getMovingSignals().forEach(printValue);
    //   Serial.print(" ] thresholds:[");
    //   sensor.getMovingThresholds().forEach(printValue);
    //   Serial.print(" ]");
    // }
    Serial.println();
  }
  if (sensor.stationaryTargetDetected()) {
    Serial.print("STATIONARY signal = ");
    Serial.print(sensor.stationaryTargetSignal());
    Serial.print("Stayed at:");
    Serial.print(sensor.stationaryTargetDistance());
    Serial.print("cm ");
    SensorData.HPS_stay = sensor.stationaryTargetDistance();
    // if (sensor.inEnhancedMode()) {
    //   Serial.print("\n signals->[");
    //   sensor.getStationarySignals().forEach(printValue);
    //   Serial.print(" ] thresholds:[");
    //   sensor.getStationaryThresholds().forEach(printValue);
    //   Serial.print(" ]");
    // }
    Serial.println();
  }
  // byte lightLevel = sensor.getLightLevel();
  // if (lightLevel) {
  //   Serial.print("Light level: ");
  //   Serial.print(lightLevel);
  // }
  // Serial.println();
}
void PresenceSensorSetup() {
  delay(1000);
  //Serial.println(__FILE__); //enable to print out other sensor status
  if (!sensor.begin()) {
    Serial.println("Failed to communicate with the sensor.");
    while (true) {}
  }
  sensor.enhancedMode();
  //delay(nextPrint);
}
void ReadPresenceSensor() {
  if ((sensor.check() == MyLD2410::Response::DATA) && (millis() > nextPrint)) {
    nextPrint = millis() + printEvery;
    PresenceSensorData();
  }
}

//ToF function
void setID() {
  // all reset
  digitalWrite(SHT_LOX1, LOW);    
  digitalWrite(SHT_LOX2, LOW);
  delay(10);
  // all unreset
  digitalWrite(SHT_LOX1, HIGH);
  digitalWrite(SHT_LOX2, HIGH);
  delay(10);

  // activating LOX1 and resetting LOX2
  digitalWrite(SHT_LOX1, HIGH);
  digitalWrite(SHT_LOX2, LOW);

  // initing LOX1
  if(!lox1.begin(LOX1_ADDRESS)) {
    Serial.println(F("Failed to boot first VL53L0X"));
    while(1);
  }
  delay(10);
  configureToF(lox1);

  // activating LOX2
  digitalWrite(SHT_LOX2, HIGH);
  delay(10);

  //initing LOX2
  if(!lox2.begin(LOX2_ADDRESS)) {
    Serial.println(F("Failed to boot second VL53L0X"));
    while(1);
  }
  configureToF(lox2);
}
void ReadToFSensors() {
  
  lox1.rangingTest(&ToF1, false); // pass in 'true' to get debug data printout!
  lox2.rangingTest(&ToF2, false); // pass in 'true' to get debug data printout!

  // print sensor one reading
  Serial.print(F("ToF1: "));
  if(ToF1.RangeStatus != 4) 
    {     // if not out of range
      Serial.print(ToF1.RangeMilliMeter);
      Serial.print(F("mm"));
      SensorData.ToF1 = ToF1.RangeMilliMeter/10;
    } 
  else 
    {
      Serial.print(F("Out of range"));
      SensorData.ToF1 = 0;
    }
  
  Serial.print(F(" ")); //Store string in flash memory instead of SRAM

  // print sensor two reading
  Serial.print(F("ToF2: "));
  if(ToF2.RangeStatus != 4) {
    Serial.print(ToF2.RangeMilliMeter);
    Serial.print(F("mm"));
    SensorData.ToF2 = ToF2.RangeMilliMeter/10;
  } else {
    Serial.print(F("Out of range"));
    SensorData.ToF2 = 0;
  }
  
  Serial.println();

  
}
void ToFSetup() {
  //ToF block:
  // wait until serial port opens for native USB devices
  while (! Serial) { delay(1); }

  //set XSHUNT pin mode for both ToF sensors
  pinMode(SHT_LOX1, OUTPUT);
  pinMode(SHT_LOX2, OUTPUT);

  Serial.println(F("Shutdown pins inited..."));

  //set both sensor to be low. Wait to be called
  digitalWrite(SHT_LOX1, LOW);
  digitalWrite(SHT_LOX2, LOW);

  Serial.println(F("Both in reset mode...(pins are low)"));
  
  Serial.println(F("Starting..."));
  setID();
  //End of ToF block
}

// try different settings
void configureToF(Adafruit_VL53L0X &sensor) {
  sensor.setMeasurementTimingBudgetMicroSeconds(200000); // 200ms timing budget for high accuracy
}

void CalibToF() {
  float seconds1=SensorData.ToF1*0.01*2*1000000000/342.62;
  //float seconds2=SensorData.ToF2*0.01*2*1000000000/342.62;
  discalib1=a2*seconds1+b2;
  //discalib2=a2*seconds2+b2;
  if (discalib1<0){
    discalib1=999;
    //SensorData.ToF2=0;
  }

  // if (discalib2<0){
  //   discalib2=999;
  //   //SensorData.ToF2=0;
  // }
  
}


//LDR sensor function
void ReadLDRSensor() {
  int LightLevel = analogRead(LDRPin);
  Serial.print("Light level: ");
  Serial.print(LightLevel);
  Serial.println();
  if (LightLevel > 1000) {
    SensorData.LDR = "Off";
  }
  else {
    SensorData.LDR = "On";
  }
  
}

//MQ3 alcohol sensor function
void MQ3Setup() {
  pinMode(MQ3Pin, INPUT);
}
void MQ3Reading() {
  int Leak = digitalRead(MQ3Pin);
  if (Leak == 0) {
    Serial.println("Leakage Detected");
    SensorData.MQ3 = "Leaking!";
  }
  else {
    Serial.println("No leaking");
    SensorData.MQ3 = "Safe";
  }
}

void LCDSetup() {
  tft.initR(INITR_144GREENTAB);  //SPI interface is initialized with the predefined SPI pins
  tft.setRotation(1);
  tft.fillScreen(ST77XX_BLACK);

  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(0, 64);
  tft.println("Hello User");
}

void BMESetup() {
  // Initialize the BME680 sensor
  if (!bme.begin(0x76)) { // Check if BME680 is connected at I2C address 0x76
    Serial.println("Could not find a valid BME680 sensor!");
    while (1);
  }

  // Configure the sensor settings
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150); // 320°C for 150ms
}

void ReadBMESensor() {
  //BME stuff
    // Wait for new data from the sensor
  if (!bme.performReading()) {
    Serial.println("Failed to perform reading!");
    return;
  }

  // Get the readings
  SensorData.T = bme.temperature;
  SensorData.RH = bme.humidity;
  SensorData.P = bme.pressure/1000;
  SensorData.G = bme.gas_resistance/1000;
  //printing results to serial monitor
  Serial.println("-----------------------------------------------------------");
  Serial.printf("Temp:  %f °C\n", SensorData.T);
  Serial.printf("Hum:   %f %%\n", SensorData.RH);
  Serial.printf("Pres:  %f kPa\n", SensorData.P);
  Serial.printf("Gas:   %f KOhms\n", SensorData.G);
}

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200); // set baud rate
  sensorSerial.begin(LD2410_BAUD_RATE, SERIAL_8N1, RX_PIN, TX_PIN); //Configure UART for presence sensor
  ToFSetup();
  PresenceSensorSetup();
  MQ3Setup();
  LCDSetup();
  BMESetup();
  pinMode(LEDpin, OUTPUT);
  pinMode(LEDpin1, OUTPUT);
  pinMode(buzzer, OUTPUT);
}

void safetycheck(){
  //Safe with presence
  if (SensorData.MQ3 == "Safe" && (SensorData.HPS_dist <= 200 || SensorData.ToFFused <= 110) && SensorData.LDR == "On"){
    digitalWrite(buzzer,LOW);
    digitalWrite(LEDpin, LOW); //pin is red
    digitalWrite(LEDpin1, HIGH); //pin1 is yellow
  }
  //Safe without presence
  else if (SensorData.MQ3 == "Safe" && (SensorData.LDR == "Off" || SensorData.HPS_dist > 200 || SensorData.ToFFused > 110)){
    digitalWrite(buzzer, LOW);
    digitalWrite(LEDpin, LOW);
    digitalWrite(LEDpin1, LOW);
  }
  //Leak with presence
  else if (SensorData.MQ3 == "Leaking!" && (SensorData.HPS_dist <= 200 || SensorData.ToFFused <= 110) && SensorData.LDR == "On"){
    // sound the buzzer and light the LDE
    digitalWrite(LEDpin1, HIGH);
    digitalWrite(buzzer,HIGH);
    digitalWrite(LEDpin, HIGH);
    delay(200);
    digitalWrite(buzzer,LOW);
    digitalWrite(LEDpin, LOW);
    delay(10);
  }
  //Leak without presence
  //if (SensorData.MQ3 == "Leaking!" && (SensorData.LDR == "Off" || SensorData.HPS_dist > 500 || SensorData.ToFFused > 110))
  else {
    // sound the buzzer and light the LDE
    digitalWrite(LEDpin1, LOW);
    digitalWrite(buzzer,HIGH);
    digitalWrite(LEDpin, HIGH);
    delay(3000);
    digitalWrite(buzzer,LOW);
    digitalWrite(LEDpin, LOW);
    delay(100);
  }
}

void Kalmanfuse(){
  CalibToF();
  float z1 = discalib1; // Replace with your sensor 1 read function
  float z2 = SensorData.ToF2; // Replace with your sensor 2 read function

  if (z1 < 25){
    R1=0.1;
    R2=0.01;
    float z = (z1 / R1 + z2 / R2) / (1 / R1 + 1 / R2); // Weighted average of the measurements
    float R_combined = 1.0 / (1.0 / R1 + 1.0 / R2);    // Combined measurement noise

    // Kalman Gain
    float K = P / (P + R_combined);

    // Update estimate
    x = x + K * (z - x);

    // Update uncertainty
    P = (1 - K) * P + Q;

    // Print the fused distance estimate
    Serial.print("Estimated Distance: ");
    Serial.println(x);
    SensorData.ToFFused=x;
    if (SensorData.ToF1==0){
    SensorData.ToFFused=999;
    }
  }
  else{
    R1=0.01;
    R2=1;
    float z = (z1 / R1 + z2 / R2) / (1 / R1 + 1 / R2); // Weighted average of the measurements
    float R_combined = 1.0 / (1.0 / R1 + 1.0 / R2);    // Combined measurement noise

    // Kalman Gain
    float K = P / (P + R_combined);

    // Update estimate
    x = x + K * (z - x);

    // Update uncertainty
    P = (1 - K) * P + Q;

    // Print the fused distance estimate
    Serial.print("Estimated Distance: ");
    Serial.println(x);
    SensorData.ToFFused=x;
    if (SensorData.ToF1==0){
    SensorData.ToFFused=999;
    }
  }
  delay(100); // Adjust as needed
}

void updateDisplay(){
  char tempStringSorage[128] = {0}; //Used as a place for store strings that we created before sending to display buffer

  // Screen dimensions
  int screenWidth = 128;
  int screenHeight = 128;

  const uint16_t TITLE_COLOUR = ST77XX_WHITE;
  const uint16_t VALUE_COLOUR = ST77XX_CYAN;

  //Fill screen with black and set up the paramenters for the display
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextWrap(false);

  // Draw horizontal and vertical lines
  tft.drawLine(0, screenHeight / 2, screenWidth, screenHeight / 2, ST77XX_YELLOW); // Horizontal
  tft.drawLine(screenWidth / 2, 0, screenWidth / 2, screenHeight, ST77XX_YELLOW);  // Vertical


  // start printing
   //Write section 1 Values to Screen
  tft.setCursor(0,0);
  tft.setTextColor(TITLE_COLOUR);
  tft.print("Ambient");
  tft.setTextColor(VALUE_COLOUR);
  
  tft.setCursor(0,12);
  sprintf(tempStringSorage, "T: %3.2fC", SensorData.T);
  tft.print(tempStringSorage);

  tft.setCursor(0,24);
  memset(tempStringSorage, 0, sizeof(tempStringSorage));
  sprintf(tempStringSorage, "RH: %3.2f%%", SensorData.RH);
  tft.print(tempStringSorage);
  

  //Write section 2 Values to Screen
  tft.setCursor(0,65);
  tft.setTextColor(TITLE_COLOUR);
  tft.print("Presence");
  tft.setTextColor(VALUE_COLOUR);

  tft.setCursor(0,77);
  memset(tempStringSorage, 0, sizeof(tempStringSorage));
  sprintf(tempStringSorage, "PD: %3.2f", SensorData.HPS_dist);
  tft.print(tempStringSorage);

  tft.setCursor(0,89);
  memset(tempStringSorage, 0, sizeof(tempStringSorage));
  sprintf(tempStringSorage, "AD: %3.2f", SensorData.HPS_move);
  tft.print(tempStringSorage);

  tft.setCursor(0,101);
  memset(tempStringSorage, 0, sizeof(tempStringSorage));
  sprintf(tempStringSorage, "SD: %3.2f", SensorData.HPS_stay);
  tft.print(tempStringSorage);


  //Write section 3 Values to Screen
  tft.setCursor(66,0);
  tft.setTextColor(TITLE_COLOUR);
  tft.print("ToF Dist");
  tft.setTextColor(VALUE_COLOUR);

  tft.setCursor(66,12);
  memset(tempStringSorage, 0, sizeof(tempStringSorage));
  sprintf(tempStringSorage, "D1: %3.2f", SensorData.ToF1);
  tft.print(tempStringSorage);

  tft.setCursor(66,24);
  memset(tempStringSorage, 0, sizeof(tempStringSorage));
  sprintf(tempStringSorage, "D2: %3.2f", SensorData.ToF2);
  tft.print(tempStringSorage);

  tft.setCursor(66,36);
  memset(tempStringSorage, 0, sizeof(tempStringSorage));
  sprintf(tempStringSorage, "Dist: %3.2f", SensorData.ToFFused);
  tft.print(tempStringSorage);

  // tft.setCursor(66,48);
  // memset(tempStringSorage, 0, sizeof(tempStringSorage));
  // sprintf(tempStringSorage, "Dc1: %3.2f", discalib1);
  // tft.print(tempStringSorage);

  // tft.setCursor(0,36);
  // memset(tempStringSorage, 0, sizeof(tempStringSorage));
  // sprintf(tempStringSorage, "Dc2: %3.2f%%", discalib2);
  // tft.print(tempStringSorage);

  //Write section 4 Values to Screen
  tft.setCursor(66,65);
  tft.setTextColor(TITLE_COLOUR);
  tft.print("Lab status");
  tft.setTextColor(VALUE_COLOUR);

  tft.setCursor(66,77);
  memset(tempStringSorage, 0, sizeof(tempStringSorage));
  sprintf(tempStringSorage, "Light: %s", SensorData.LDR);
  tft.print(tempStringSorage);

  tft.setCursor(66,89);
  memset(tempStringSorage, 0, sizeof(tempStringSorage));
  sprintf(tempStringSorage, "Status:");
  tft.print(tempStringSorage);

  tft.setCursor(66,101);
  memset(tempStringSorage, 0, sizeof(tempStringSorage));
  sprintf(tempStringSorage, "%s", SensorData.MQ3);
  tft.print(tempStringSorage);
}

void loop() {
  // put your main code here, to run repeatedly:
  ReadToFSensors();
  ReadPresenceSensor();
  ReadLDRSensor();
  MQ3Reading();
  ReadBMESensor();
  Kalmanfuse();
  updateDisplay();
  safetycheck();
  delay(1000);
}
