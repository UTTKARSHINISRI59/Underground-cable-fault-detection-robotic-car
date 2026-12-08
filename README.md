# Underground-cable-fault-detection-robotic-car

#include <Wire.h>
#include <LiquidCrystal_I2C.h>   // Library: "LiquidCrystal I2C" by Frank de Brabander

LiquidCrystal_I2C lcd(0x27, 16, 2);   // I2C address 0x27 (use 0x3F if the LCD does not respond)

// ---------- Motor driver pins (L298N) ----------
#define IN1 26
#define IN2 27
#define IN3 25
#define IN4 33
#define ENA 14
#define ENB 32

// ---------- Sensor and indicator pins ----------
#define TRIG_PIN 5     // Ultrasonic sensor TRIG
#define ECHO_PIN 18    // Ultrasonic sensor ECHO (through voltage divider)
#define LDR_PIN  34    // LDR analog input
#define LED_PIN  4     // Fault indicator LED

// ---------- Settings (set after testing) ----------
const int   OBSTACLE_CM      = 15;     // stop if an obstacle is closer than this
const int   LDR_THRESHOLD    = 2000;   // LDR value above which the fault is detected
const float SPEED_CM_PER_SEC = 20.0;   // measured speed of the car

float travelledCm = 0;          // total distance travelled by the car
unsigned long lastTick = 0;     // time of the previous cycle
bool faultFound = false;        // becomes true when the fault is detected

// ---------- Motor control functions ----------
void forward() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void stopCar() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void turnRight() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
}

// ---------- Ultrasonic distance measurement ----------
float getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000UL);  // 30 ms timeout
  if (duration == 0) return 999;           // no echo = no obstacle nearby
  return duration * 0.0343f / 2.0f;        // speed of sound 343 m/s
}

void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(ENA, HIGH);     // enable both motor channels
  digitalWrite(ENB, HIGH);
  digitalWrite(LED_PIN, LOW);
  stopCar();

  Wire.begin(21, 22);          // SDA = GPIO 21, SCL = GPIO 22
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("Cable Fault Det.");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");
  delay(1500);
  lcd.clear();

  lastTick = millis();
}

void loop() {
  if (faultFound) return;      // result stays on the LCD after the fault is found

  // 1. Obstacle avoidance
  float dist = getDistance();
  if (dist < OBSTACLE_CM) {
    stopCar();
    delay(200);
    turnRight();
    delay(400);
    stopCar();
    lastTick = millis();
    return;
  }

  // 2. Move forward and update the distance travelled
  forward();
  unsigned long now = millis();
  travelledCm += (now - lastTick) / 1000.0 * SPEED_CM_PER_SEC;
  lastTick = now;

  // 3. Read the LDR sensor
  int ldrValue = analogRead(LDR_PIN);
  Serial.print("LDR: ");
  Serial.println(ldrValue);

  // 4. Show the running distance on the LCD
  lcd.setCursor(0, 0);
  lcd.print("Moving...       ");
  lcd.setCursor(0, 1);
  lcd.print("Dist:");
  lcd.print((int)travelledCm);
  lcd.print(" cm     ");

  // 5. Fault detection
  if (ldrValue > LDR_THRESHOLD) {
    stopCar();                         // stop the car at the fault point
    digitalWrite(LED_PIN, HIGH);       // turn on the fault indicator
    faultFound = true;

    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Fault Detected");
    lcd.setCursor(0, 1);
    lcd.print("Dist:");
    lcd.print((int)travelledCm);
    lcd.print(" cm");
  }

  delay(50);
}
