// Pin Definitions
#define BUTTON 10
#define R_IS    9
#define R_PWM   8
#define R_EN    7
#define L_IS    6
#define L_PWM   5
#define L_EN    4
#define A_PORT  3

// Track and Car parameters
const float TRACK_DISTANCE       = 819.0;  // cm CHANGE THIS
const unsigned long TRACK_TIMING = 16950;   // milliseconds CHANGE THIS
const float DELAY                = 200; // 200 default DO NOT CHANGE ANYTHING ELSE
const float wheelCircumference   = 30.05;  // cm
const float CPR                  = 966.0; // Counts Per Revolution

const long TARGET_COUNTS = (TRACK_DISTANCE / wheelCircumference) * CPR;

// PID Constants (TUNE TS)
float Kp = 0.3; // Proportional: How hard it corrects current error
float Ki = 0.0; // Integral: Should be 0 or very small
float Kd = 0.09; // Derivative: Dampens correction so ts don't jitter

// Run Variables
volatile long encoderCount  = 0;
unsigned long runStartTime  = 0;
unsigned long stopStartTime = 0;
long lastError              = 0;
long integralError          = 0;
unsigned long lastTime      = 0;

enum motorState {IDLE, RUNNING, STOPPED};
motorState currentState = IDLE;

// Majestic ahh interrupt function for distance
void readEncoder() {
  encoderCount++;
}

void setup() {
  Serial.begin(9600);
  pinMode(R_IS, INPUT); pinMode(R_EN, OUTPUT); pinMode(R_PWM, OUTPUT);
  pinMode(L_IS, INPUT); pinMode(L_EN, OUTPUT); pinMode(L_PWM, OUTPUT);
  
  pinMode(BUTTON, INPUT_PULLUP);
  pinMode(A_PORT, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(A_PORT), readEncoder, RISING);

  digitalWrite(R_EN, HIGH); digitalWrite(L_EN, HIGH);
  digitalWrite(R_IS, HIGH); digitalWrite(L_IS, HIGH);
}

void loop() {
  if (digitalRead(BUTTON) == HIGH && currentState == IDLE) {
    delay(DELAY); // delay start of run
    
    encoderCount  = 0;
    integralError = 0;
    lastError     = 0;
    runStartTime  = millis();
    lastTime      = millis();
    currentState  = RUNNING;
  }

  if (currentState == RUNNING) {
    unsigned long currentTime = millis();
    unsigned long elapsedTime = currentTime - runStartTime;
    unsigned long deltaTime   = currentTime - lastTime;

    noInterrupts();
    long currentCount = encoderCount;
    interrupts();

    // Check if we hit distance
    if (currentCount >= TARGET_COUNTS - 10) {
      stopStartTime = millis();
      currentState = STOPPED;
      return;
    }

    // Majestic ahh PID
    // Where SHOULD the car be
    long idealCount = (elapsedTime * TARGET_COUNTS) / TRACK_TIMING;

    // Error
    long error = idealCount - currentCount;

    // Calculate Integral and Derivative
    integralError  +=  error * deltaTime;
    long derivative = (error - lastError) / (deltaTime == 0 ? 1 : deltaTime);

    // PID
    float baseSpeed      = 89;
    float output         = (Kp * error)   + (Ki * integralError) + (Kd * derivative);

    // apply PID
    int finalPWM = baseSpeed + output;

    if (finalPWM > 255) finalPWM = 255;
    if (finalPWM <   0) finalPWM =   0;

    analogWrite(R_PWM,        0);
    analogWrite(L_PWM, finalPWM);

    // Save history
    lastError = error;
    lastTime  = currentTime;
  }

  if (currentState == STOPPED) {
    if (millis() - stopStartTime < 1500) {
      analogWrite(R_PWM, 255);
      analogWrite(L_PWM, 255);
    }
    else {
      analogWrite(R_PWM, 0);
      analogWrite(L_PWM, 0);
      
      digitalWrite(R_EN, LOW);
      digitalWrite(L_EN, LOW);
    }
  }
}
