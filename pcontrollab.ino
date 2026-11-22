// Encoder Pins
const int ENC_RIGHT = 2;
const int ENC_LEFT  = 3;

// Enable Switch Pin (System runs ONLY when HIGH)
const int SWITCH_PIN = 4;

// L298N PWM Enable Pins
const int PWM_LEFT  = 5;
const int PWM_RIGHT = 6;

// Auxiliary Always-High Pin
const int AUX_HIGH_PIN = 26;

// Motor Specifications
const float PPR_LEFT  = 706.0;
const float PPR_RIGHT = 1770.0;

// Separate Target RPMs
float targetRpmLeft  = 53.0;
float targetRpmRight = 50.0;

// Auto-Tuned P Gains & Calibrated 50 RPM Feedforward Bias PWM
const float Kp_LEFT       = 1.6623;
const float BIAS_50_LEFT  = 57.0;

const float Kp_RIGHT      = 11.9798;
const float BIAS_50_RIGHT = 173.0;

// EMA Low-Pass Filter Alphas
const float ALPHA_LEFT  = 0.35;
const float ALPHA_RIGHT = 0.60;

// Pulse Counters
volatile long stepPulsesLeft  = 0;
volatile long stepPulsesRight = 0;

// Filtered RPM States
float filteredRpmLeft  = 0.0;
float filteredRpmRight = 0.0;

// Timing (40ms = 25Hz)
unsigned long lastTime = 0;
const unsigned long SAMPLE_TIME_MS = 40;

void setup() {
  Serial.begin(115200);

  // Switch input on Pin 4 (Use an external 10k pull-down resistor to GND so it reads LOW when open)
  pinMode(SWITCH_PIN, INPUT);

  // Keep Pin 26 always HIGH
  pinMode(AUX_HIGH_PIN, OUTPUT);
  digitalWrite(AUX_HIGH_PIN, HIGH);

  pinMode(ENC_LEFT, INPUT_PULLUP);
  pinMode(ENC_RIGHT, INPUT_PULLUP);

  pinMode(PWM_LEFT, OUTPUT);
  pinMode(PWM_RIGHT, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(ENC_LEFT), countLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT), countRight, RISING);

  Serial.println("P-Control Ready (Pin 4 HIGH to run). Send 'L_RPM,R_RPM' to change targets.");
  lastTime = millis();
}

void loop() {
  // Live Serial target update: "left,right"
  if (Serial.available() > 0) {
    float newL = Serial.parseFloat();
    float newR = Serial.parseFloat();
    while (Serial.available() > 0) Serial.read();

    if (newL >= 0 && newR >= 0) {
      targetRpmLeft  = newL;
      targetRpmRight = newR;
    }
  }

  unsigned long now = millis();
  if (now - lastTime >= SAMPLE_TIME_MS) {
    noInterrupts();
    long countL = stepPulsesLeft;
    long countR = stepPulsesRight;
    stepPulsesLeft  = 0;
    stepPulsesRight = 0;
    interrupts();

    float dt_min = ((now - lastTime) / 1000.0) / 60.0;
    lastTime = now;

    // Raw & Filtered RPMs
    float rawRpmLeft  = (countL / PPR_LEFT) / dt_min;
    float rawRpmRight = (countR / PPR_RIGHT) / dt_min;

    filteredRpmLeft  = (ALPHA_LEFT  * rawRpmLeft)  + ((1.0 - ALPHA_LEFT)  * filteredRpmLeft);
    filteredRpmRight = (ALPHA_RIGHT * rawRpmRight) + ((1.0 - ALPHA_RIGHT) * filteredRpmRight);

    // Check Pin 4 Switch State
    if (digitalRead(SWITCH_PIN) == LOW) {
      analogWrite(PWM_LEFT, 0);
      analogWrite(PWM_RIGHT, 0);
      Serial.println("STOPPED | Pin 4 is LOW");
      return;
    }

    // Scale feedforward bias proportionally to target RPM
    float ffLeft  = (targetRpmLeft  / 50.0) * BIAS_50_LEFT;
    float ffRight = (targetRpmRight / 50.0) * BIAS_50_RIGHT;

    // P-Only Control
    float errorLeft  = targetRpmLeft  - filteredRpmLeft;
    float errorRight = targetRpmRight - filteredRpmRight;

    int pwmOutLeft  = (targetRpmLeft  == 0) ? 0 : constrain((int)(ffLeft  + (Kp_LEFT  * errorLeft)),  0, 255);
    int pwmOutRight = (targetRpmRight == 0) ? 0 : constrain((int)(ffRight + (Kp_RIGHT * errorRight)), 0, 255);

    analogWrite(PWM_LEFT, pwmOutLeft);
    analogWrite(PWM_RIGHT, pwmOutRight);

    Serial.print("P | L: ");
    Serial.print(filteredRpmLeft, 1);
    Serial.print("/");
    Serial.print(targetRpmLeft, 0);
    Serial.print(" (PWM:");
    Serial.print(pwmOutLeft);
    Serial.print(") | R: ");
    Serial.print(filteredRpmRight, 1);
    Serial.print("/");
    Serial.print(targetRpmRight, 0);
    Serial.print(" (PWM:");
    Serial.print(pwmOutRight);
    Serial.println(")");
  }
}

void countLeft() {
  stepPulsesLeft++;
}

void countRight() {
  stepPulsesRight++;
}