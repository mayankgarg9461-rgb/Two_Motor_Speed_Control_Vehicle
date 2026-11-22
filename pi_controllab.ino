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
float targetRpmLeft  = 51.0;
float targetRpmRight = 50.0;

// Auto-Tuned PI Gains & Initial 50 RPM Bias PWM
const float Kp_LEFT   = 1.1873;
const float Ki_LEFT   = 3.0731;
const float BIAS_LEFT = 57.0;

const float Kp_RIGHT   = 8.5570;
const float Ki_RIGHT   = 19.4746;
const float BIAS_RIGHT = 173.0;

// EMA Low-Pass Filter Alphas
const float ALPHA_LEFT  = 0.35;
const float ALPHA_RIGHT = 0.60;

// Pulse Counters
volatile long stepPulsesLeft  = 0;
volatile long stepPulsesRight = 0;

// PI & Filter State Variables
float filteredRpmLeft  = 0.0;
float filteredRpmRight = 0.0;
float integralLeft  = 0.0;
float integralRight = 0.0;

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

  // Pre-load integrals scaled to initial target RPMs
  integralLeft  = ((targetRpmLeft  / 50.0) * BIAS_LEFT)  / Ki_LEFT;
  integralRight = ((targetRpmRight / 50.0) * BIAS_RIGHT) / Ki_RIGHT;

  attachInterrupt(digitalPinToInterrupt(ENC_LEFT), countLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT), countRight, RISING);

  Serial.println("PI-Control Ready (Pin 4 HIGH to run). Send 'L_RPM,R_RPM' to change targets.");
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

    float dt_sec = (now - lastTime) / 1000.0;
    float dt_min = dt_sec / 60.0;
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
      // Keep integrals pre-loaded at scaled bias so restart is smooth and prevents windup
      integralLeft  = ((targetRpmLeft  / 50.0) * BIAS_LEFT)  / Ki_LEFT;
      integralRight = ((targetRpmRight / 50.0) * BIAS_RIGHT) / Ki_RIGHT;
      Serial.println("STOPPED | Pin 4 is LOW");
      return;
    }

    // Left Motor PI Calculation
    int pwmOutLeft = 0;
    if (targetRpmLeft > 0) {
      float errorLeft = targetRpmLeft - filteredRpmLeft;
      integralLeft += errorLeft * dt_sec;
      integralLeft = constrain(integralLeft, 0.0, 255.0 / Ki_LEFT);
      pwmOutLeft = constrain((int)((Kp_LEFT * errorLeft) + (Ki_LEFT * integralLeft)), 0, 255);
    } else {
      integralLeft = 0.0;
    }

    // Right Motor PI Calculation
    int pwmOutRight = 0;
    if (targetRpmRight > 0) {
      float errorRight = targetRpmRight - filteredRpmRight;
      integralRight += errorRight * dt_sec;
      integralRight = constrain(integralRight, 0.0, 255.0 / Ki_RIGHT);
      pwmOutRight = constrain((int)((Kp_RIGHT * errorRight) + (Ki_RIGHT * integralRight)), 0, 255);
    } else {
      integralRight = 0.0;
    }

    analogWrite(PWM_LEFT, pwmOutLeft);
    analogWrite(PWM_RIGHT, pwmOutRight);

    Serial.print("PI | L: ");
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