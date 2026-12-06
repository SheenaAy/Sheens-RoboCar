// ============================================================================
// Project: Autonomous 4-Channel IR Line-Following Robotic Subsystem (Phase 1)
// Board:   Arduino UNO R3 (ATmega328P)
// Sensors: 4x TCRT5000 IR Probes + YL-70 Comparator Board (A0-A3 @ 5mm height)
// Outputs: 2x 6V Geared DC Motors via L298N (ENA=9, ENB=3) + Status LED (D13)
// ============================================================================

// --- Motor Driver Pin Definitions (L298N Dual H-Bridge) ---
const int PIN_ENA = 9;   // Left motor PWM speed control
const int PIN_IN1 = 7;   // Left motor direction A
const int PIN_IN2 = 6;   // Left motor direction B
const int PIN_IN3 = 5;   // Right motor direction A
const int PIN_IN4 = 4;   // Right motor direction B
const int PIN_ENB = 3;   // Right motor PWM speed control

// --- Visual Output Pin Definition ---
const int PIN_STATUS_LED = 13; // Output #3: ON during sharp turns (S1 or S4)

// --- IR Line Sensor Pin Definitions (YL-70 Digital Outputs) ---
const int PIN_S1 = A0;   // Far-left sensor
const int PIN_S2 = A1;   // Inner-left sensor
const int PIN_S3 = A2;   // Inner-right sensor
const int PIN_S4 = A3;   // Far-right sensor

// --- Control Constants & Thresholds ---
const int LINE_DETECTED_LEVEL = LOW;      // Matte black track = LOW (YL-70 LED OFF)
const int PWM_BASE_SPEED      = 150;      // Forward speed (0-255, ~58.8% duty cycle)
const int PWM_SLIGHT_TURN     = 70;       // Inner wheel speed on gentle curves
const unsigned long LINE_LOST_TIMEOUT_MS = 1500; // Safe shutdown after 1.5 s off-track
const unsigned long LOG_INTERVAL_MS      = 100;  // 10 Hz non-blocking telemetry rate

// --- Finite-State Machine (FSM) States ---
enum RobotState {
  STATE_GO_STRAIGHT,
  STATE_SLIGHT_STEER,
  STATE_SHARP_TURN,
  STATE_FAULT_SAFE
};

RobotState currentState = STATE_GO_STRAIGHT;
unsigned long lastLineSeenMs = 0;
unsigned long lastLogMs = 0;

void setup() {
  Serial.begin(115200);

  // Configure actuator and indicator pins as outputs
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_STATUS_LED, OUTPUT);

  // Configure sensor pins as digital inputs
  pinMode(PIN_S1, INPUT);
  pinMode(PIN_S2, INPUT);
  pinMode(PIN_S3, INPUT);
  pinMode(PIN_S4, INPUT);

  // Set fixed forward polarity on both H-bridges
  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, HIGH);
  digitalWrite(PIN_IN4, LOW);
  digitalWrite(PIN_STATUS_LED, LOW);

  lastLineSeenMs = millis();

  // Print CSV header for Appendix A data logging
  Serial.println("Timestamp_ms,Raw_S1_S4,Processed_Bool,FSM_State,Left_PWM,Right_PWM,LED_D13");
}

void setMotors(int leftPwm, int rightPwm) {
  analogWrite(PIN_ENA, leftPwm);
  analogWrite(PIN_ENB, rightPwm);
}

const char* stateToString(RobotState state) {
  switch (state) {
    case STATE_GO_STRAIGHT:  return "GO_STRAIGHT";
    case STATE_SLIGHT_STEER: return "SLIGHT_STEER";
    case STATE_SHARP_TURN:   return "SHARP_TURN";
    case STATE_FAULT_SAFE:   return "FAULT_SAFE";
    default:                 return "UNKNOWN";
  }
}

void loop() {
  unsigned long now = millis();

  // 1. Sample raw digital logic levels from YL-70 comparator board
  int raw1 = digitalRead(PIN_S1);
  int raw2 = digitalRead(PIN_S2);
  int raw3 = digitalRead(PIN_S3);
  int raw4 = digitalRead(PIN_S4);

  // 2. Convert active-low comparator signals into boolean line-detected flags
  bool s1 = (raw1 == LINE_DETECTED_LEVEL);
  bool s2 = (raw2 == LINE_DETECTED_LEVEL);
  bool s3 = (raw3 == LINE_DETECTED_LEVEL);
  bool s4 = (raw4 == LINE_DETECTED_LEVEL);
  bool anyLineDetected = (s1 || s2 || s3 || s4);

  // Update watchdog timer whenever at least one sensor detects the matte black line
  if (anyLineDetected) {
    lastLineSeenMs = now;
  }

  // 3. Evaluate FSM transitions, closed-loop PWM outputs, and D13 sharp-turn LED
  int leftPwm = 0;
  int rightPwm = 0;
  int ledState = LOW;

  if (!anyLineDetected && (now - lastLineSeenMs >= LINE_LOST_TIMEOUT_MS)) {
    // Fault / line-loss timeout: engage safe stop
    currentState = STATE_FAULT_SAFE;
    leftPwm = 0;
    rightPwm = 0;
    ledState = LOW;
  } else if (s1) {
    // Line on far-left sensor: execute sharp left turn + turn LED ON
    currentState = STATE_SHARP_TURN;
    leftPwm = 0;
    rightPwm = PWM_BASE_SPEED;
    ledState = HIGH;
  } else if (s4) {
    // Line on far-right sensor: execute sharp right turn + turn LED ON
    currentState = STATE_SHARP_TURN;
    leftPwm = PWM_BASE_SPEED;
    rightPwm = 0;
    ledState = HIGH;
  } else if (s2 == s3) {
    // Centered on track (0110) or brief gap (< 1500 ms): drive straight
    currentState = STATE_GO_STRAIGHT;
    leftPwm = PWM_BASE_SPEED;
    rightPwm = PWM_BASE_SPEED;
    ledState = LOW;
  } else if (s2) {
    // Line under inner-left sensor: slight left correction
    currentState = STATE_SLIGHT_STEER;
    leftPwm = PWM_SLIGHT_TURN;
    rightPwm = PWM_BASE_SPEED;
    ledState = LOW;
  } else {
    // Line under inner-right sensor (s3): slight right correction
    currentState = STATE_SLIGHT_STEER;
    leftPwm = PWM_BASE_SPEED;
    rightPwm = PWM_SLIGHT_TURN;
    ledState = LOW;
  }

  // Apply actuator commands
  setMotors(leftPwm, rightPwm);
  digitalWrite(PIN_STATUS_LED, ledState);

  // 4. Non-blocking 10 Hz CSV telemetry log
  if (now - lastLogMs >= LOG_INTERVAL_MS) {
    lastLogMs = now;
    Serial.print(now);
    Serial.print(",");
    Serial.print(raw1); Serial.print("|");
    Serial.print(raw2); Serial.print("|");
    Serial.print(raw3); Serial.print("|");
    Serial.print(raw4);
    Serial.print(",");
    Serial.print(s1); Serial.print("|");
    Serial.print(s2); Serial.print("|");
    Serial.print(s3); Serial.print("|");
    Serial.print(s4);
    Serial.print(",");
    Serial.print(stateToString(currentState));
    Serial.print(",");
    Serial.print(leftPwm);
    Serial.print(",");
    Serial.print(rightPwm);
    Serial.print(",");
    Serial.println(ledState == HIGH ? 1 : 0);
  }
}

