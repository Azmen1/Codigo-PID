#define ENCODER_PIN 2
#define EEP 3   // Enable / Sleep (NOTE: for DRV8833 nSLEEP, tie HIGH and send PWM on IN1/IN2 using PWM-capable pins)
#define IN1 4   // Direction 1 (on Arduino Uno, pin 4 has NO PWM; PWM pins: 3, 5, 6, 9, 10, 11)
#define IN2 5   // Direction 2

// Encoder and sampling configuration
const float PULSOS_POR_VOLTA = 12.0f;              // CHANGE counts rising & falling edges; for a 12 PPR encoder, use 24.0f or RISING
const unsigned long INTERVALO_PID_MS = 100;        // PID update period (ms)
const unsigned long INTERVALO_SERIAL_MS = 200;     // Serial Plotter output period (ms)
const unsigned long DEBOUNCE_PULSO_US = 1500UL;    // Reject glitches/EMI/bounce < 1.5 ms (supports up to ~349 rad/s / ~3330 RPM)
const unsigned long TIMEOUT_PARADO_US = 1500000UL; // 1.5 s without pulses -> motor stopped (measures down to ~0.35 rad/s)
const float DERIV_FILTER_ALPHA = 0.25f;            // Low-pass filter factor for the derivative term (0.0 to 1.0)
const float MAX_DT_INTEGRACAO_S = 0.5f;            // Caps integration dt if loop() stalls temporarily

// PID gains (tuned for Ts = 100 ms with hybrid M/T measurement)
// Previous tuning reference (Ts = 3000 ms, Ku = 9.05, Pu = 6.0):
// ZN P:   Kp = 4.525
// ZN PI:  Ti = 5.0;  Kp = 4.0725;   Ki = 0.8145
// ZN PID: Ti = 5.0;  Td = 0.75;     Kp = 5.43;      Ki = 1.086;      Kd = 4.0725
// TL PI:  Ti = 13.2; Kp = 2.828125; Ki = 0.21425189
// TL PID: Ti = 13.2; Td = 0.95238095; Kp = 4.11363636; Ki = 0.31163912; Kd = 3.91774892 (Kp * Td)
float kp = 5.0f;
float ki = 10.0f;
float kd = 0.25f;

// Control parameters
float setPoint = 20.0f; // rad/s (also adjustable live over Serial, e.g. "15\n" or "0\n")
const float MAX_SETPOINT_RADS = 300.0f;

// Non-blocking fixed-size buffer for live Serial setpoint input (no dynamic String allocation)
char serialBuf[16];
byte serialIdx = 0;

float integralSum = 0.0f;
float integralMax = (ki > 0.0f) ? (255.0f / ki) : 0.0f;
float previousMedicao = 0.0f;
bool firstPIDRun = true;

// Timing
unsigned long lastPID = 0;
unsigned long lastSerial = 0;

// Controller state variables
float error = 0.0f;
float controleExit = 0.0f;
float proporcional = 0.0f;
float integral = 0.0f;
float derivative = 0.0f;

// Angular velocity (rad/s) — hybrid M/T measurement (pulse count + exact micros() timing)
volatile unsigned long pulsos = 0;
volatile unsigned long primeiroPulsoUs = 0;
volatile unsigned long ultimoPulsoUs = 0;
volatile unsigned long ultimoPulsoValidoUs = 0;
volatile bool temPulsoValidoIsr = false;
unsigned long ultimoPulsoAnteriorUs = 0;
bool temPulsoAnterior = false;
float rads = 0.0f;

// Function prototypes
float PID(float sp, float medicao, float deltaTime);
void setMotor(int velocidade);
void lerSetpointSerial();

// External interrupt handler to count encoder pulses with EMI/bounce rejection
void pulse_count() {
  unsigned long tNow = micros();
  if (temPulsoValidoIsr && (tNow - ultimoPulsoValidoUs) < DEBOUNCE_PULSO_US) {
    return;
  }
  ultimoPulsoValidoUs = tNow;
  temPulsoValidoIsr = true;
  if (pulsos == 0) {
    primeiroPulsoUs = tNow;
  }
  ultimoPulsoUs = tNow;
  pulsos++;
}

void setup() {
  Serial.begin(9600);

  pinMode(ENCODER_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), pulse_count, CHANGE);

  pinMode(EEP, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  setMotor(0);
  lastPID = millis();
  lastSerial = lastPID;
}

void loop() {
  lerSetpointSerial();

  unsigned long now = millis();
  unsigned long elapsedMs = now - lastPID;

  if (elapsedMs >= INTERVALO_PID_MS) {
    // Atomic snapshot of pulses and timestamps accumulated in this interval
    noInterrupts();
    unsigned long pulsosLidos = pulsos;
    unsigned long primUs = primeiroPulsoUs;
    unsigned long ultUs = ultimoPulsoUs;
    pulsos = 0;
    interrupts();

    unsigned long nowUs = micros();
    float deltaTime = elapsedMs / 1000.0f;
    lastPID = now;

    // Hybrid M/T measurement: exact inter-pulse timing eliminates fixed-window quantization
    if (pulsosLidos > 0) {
      if (temPulsoAnterior) {
        unsigned long dtUs = ultUs - ultimoPulsoAnteriorUs;
        if (dtUs > 0) {
          rads = (2.0f * PI) * (pulsosLidos / (PULSOS_POR_VOLTA * (dtUs / 1000000.0f)));
        }
      } else if (pulsosLidos >= 2) {
        unsigned long dtUs = ultUs - primUs;
        if (dtUs > 0) {
          rads = (2.0f * PI) * ((pulsosLidos - 1) / (PULSOS_POR_VOLTA * (dtUs / 1000000.0f)));
        }
      }
      ultimoPulsoAnteriorUs = ultUs;
      temPulsoAnterior = true;
    } else if (temPulsoAnterior) {
      unsigned long semPulsoUs = nowUs - ultimoPulsoAnteriorUs;
      if (semPulsoUs >= TIMEOUT_PARADO_US) {
        rads = 0.0f;
        temPulsoAnterior = false;
        noInterrupts();
        if (pulsos == 0) {
          temPulsoValidoIsr = false;
        }
        interrupts();
      } else if (semPulsoUs > 0) {
        // Physical upper-bound decay while waiting for the next pulse (smooths deceleration)
        float radsMax = (2.0f * PI) / (PULSOS_POR_VOLTA * (semPulsoUs / 1000000.0f));
        if (rads > radsMax) {
          rads = radsMax;
        }
      }
    } else {
      rads = 0.0f;
    }

    float uFloat = PID(setPoint, rads, deltaTime);
    int u = (int)(uFloat + 0.5f);
    setMotor(u);

    // Serial Plotter-compatible telemetry (throttled to avoid saturating 9600 baud)
    if (now - lastSerial >= INTERVALO_SERIAL_MS) {
      lastSerial = now;
      Serial.print("Setpoint:");
      Serial.print(setPoint);
      Serial.print(",Medido:");
      Serial.print(rads);
      Serial.print(",PWM:");
      Serial.println(u);
    }
  }
}

float PID(float sp, float medicao, float deltaTime) {
  if (deltaTime <= 0.0f) {
    return controleExit;
  }

  // Clean stop when setpoint <= 0 (unidirectional control)
  if (sp <= 0.0f) {
    error = -medicao;
    proporcional = 0.0f;
    integralSum = 0.0f;
    integral = 0.0f;
    derivative = 0.0f;
    controleExit = 0.0f;
    previousMedicao = medicao;
    firstPIDRun = true;
    return 0.0f;
  }

  error = sp - medicao;

  // Proportional term
  proporcional = kp * error;

  // Derivative on measurement (avoids derivative kick) with low-pass filter
  if (firstPIDRun) {
    derivative = 0.0f;
    firstPIDRun = false;
  } else {
    float rawDerivative = -kd * ((medicao - previousMedicao) / deltaTime);
    derivative = DERIV_FILTER_ALPHA * rawDerivative + (1.0f - DERIV_FILTER_ALPHA) * derivative;
  }

  // Integral term with conditional anti-windup (freeze integration while saturated)
  if (ki > 0.0f) {
    integralMax = 255.0f / ki;
    float uTentativa = proporcional + (ki * integralSum) + derivative;
    bool saturadoAlto = (uTentativa >= 255.0f && error > 0.0f);
    bool saturadoBaixo = (uTentativa <= 0.0f && error < 0.0f);

    if (!saturadoAlto && !saturadoBaixo) {
      float dtIntegracao = (deltaTime > MAX_DT_INTEGRACAO_S) ? MAX_DT_INTEGRACAO_S : deltaTime;
      integralSum += error * dtIntegracao;
      integralSum = constrain(integralSum, 0.0f, integralMax);
    }
    integral = ki * integralSum;
  } else {
    integralSum = 0.0f;
    integral = 0.0f;
  }

  controleExit = proporcional + integral + derivative;
  previousMedicao = medicao;

  controleExit = constrain(controleExit, 0.0f, 255.0f);
  return controleExit;
}

void lerSetpointSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialIdx > 0) {
        serialBuf[serialIdx] = '\0';
        char* endPtr = NULL;
        float novoSp = (float)strtod(serialBuf, &endPtr);
        if (endPtr != serialBuf && !isnan(novoSp) && !isinf(novoSp)) {
          if (novoSp < 0.0f) novoSp = 0.0f;
          if (novoSp > MAX_SETPOINT_RADS) novoSp = MAX_SETPOINT_RADS;
          setPoint = novoSp;
        }
        serialIdx = 0;
      }
    } else if (serialIdx < (sizeof(serialBuf) - 1)) {
      if ((c >= '0' && c <= '9') || c == '.' || c == '-' || c == '+') {
        serialBuf[serialIdx++] = c;
      }
    }
  }
}

void setMotor(int velocidade) {
  velocidade = constrain(velocidade, -255, 255);

  if (velocidade > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(EEP, velocidade);
  } else if (velocidade < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(EEP, -velocidade);
  } else {
    // Coast motor
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(EEP, 0);
  }
}
