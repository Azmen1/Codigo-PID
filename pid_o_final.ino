#define ENCODER_PIN 2
#define EEP 3   // Enable / Sleep (OBS: se for DRV8833 nSLEEP, manter HIGH e enviar PWM em IN1/IN2 em pinos PWM)
#define IN1 4   // Sentido 1 (no Arduino Uno, pino 4 NAO tem PWM; pinos PWM: 3, 5, 6, 9, 10, 11)
#define IN2 5   // Sentido 2

// Configurações do encoder e amostragem
const float PULSOS_POR_VOLTA = 12.0f;           // Com CHANGE conta subida e descida; se o encoder tem 12 PPR, use 24.0f ou RISING
const unsigned long INTERVALO_PID_MS = 100;       // Período de atualização do PID (ms)
const unsigned long INTERVALO_SERIAL_MS = 200;    // Período de envio para Serial Plotter (ms)
const unsigned long DEBOUNCE_PULSO_US = 1500UL;   // Rejeita glitches/EMI/bounce < 1,5 ms (suporta até ~349 rad/s / ~3330 RPM)
const unsigned long TIMEOUT_PARADO_US = 1500000UL; // 1,5 s sem pulsos -> motor parado (permite medir até ~0,35 rad/s)
const float DERIV_FILTER_ALPHA = 0.25f;           // Filtro passa-baixa do termo derivativo (0.0 a 1.0)
const float MAX_DT_INTEGRACAO_S = 0.5f;           // Limita passo integral se o loop() travar temporariamente

// Constantes PID (otimizadas para Ts = 100 ms com medição híbrida M/T)
// Histórico de testes anteriores (Ts = 3000 ms, Ku = 9.05, Pu = 6.0):
// ZN P:   Kp = 4.525
// ZN PI:  Ti = 5.0;  Kp = 4.0725;   Ki = 0.8145
// ZN PID: Ti = 5.0;  Td = 0.75;     Kp = 5.43;      Ki = 1.086;      Kd = 4.0725
// TL PI:  Ti = 13.2; Kp = 2.828125; Ki = 0.21425189
// TL PID: Ti = 13.2; Td = 0.95238095; Kp = 4.11363636; Ki = 0.31163912; Kd = 3.91774892 (Kp * Td)
float kp = 5.0f;
float ki = 10.0f;
float kd = 0.25f;

// Parâmetros de controle
float setPoint = 20.0f; // rad/s (também ajustável ao vivo via Serial, ex: "15\n" ou "0\n")
const float MAX_SETPOINT_RADS = 300.0f;

// Buffer não-bloqueante para leitura de setpoint via Serial (sem String dinâmica)
char serialBuf[16];
byte serialIdx = 0;

float integralSum = 0.0f;
float integralMax = (ki > 0.0f) ? (255.0f / ki) : 0.0f;
float previousMedicao = 0.0f;
bool firstPIDRun = true;

// Tempo
unsigned long lastPID = 0;
unsigned long lastSerial = 0;

// Variáveis do controlador
float error = 0.0f;
float controleExit = 0.0f;
float proporcional = 0.0f;
float integral = 0.0f;
float derivative = 0.0f;

// Velocidade (rad/s) — medição híbrida M/T (pulsos + tempo exato via micros())
volatile unsigned long pulsos = 0;
volatile unsigned long primeiroPulsoUs = 0;
volatile unsigned long ultimoPulsoUs = 0;
volatile unsigned long ultimoPulsoValidoUs = 0;
volatile bool temPulsoValidoIsr = false;
unsigned long ultimoPulsoAnteriorUs = 0;
bool temPulsoAnterior = false;
float rads = 0.0f;

// Protótipos
float PID(float sp, float medicao, float deltaTime);
void setMotor(int velocidade);
void lerSetpointSerial();

// Função de interrupção para contar pulsos com rejeição de EMI/bounce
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
    // Leitura atômica dos pulsos e timestamps acumulados no intervalo
    noInterrupts();
    unsigned long pulsosLidos = pulsos;
    unsigned long primUs = primeiroPulsoUs;
    unsigned long ultUs = ultimoPulsoUs;
    pulsos = 0;
    interrupts();

    unsigned long nowUs = micros();
    float deltaTime = elapsedMs / 1000.0f;
    lastPID = now;

    // Medição híbrida M/T: usa tempo exato entre pulsos (elimina quantização da janela)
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
        // Limite superior físico enquanto aguarda próximo pulso (suaviza desaceleração)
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

    // Saída compatível com o Serial Plotter (cadenciada para não saturar 9600 baud)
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

  // Parada limpa quando setpoint <= 0 (controle unidirecional)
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

  // Termo proporcional
  proporcional = kp * error;

  // Termo derivativo sobre a medição (evita derivative kick) com filtro passa-baixa
  if (firstPIDRun) {
    derivative = 0.0f;
    firstPIDRun = false;
  } else {
    float rawDerivative = -kd * ((medicao - previousMedicao) / deltaTime);
    derivative = DERIV_FILTER_ALPHA * rawDerivative + (1.0f - DERIV_FILTER_ALPHA) * derivative;
  }

  // Termo integral com anti-windup condicional (integração congelada na saturação)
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
    // Soltar motor (coast)
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(EEP, 0);
  }
}
