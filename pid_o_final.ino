#define encoder 2
#define EEP 3   // acorda
#define IN1 4   // pwm
#define IN2 5   // sentido

//Constantes
float kp = 4.11363636364, ki = 0.31163911845, kd = 2.69345238095; // Ku = 9.05 é o valor Pu = 6 Arredondei 0.002
//ZN P: Kp = 4.525 Não Funciona / PI: Ti = 5; Kp = 4.0725; Ki = 0.8145 Muito Ruído/ PID: Ti = 5; Td = 0.75; Kp = 5.43; Ki = 1.086; Kd = 4.0725 Melhor, Mas Ainda Tem Ruído
//TL PI: Ti = 13.2; Kp = 2.828125; Ki = 0.21425189393 Melhor Que ZN, Mas Possui Ruído/ PID: Ti = 13.2; Td = 0.95238095238; Kp = 4.11363636364; Ki = 0.31163911845; Kd = 2.69345238095 Mais Estável de Todos, Mas Demora Mais
//Parâmetros
float _setPoint = 20.0;

float integralSum = 0.0, integralMax = 255.0 / ki; //soma integral
float previousError = 0.0; //erro anterior

//Tempo
unsigned long lastPID, deltaTime, lastRads, lastMed;

//Erros
float error, controleExit;

//Saida
float proporcional, integral, derivative;

//Rad/s
volatile int pulsos;
float rads, m_rads, s_rads;

void setup(){
  Serial.begin(9600);
  pinMode(encoder, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoder), pulse_count, CHANGE);

  pinMode(EEP, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  lastPID = lastRads = lastMed = millis();
}

//Função para contar os pulsos
void pulse_count(){
  pulsos++;
}

void loop() {
  while (millis() - lastMed <= 60000){
    if (millis() - lastRads >= 1000){
      rads = (2 * PI) * (pulsos / (12 * 1));
      pulsos = 0;
      s_rads += rads;
      m_rads = s_rads / 3;
      Serial.println(m_rads);
      lastRads = millis();
    } 
    if (millis() - lastPID >= 3000){
      int u = PID(_setPoint, rads, millis());
      setMotor(u);
      s_rads = 0;
    } 
  }
  kp += 0;
  lastMed = millis(); 
}

float PID(float _setPoint, float _rads, int _time){

  deltaTime = (_time - lastPID) / 1000.0;
  error = _setPoint - _rads;
  integralSum += error * deltaTime;

  proporcional = kp * error;
  integral = ki * integralSum;
  derivative = kd * ((error - previousError) / deltaTime);

  controleExit = proporcional + integral + derivative;
  previousError = error;

  lastPID = millis();
  if (controleExit < 0) {controleExit = 0;};
  if (controleExit > 255) {controleExit = 255;}; 
  return controleExit;
}

void setMotor(int velocidade) {
  if (velocidade > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(EEP, velocidade);
  } 
  else if (velocidade < 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(EEP, velocidade);
  } 
  else {
    // freio eletrônico (ou soltar motor)
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(EEP, 0);
  }
}
