//controle motor CC
//Disciplina de Projeto Interdisciplinar de Engenharia de Controle e Automação
#include <Arduino.h>
#include <algorithm>
#include "esp_adc_cal.h"

// Estrutura para calibração do ADC
static esp_adc_cal_characteristics_t *adc_chars; // Objeto para armazenar as características de calibração

// ----------------- PINOS -----------------
const int PINO_SENSOR_CORRENTE = 27;
const int PINO_ENCODER_A = 33;
const int PULSOS_POR_ROTACAO = 1024;

// ----------------- Parametro PWM -----------------
const int PINO_PWM = 17;
const int CHANNEL_PWM = 0;
const int FREQUENCIA_PWM = 5000;
const int RESOLUCAO_PWM = 8;

// ----------------- PARAMS SENSOR ACS712 -----------------
const float SENSOR_SENSIBILIDADE = 0.185; // 185 mV/A (5A)
const float SENSOR_OFFSET_VOLTS = 2.5; // será calibrado

// ----------------- FILTROS -----------------
const int numReadings = 200; 
float readings[numReadings]; 
int readIndex = 0; 
float total = 0; 

// ----------------- VARIÁVEIS DE CONTROLE -----------------
float corrente_definitiva = 0.0;
float rpm = 0.0, rad_s = 0.0;
volatile uint32_t pulsos = 0;
unsigned long tempo_anterior_interno = 0;
unsigned long tempo_anterior_externo = 0;
unsigned long tempo_atual = 0;
const unsigned long tempo_malha_interna = 1000;   // 1 ms
const unsigned long tempo_malha_externa = 10000;  // 10 ms

const float setpoint_velocidade = 5000 * 0.10472;

// Controlador corrente
float d_c = 0.0;
int duty_cycle_c = 0;
float u_c = 0.0, ek_c = 0.0, uk_1c = 0.0, ek_1c = 0.0;
// Controlador velocidade
float d_w = 0.0;
float u_w = 0.0, ek_w = 0.0, uk_1w = 0.0, ek_1w = 0.0;
// Ganhos PI
/*float b0_c = 0.109;
float b1_c = 0.0748*b0_c;
float b0_w = 0.111;
float b1_w = 0.222*b0_w;*/

// Ganho PI lento e sem overshoot
/*const float b0_c = 0.083;
const float b1_c = -0.082;
const float b0_w = 0.438;
const float b1_w = -0.432;*/

//Ganho PI para de 1ms e 10ms, rápido, mas com overshoot
const float b0_c = 0.112;
const float b1_c = -0.053;
const float b0_w = 0.572;
const float b1_w = -0.296;

float filtroMediamovel(float newValue);
float lerCorrente();
float controlador_corrente(float ref, float med);
float controlador_velocidade(float ref, float med);
void contarPulsos();

void setup() {
  Serial.begin(115200);

  // --- INICIALIZAÇÃO DA CALIBRAÇÃO DO ADC ---
  adc_chars = (esp_adc_cal_characteristics_t*)calloc(1, sizeof(esp_adc_cal_characteristics_t));
  esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_12, 1100, adc_chars);
  analogSetPinAttenuation(PINO_SENSOR_CORRENTE, ADC_11db);
  analogReadResolution(12);

  pinMode(PINO_ENCODER_A, INPUT);
  attachInterrupt(digitalPinToInterrupt(PINO_ENCODER_A), contarPulsos, RISING);
  ledcSetup(CHANNEL_PWM, FREQUENCIA_PWM, RESOLUCAO_PWM);
  ledcAttachPin(PINO_PWM, CHANNEL_PWM);

  ledcWrite(CHANNEL_PWM, 0);

  delay(10000);
}

void loop() {
  tempo_atual = micros();

  // ---------- Controle Interno (Corrente) ----------
  if (tempo_atual - tempo_anterior_interno >= tempo_malha_interna) {
    tempo_anterior_interno = tempo_atual;
    corrente_definitiva = -(lerCorrente());  
    d_c = controlador_corrente(d_w, corrente_definitiva);
    duty_cycle_c = int(d_c);
    ledcWrite(CHANNEL_PWM, 255*duty_cycle_c/110);
  }

  // ---------- Controle Externo (Velocidade) ----------
  if (tempo_atual - tempo_anterior_externo >= tempo_malha_externa) {
    tempo_anterior_externo = tempo_atual;
    noInterrupts();
    uint32_t pulsosMedidos = pulsos;
    rpm = (pulsosMedidos * 60.0 * 1000000.0) / (PULSOS_POR_ROTACAO * tempo_malha_externa);
    rad_s = rpm * 0.10472;
    pulsos = 0;
    interrupts();

    d_w = controlador_velocidade(setpoint_velocidade, rad_s);

    // Impressão padrão
    Serial.printf("Motor | Corrente: %.3f mA, Vel: %.2f RPM, Ref: %.2f RPM, PWM: %d",
                  corrente_definitiva*1000,
                  rpm,
                  setpoint_velocidade / 0.10472,
                  255*duty_cycle_c/110);
    Serial.println(" ");

    // Impressões para o Teleplot
    Serial.printf(">rpm: %.2f\n", rpm);
    Serial.printf(">ref: %.2f\n", setpoint_velocidade / 0.10472);
    Serial.printf(">corrente_mA: %.2f\n", corrente_definitiva*1000);
    Serial.printf(">pwm: %d\n", 255*duty_cycle_c/110);
  }
}

float filtroMediamovel(float newValue){
  total = total - readings[readIndex];
  readings[readIndex] = newValue;
  total = total + readings[readIndex];
  readIndex = readIndex + 1;

  if(readIndex >= numReadings) readIndex = 0;

  return (float)total/numReadings;
}

float lerCorrente() {
  float adcValor = analogRead(PINO_SENSOR_CORRENTE);

  uint32_t tensao_mV = esp_adc_cal_raw_to_voltage(adcValor, adc_chars);
  float tensao = tensao_mV / 1000.0; 

  float corrente = (tensao - SENSOR_OFFSET_VOLTS) / SENSOR_SENSIBILIDADE;
  float correnteFiltrada = -(filtroMediamovel(corrente))  - 0.560;
  return correnteFiltrada;
}

float controlador_corrente(float r, float y) {
  ek_c = r - y;
  u_c = uk_1c + b0_c * ek_c + b1_c * ek_1c;

  if (u_c > 110) u_c = 110;
  else if (u_c < 0) u_c = 0;

  ek_1c = ek_c;
  uk_1c = u_c;
  return u_c;
}

float controlador_velocidade(float r, float y) {
  ek_w = r - y;
  u_w = uk_1w + b0_w * ek_w + b1_w * ek_1w;

  if (u_w > 5) u_w = 5;
  else if (u_w < 0) u_w = 0;

  ek_1w = ek_w;
  uk_1w = u_w;
  return u_w;
}

void IRAM_ATTR contarPulsos() {
  pulsos++;
}