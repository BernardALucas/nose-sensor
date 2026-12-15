#include <Wire.h>

// ===============================
// SELEÇÃO DO MUX FIXO (ALTERE AQUI)
// ===============================
const uint8_t SELECTED_MUX_A = 0; // Escolha de 0 a 3
const uint8_t SELECTED_MUX_B = 0; // Escolha de 0 a 7

const uint8_t ad5282_addresses[4] = {0x2C, 0x2E, 0x2D, 0x2F};

// Mapeamento dos pinos ADC e DPots
const uint8_t ADC_PINS[8] = {A9, A8, A7, A6, A5, A4, A3, A2};

// ===============================
// AD5282 / DIVISOR / VGUARD
// ===============================
const float VDD = 5.79;               // VDD REAL do divisor (platô alto do PWM térmico)
const float VGUARD = 2.50;            // Tensão fixa de guarda nas colunas C2..C5
const float ADC_REF = 5.00;           // Referência do ADC
const float ADC_MAX = 1023.0;         // Resolução máxima do ADC (10 bits)
const float ADC_DIVIDER_RATIO = 0.66; // Proporção entre Vsense e entrada do ADC

// AD5282 de 50 kΩ
const float RAB = 50000.0; // Valor máximo do Dpot
const float RW  = 170.0;   // Valor mínimo do Dpot

// ===============================
// PARÂMETROS DO MÉTODO DE 2 PONTOS
// ===============================
const float R_DPOT_STEP1 = 50000.0; // Primeiro ponto conhecido de excitação (40 kΩ)
const float R_DPOT_STEP2 = 2000.0;  // Segundo ponto conhecido de excitação (4 kΩ)
const uint8_t ADC_SAMPLES = 8;      // Número de amostras para média sincronizada

uint8_t codeStep1;
uint8_t codeStep2;
float R1_real;
float R2_real;

// ===============================
// FUNÇÕES AUXILIARES DE HARDWARE
// ===============================

void setMux(uint8_t muxA, uint8_t muxB)
{
    // MUX A: 2 bits
    digitalWrite(45, (muxA >> 0) & 1);
    digitalWrite(47, (muxA >> 1) & 1);

    // MUX B: 3 bits
    digitalWrite(49, (muxB >> 0) & 1);
    digitalWrite(51, (muxB >> 1) & 1);
    digitalWrite(53, (muxB >> 2) & 1);
}

void setAD5282(uint8_t potIndex, uint8_t value)
{
    if (potIndex > 7) return;

    uint8_t chipIndex = potIndex / 2; // CIs 0, 1, 2 ou 3
    uint8_t channel   = potIndex % 2; // 0 = RDAC1, 1 = RDAC2
    uint8_t instructionByte = (channel == 1) ? 0x80 : 0x00;

    Wire.beginTransmission(ad5282_addresses[chipIndex]);
    Wire.write(instructionByte);
    Wire.write(value);

    byte error = Wire.endTransmission();

    if (error != 0)
    {
        Serial.print(F("Erro I2C DPot "));
        Serial.print(potIndex);
        Serial.print(F(" = "));
        Serial.println(error);
    }
}

float readADC_Synchronized(uint8_t pin)
{
    uint16_t highTimeTicks = ICR1;

    if (highTimeTicks < 30)
    {
        return -1.0;
    }

    uint16_t target = (uint16_t)(highTimeTicks - 4);

    while (TCNT1 > 10) { }
    while (TCNT1 < target) { }

    return (float)analogRead(pin);
}

float readADC_SynchronizedAvg(uint8_t pin, uint8_t samples)
{
    float sum = 0.0;

    for (uint8_t i = 0; i < samples; i++)
    {
        float val = readADC_Synchronized(pin);
        if (val < 0.0) return -1.0;
        sum += val;
    }

    return sum / (float)samples;
}

float adcToVoltage(float adc)
{
    if (adc < 0.0 || adc > ADC_MAX)
        return -1.0;

    return adc * ADC_REF / ADC_MAX;
}

// Cálculo algébrico de 2 pontos com Vguard (elimina a condutância paralela Gc das colunas)
float calculateResistanceTwoPointVguard(float R1, float V1, float R2, float V2, float Vguard)
{
    if (V1 <= 0.0 || V1 >= VDD || V2 <= 0.0 || V2 >= VDD)
        return -1.0;

    float I1 = (VDD - V1) / R1;
    float I2 = (VDD - V2) / R2;

    float numerator   = Vguard * (V2 - V1);
    float denominator = I1 * (V2 - Vguard) - I2 * (V1 - Vguard);

    if (fabs(denominator) < 1e-12)
        return -1.0;

    float Rs = numerator / denominator;

    if (Rs <= 0.0)
        return -1.0;

    return Rs;
}

float dpotToResistance(uint8_t code)
{
    return ((256.0 - code) / 256.0) * RAB + RW;
}

uint8_t resistanceToDpot(float resistance)
{
    if (resistance > RAB) resistance = RAB;
    if (resistance < RW)  resistance = RW;

    float code = 256.0 * (RAB + RW - resistance) / RAB;

    if (code < 0.0)   code = 0.0;
    if (code > 255.0) code = 255.0;

    return (uint8_t)(code + 0.5);
}

// ===============================
// SETUP
// ===============================

void setup()
{
    Serial.begin(9600);
    Serial1.begin(9600);

    // Configuração MUX
    pinMode(45, OUTPUT); pinMode(47, OUTPUT); pinMode(49, OUTPUT);
    pinMode(51, OUTPUT); pinMode(53, OUTPUT);

    setMux(SELECTED_MUX_A, SELECTED_MUX_B);

    // PWM D11 / D12 (Timer1)
    pinMode(11, OUTPUT);
    pinMode(12, OUTPUT);

    TCCR1A = 0;
    TCCR1B = 0;

    TCCR1A |= (1 << WGM11);
    TCCR1B |= (1 << WGM12) | (1 << WGM13);
    TCCR1A |= (1 << COM1A1) | (1 << COM1B1);
    TCCR1B |= (1 << CS11) | (1 << CS10); // Prescaler = 64

    Wire.begin();

    // Pré-calcula os códigos e resistências reais quantizadas dos 2 passos
    codeStep1 = resistanceToDpot(R_DPOT_STEP1);
    codeStep2 = resistanceToDpot(R_DPOT_STEP2);
    R1_real   = dpotToResistance(codeStep1);
    R2_real   = dpotToResistance(codeStep2);

    analogReference(DEFAULT);
    delay(100);

    Serial.print(F("Iniciando medicao 2-pontos (Vguard="));
    Serial.print(VGUARD, 2);
    Serial.print(F("V | MUX A="));
    Serial.print(SELECTED_MUX_A);
    Serial.print(F(", MUX B="));
    Serial.print(SELECTED_MUX_B);
    Serial.println(F(")..."));
}

// ===============================
// LOOP
// ===============================

void loop()
{
    // ------------------------------------------
    // 1. ATUALIZAÇÃO DO PWM
    // ------------------------------------------
    int potFreq = analogRead(A0);
    int potDuty = analogRead(A1);

    float freq = map(potFreq, 0, 1023, 50, 1000);
    float duty = (float)potDuty / 1023.0;

    if (duty < 0.05) duty = 0.05;
    if (duty > 0.95) duty = 0.95;

    ICR1  = (16000000.0 / (64.0 * freq)) - 1;
    OCR1A = duty * ICR1;
    OCR1B = OCR1A;

    // ------------------------------------------
    // 2. MEDIÇÃO CONTÍNUA PELO MÉTODO DE 2 PONTOS
    // ------------------------------------------
    setMux(SELECTED_MUX_A, SELECTED_MUX_B);
    delay(5);

    float Vadc1[8], Vadc2[8];
    float V1_sens[8], V2_sens[8];
    float measuredRs[8];

    // --- PASSO 1: Aplica R1 em todos os 8 canais ---
    for (uint8_t ch = 0; ch < 8; ch++)
    {
        setAD5282(ch, codeStep1);
    }
    delay(10);

    for (uint8_t ch = 0; ch < 8; ch++)
    {
        float adc1 = readADC_SynchronizedAvg(ADC_PINS[ch], ADC_SAMPLES);
        Vadc1[ch] = adcToVoltage(adc1);
        V1_sens[ch] = (Vadc1[ch] < 0.0) ? -1.0 : (Vadc1[ch] / ADC_DIVIDER_RATIO);
    }

    // --- PASSO 2: Aplica R2 em todos os 8 canais ---
    for (uint8_t ch = 0; ch < 8; ch++)
    {
        setAD5282(ch, codeStep2);
    }
    delay(10);

    for (uint8_t ch = 0; ch < 8; ch++)
    {
        float adc2 = readADC_SynchronizedAvg(ADC_PINS[ch], ADC_SAMPLES);
        Vadc2[ch] = adcToVoltage(adc2);
        V2_sens[ch] = (Vadc2[ch] < 0.0) ? -1.0 : (Vadc2[ch] / ADC_DIVIDER_RATIO);
    }

    // --- PASSO 3: Calcula Rs para cada canal ---
    for (uint8_t ch = 0; ch < 8; ch++)
    {
        measuredRs[ch] = calculateResistanceTwoPointVguard(
            R1_real, V1_sens[ch],
            R2_real, V2_sens[ch],
            VGUARD
        );
    }

    // ------------------------------------------
    // 3. IMPRESSÃO NO MONITOR SERIAL
    // ------------------------------------------
    Serial.print(F("[2-PONTOS] MUX A = "));
    Serial.print(SELECTED_MUX_A);
    Serial.print(F(" | MUX B = "));
    Serial.println(SELECTED_MUX_B);

    for (uint8_t ch = 0; ch < 8; ch++)
    {
        Serial.print(F("CH"));
        Serial.print(ch);
        Serial.print(F(" | Rs = "));
        Serial.print(measuredRs[ch], 2);
        Serial.print(F(" ohm | Vadc1 = "));
        Serial.print(Vadc1[ch], 3);
        Serial.print(F(" V | Vadc2 = "));
        Serial.print(Vadc2[ch], 3);
        Serial.println(F(" V"));
    }
    Serial.println();

    // ------------------------------------------
    // 4. ENVIO CSV (BLUETOOTH / Serial1)
    // Formato: MEDID, MUX_A, MUX_B, Rs0..Rs7
    // ------------------------------------------
    Serial1.print(F("MEDID,"));
    Serial1.print(SELECTED_MUX_A);
    Serial1.print(F(","));
    Serial1.print(SELECTED_MUX_B);

    for (uint8_t ch = 0; ch < 8; ch++)
    {
        Serial1.print(F(","));
        Serial1.print(measuredRs[ch], 2);
    }
    Serial1.println();
}