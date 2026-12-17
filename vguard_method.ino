#include <Wire.h>

// ===============================
// MODOS DE MEDIÇÃO
// ===============================
enum MeasureMode {
    MODE_SWEEP,   // Varredura contínua de toda a matriz (4x5)
    MODE_COLUMN,  // Varredura contínua apenas das 4 linhas de uma coluna (MUX B)
    MODE_SINGLE   // Medição contínua apenas na coordenada selecionada
};

// Coordenada inicial padrão para o modo fixo
const uint8_t SELECTED_MUX_A = 0; // Escolha de 0 a 3
const uint8_t SELECTED_MUX_B = 0; // Escolha de 0 a 4

MeasureMode measureMode = MODE_SINGLE;

// Coordenadas alvo dinâmicas (atualizadas via Bluetooth)
uint8_t targetMuxA = SELECTED_MUX_A; // 0 a 3 (Linhas)
uint8_t targetMuxB = SELECTED_MUX_B; // 0 a 4 (Colunas)

// Flag para interromper a varredura imediatamente ao receber comando
bool abortSweep = false;

const uint8_t ad5282_addresses[4] = {0x2C, 0x2E, 0x2D, 0x2F};

// Mapeamento dos pinos ADC dos canais e das 5 colunas do demux (C0..C4 -> A11..A15)
const uint8_t ADC_PINS[8]    = {A9, A8, A7, A6, A5, A4, A3, A2};
const uint8_t VGUARD_PINS[5] = {A15, A14, A13, A12, A11};

// ===============================
// AD5282 / DIVISOR / ADC
// ===============================
const float VDD = 5.99;               // VDD REAL do divisor (platô alto do PWM térmico)
const float ADC_REF = 5.00;           // Referência do ADC
const float ADC_MAX = 1023.0;         // Resolução máxima do ADC (10 bits)
const float ADC_DIVIDER_RATIO = 0.657; // Proporção entre Vsense e entrada do ADC (não aplicada a A11..A15)

// AD5282 de 50 kΩ
const float RAB = 50000.0; // Valor máximo do Dpot
const float RW  = 170.0;   // Valor mínimo do Dpot

// ===============================
// PARÂMETROS DO MÉTODO DE 2 PONTOS
// ===============================
const float R_DPOT_STEP1 = 48021.56; // Primeiro ponto conhecido de excitação
const float R_DPOT_STEP2 = 4076.25;  // Segundo ponto conhecido de excitação
const uint8_t ADC_SAMPLES = 8;      // Número de amostras (ciclos PWM) para média

// Mude para false se quiser remover a impressão das 5 colunas na USB (economiza ~85 ms/célula a 9600 baud)
const bool PRINT_COL_VOLTAGES = true;

// Janela para ler 13 ADCs em sequência (8 canais + 5 colunas: 13 x ~110 us ≈ 1,43 ms -> 400 ticks de 4 us)
const uint16_t ADC_SEQ_WINDOW_TICKS = 400;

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

// Lê os 8 canais + as 5 colunas (A11..A15) em sequência no mesmo pulso PWM e tira a média em 'samples' ciclos
bool readAllChannelsSynchronizedAvg(float avgAdc[8], float avgVgAdc[5], uint8_t samples)
{
    uint16_t periodTicks = ICR1;

    // Garante que o período do PWM comporte os 13 analogRead() consecutivos
    if (periodTicks <= ADC_SEQ_WINDOW_TICKS + 20)
    {
        return false;
    }

    uint16_t target = (uint16_t)(periodTicks - ADC_SEQ_WINDOW_TICKS);
    uint32_t sum[8]   = {0};
    uint32_t sumVg[5] = {0};

    for (uint8_t s = 0; s < samples; s++)
    {
        while (TCNT1 > 10) { }
        while (TCNT1 < target) { }

        for (uint8_t ch = 0; ch < 8; ch++)
        {
            sum[ch] += analogRead(ADC_PINS[ch]);
        }
        for (uint8_t col = 0; col < 5; col++)
        {
            sumVg[col] += analogRead(VGUARD_PINS[col]);
        }
    }

    for (uint8_t ch = 0; ch < 8; ch++)
    {
        avgAdc[ch] = (float)sum[ch] / (float)samples;
    }
    for (uint8_t col = 0; col < 5; col++)
    {
        avgVgAdc[col] = (float)sumVg[col] / (float)samples;
    }

    return true;
}

float adcToVoltage(float adc)
{
    if (adc < 0.0 || adc > ADC_MAX)
        return -1.0;

    return adc * ADC_REF / ADC_MAX;
}

// Calcula a média de tensão das 4 colunas inativas (ignorando a coluna ativa muxB)
float computeEffectiveVguard(const float vgAdc[5], uint8_t activeCol)
{
    float sumV = 0.0;
    uint8_t count = 0;

    for (uint8_t col = 0; col < 5; col++)
    {
        if (col == activeCol) continue;

        float v = adcToVoltage(vgAdc[col]);
        if (v < 0.0) return -1.0;

        sumV += v;
        count++;
    }

    return (count > 0) ? (sumV / (float)count) : -1.0;
}

// Cálculo algébrico de 2 pontos com Vguard efetivo medido em cada passo (Vg1 e Vg2)
float calculateResistanceTwoPointVguard(
    float R1, float V1, float Vg1,
    float R2, float V2, float Vg2)
{
    if (V1 <= 0.0 || V1 >= VDD || V2 <= 0.0 || V2 >= VDD)
        return -1.0;

    if (Vg1 <= 0.0 || Vg1 >= VDD || Vg2 <= 0.0 || Vg2 >= VDD)
        return -1.0;

    float I1 = (VDD - V1) / R1;
    float I2 = (VDD - V2) / R2;

    float numerator   = (V2 * Vg1) - (V1 * Vg2);
    float denominator = I1 * (V2 - Vg2) - I2 * (V1 - Vg1);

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

void initTwoPointSteps()
{
    codeStep1 = resistanceToDpot(R_DPOT_STEP1);
    codeStep2 = resistanceToDpot(R_DPOT_STEP2);
    R1_real   = dpotToResistance(codeStep1);
    R2_real   = dpotToResistance(codeStep2);

    for (uint8_t ch = 0; ch < 8; ch++)
    {
        setAD5282(ch, codeStep1);
    }
}

// ===============================
// COMUNICAÇÃO BLUETOOTH (Serial1)
// ===============================

void parseCommand(const char* cmd)
{
    // Comando de célula única: "M,2,3" ou "M2,3"
    if (cmd[0] == 'M' || cmd[0] == 'm')
    {
        int newA = -1;
        int newB = -1;

        if (sscanf(cmd + 1, ",%d,%d", &newA, &newB) == 2 ||
            sscanf(cmd + 1, "%d,%d", &newA, &newB) == 2)
        {
            if (newA >= 0 && newA < 4 && newB >= 0 && newB < 5)
            {
                targetMuxA  = (uint8_t)newA;
                targetMuxB  = (uint8_t)newB;
                measureMode = MODE_SINGLE;
                abortSweep  = true;

                Serial.print(F("\n[BT] Modo FIXO selecionado -> MUX A="));
                Serial.print(targetMuxA);
                Serial.print(F(", MUX B="));
                Serial.println(targetMuxB);

                Serial1.print(F("STATUS,MODO_FIXO,"));
                Serial1.print(targetMuxA);
                Serial1.print(F(","));
                Serial1.println(targetMuxB);
            }
        }
    }
    // Comando de varredura de coluna: "B,2" ou "B2"
    else if (cmd[0] == 'B' || cmd[0] == 'b')
    {
        int newB = -1;

        if (sscanf(cmd + 1, ",%d", &newB) == 1 ||
            sscanf(cmd + 1, "%d", &newB) == 1)
        {
            if (newB >= 0 && newB < 5)
            {
                targetMuxB  = (uint8_t)newB;
                measureMode = MODE_COLUMN;
                abortSweep  = true;

                Serial.print(F("\n[BT] Modo COLUNA selecionado -> MUX B="));
                Serial.println(targetMuxB);

                Serial1.print(F("STATUS,MODO_COLUNA,"));
                Serial1.println(targetMuxB);
            }
        }
    }
}

void processBluetoothCommands()
{
    static char cmdBuffer[24];
    static uint8_t cmdIndex = 0;

    while (Serial1.available() > 0)
    {
        char c = (char)Serial1.read();

        if (c == '\r') continue;

        if (cmdIndex == 0 && (c == 'C' || c == 'c'))
        {
            initTwoPointSteps();
            Serial.println(F("\n[BT] Comando de RECALIBRACAO recebido!"));
            Serial1.println(F("STATUS,CALIBRACAO_CONCLUIDA"));
            continue;
        }
        if (cmdIndex == 0 && (c == 'S' || c == 's'))
        {
            measureMode = MODE_SWEEP;
            abortSweep  = true;
            Serial.println(F("\n[BT] Modo VARREDURA (SWEEP) ativado!"));
            Serial1.println(F("STATUS,MODO_SWEEP"));
            continue;
        }

        if (c == '\n')
        {
            cmdBuffer[cmdIndex] = '\0';
            if (cmdIndex > 0)
            {
                parseCommand(cmdBuffer);
            }
            cmdIndex = 0;
        }
        else if (cmdIndex < sizeof(cmdBuffer) - 1)
        {
            cmdBuffer[cmdIndex++] = c;
        }
    }
}

// ===============================
// ROTINA DE MEDIÇÃO DE UMA CÉLULA (8 ADCs + 5 COLUNAS VGUARD)
// ===============================

void processCell(uint8_t muxA, uint8_t muxB)
{
    setMux(muxA, muxB);
    delay(5);

    float adc1[8], adc2[8];
    float vgAdc1[5], vgAdc2[5];
    float V1_sens[8], V2_sens[8];
    float measuredRs[8];

    // --- PASSO 1: Aplica R1 e lê os 8 canais + 5 colunas (A11..A15) em sequência ---
    for (uint8_t ch = 0; ch < 8; ch++)
    {
        setAD5282(ch, codeStep1);
    }
    delay(10);

    bool okStep1 = readAllChannelsSynchronizedAvg(adc1, vgAdc1, ADC_SAMPLES);
    float Vg1 = okStep1 ? computeEffectiveVguard(vgAdc1, muxB) : -1.0;
    for (uint8_t ch = 0; ch < 8; ch++)
    {
        if (!okStep1)
        {
            V1_sens[ch] = -1.0;
        }
        else
        {
            float v1 = adcToVoltage(adc1[ch]);
            V1_sens[ch] = (v1 < 0.0) ? -1.0 : (v1 / ADC_DIVIDER_RATIO);
        }
    }

    // --- PASSO 2: Aplica R2 e lê os 8 canais + 5 colunas (A11..A15) em sequência ---
    for (uint8_t ch = 0; ch < 8; ch++)
    {
        setAD5282(ch, codeStep2);
    }
    delay(10);

    bool okStep2 = readAllChannelsSynchronizedAvg(adc2, vgAdc2, ADC_SAMPLES);
    float Vg2 = okStep2 ? computeEffectiveVguard(vgAdc2, muxB) : -1.0;
    for (uint8_t ch = 0; ch < 8; ch++)
    {
        if (!okStep2)
        {
            V2_sens[ch] = -1.0;
        }
        else
        {
            float v2 = adcToVoltage(adc2[ch]);
            V2_sens[ch] = (v2 < 0.0) ? -1.0 : (v2 / ADC_DIVIDER_RATIO);
        }
    }

    // --- PASSO 3: Calcula Rs para cada canal usando Vg1 e Vg2 médios das colunas inativas ---
    for (uint8_t ch = 0; ch < 8; ch++)
    {
        measuredRs[ch] = calculateResistanceTwoPointVguard(
            R1_real, V1_sens[ch], Vg1,
            R2_real, V2_sens[ch], Vg2
        );
    }

    // ------------------------------------------
    // IMPRESSÃO DOS RESULTADOS VIA SERIAL USB
    // ------------------------------------------
    Serial.print(F("[MEDID] MUX A = "));
    Serial.print(muxA);
    Serial.print(F(" | MUX B = "));
    Serial.println(muxB);

    Serial.print(F("V1: "));
    for (uint8_t ch = 0; ch < 8; ch++)
    {
        Serial.print(V1_sens[ch], 3);
        if (ch < 7) Serial.print(F(" | "));
    }
    Serial.println(F(" V"));

    Serial.print(F("V2: "));
    for (uint8_t ch = 0; ch < 8; ch++)
    {
        Serial.print(V2_sens[ch], 3);
        if (ch < 7) Serial.print(F(" | "));
    }
    Serial.println(F(" V"));

    if (PRINT_COL_VOLTAGES)
    {
        Serial.print(F("Cols Vg1: "));
        for (uint8_t col = 0; col < 5; col++)
        {
            float v = okStep1 ? adcToVoltage(vgAdc1[col]) : -1.0;
            Serial.print(v, 3);
            if (col < 4) Serial.print(F(" | "));
        }
        Serial.println();

        Serial.print(F("Cols Vg2: "));
        for (uint8_t col = 0; col < 5; col++)
        {
            float v = okStep2 ? adcToVoltage(vgAdc2[col]) : -1.0;
            Serial.print(v, 3);
            if (col < 4) Serial.print(F(" | "));
        }
        Serial.println();
    }

    for (uint8_t ch = 0; ch < 8; ch++)
    {
        Serial.print(F("CH"));
        Serial.print(ch);
        Serial.print(F(" | Rs = "));
        Serial.print(measuredRs[ch]);
        Serial.println(F(" ohm"));
    }
    Serial.println();

    // ------------------------------------------
    // ENVIO ESTRUTURADO CSV (BLUETOOTH / Serial1)
    // Formato: MEDID, MUX_A, MUX_B, Rs0..Rs7
    // ------------------------------------------
    Serial1.print(F("MEDID,"));
    Serial1.print(muxA);
    Serial1.print(F(","));
    Serial1.print(muxB);

    for (uint8_t ch = 0; ch < 8; ch++)
    {
        Serial1.print(F(","));
        Serial1.print(measuredRs[ch], 2);
    }
    Serial1.println();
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

    setMux(targetMuxA, targetMuxB);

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
    Wire.setClock(400000); // I2C Fast Mode (400 kHz)

    initTwoPointSteps();

    analogReference(DEFAULT);
    delay(100);

    Serial.println(F("Iniciando em MODO DE MEDICAO (8 ADCs + 5 colunas Vguard em A11..A15)..."));
    Serial1.print(F("STATUS,MODO_FIXO,"));
    Serial1.print(targetMuxA);
    Serial1.print(F(","));
    Serial1.println(targetMuxB);
}

// ===============================
// LOOP
// ===============================

void loop()
{
    processBluetoothCommands();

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
    OCR1A = 0 * ICR1;
    OCR1B = OCR1A;

    // ------------------------------------------
    // 2. EXECUÇÃO DA MEDIÇÃO CONFORME O MODO ATIVO
    // ------------------------------------------
    abortSweep = false;

    if (measureMode == MODE_SWEEP)
    {
        for (uint8_t muxA = 0; muxA < 4; muxA++)
        {
            for (uint8_t muxB = 0; muxB < 5; muxB++)
            {
                processBluetoothCommands();
                if (abortSweep) break;

                processCell(muxA, muxB);
            }
            if (abortSweep) break;
        }
    }
    else if (measureMode == MODE_COLUMN)
    {
        for (uint8_t muxA = 0; muxA < 4; muxA++)
        {
            processBluetoothCommands();
            if (abortSweep) break;

            processCell(muxA, targetMuxB);
        }
    }
    else if (measureMode == MODE_SINGLE)
    {
        processCell(targetMuxA, targetMuxB);
    }
}
