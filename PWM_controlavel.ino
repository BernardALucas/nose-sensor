#include <Wire.h>

// ===============================
// MÁQUINA DE ESTADOS E MODOS
// ===============================
enum SystemState {
    STATE_CALIBRATION,
    STATE_MEASUREMENT
};

enum MeasureMode {
    MODE_SWEEP,   // Varredura contínua de toda a matriz (4x5)
    MODE_COLUMN,  // Varredura contínua apenas das 4 linhas de uma coluna (MUX B)
    MODE_SINGLE   // Medição contínua apenas na coordenada selecionada
};

SystemState currentState = STATE_CALIBRATION;
MeasureMode measureMode  = MODE_SINGLE;

// Coordenada alvo para os modos fixo (MODE_SINGLE) e coluna (MODE_COLUMN)
uint8_t targetMuxA = 0; // 0 a 3 (Linhas)
uint8_t targetMuxB = 0; // 0 a 4 (Colunas)

// Flag para interromper a varredura imediatamente ao receber comando
bool abortSweep = false;

const uint8_t ad5282_addresses[4] = {0x2C, 0x2E, 0x2D, 0x2F};

// Mapeamento dos pinos ADC e DPots
const uint8_t ADC_PINS[8] = {A9, A8, A7, A6, A5, A4, A3, A2};

// ===============================
// AD5282 / DIVISOR
// ===============================
const float VDD = 5.79;               // VDD REAL do divisor
const float ADC_REF = 5.00;           // Referência do ADC
const float ADC_MAX = 1023.0;         // Resolução máxima do ADC (10 bits)
const float ADC_DIVIDER_RATIO = 0.66; // Proporção entre Vsense e entrada do ADC

// AD5282 de 50 kΩ
const float RAB = 50000.0; // Valor máximo do Dpot
const float RW  = 170.0;   // Valor mínimo do Dpot

// ===============================
// PARÂMETROS DO ALGORITMO
// ===============================
const uint8_t MAX_ITERATIONS = 2;
const uint8_t CODE_TOLERANCE = 1;

// Matriz de calibração: armazena os códigos de DPot para cada [MUX A][MUX B][Canal CH]
// 4 x 8 x 8 = 256 bytes mantidos na RAM
uint8_t calibratedCodes[4][8][8];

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

float calculateResistance(float Rref, float adc)
{
    if (adc <= 0.0 || adc >= ADC_MAX)
        return -1.0;

    float Vadc = adc * ADC_REF / ADC_MAX;
    float Vdivisor = Vadc / ADC_DIVIDER_RATIO;

    if (Vdivisor <= 0.0 || Vdivisor >= VDD)
        return -1.0;

    float Rs = Rref * Vdivisor / (VDD - Vdivisor);
    return Rs;
}

float dpotToResistance(uint8_t code)
{
    return ((256.0 - code) / 256.0) * RAB + RW;
}

uint8_t resistanceToDpot(float resistance)
{
    if (resistance > 50000.0) resistance = 50000.0;
    if (resistance < 0.0)     resistance = 0.0;

    float code = 256.0 * (RAB + RW - resistance) / RAB;

    if (code < 0.0)   code = 0.0;
    if (code > 255.0) code = 255.0;

    return (uint8_t)(code + 0.5);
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

        // Comandos imediatos de 1 caractere ('C' = Calibrar, 'S' = Sweep completo)
        if (cmdIndex == 0 && (c == 'C' || c == 'c'))
        {
            currentState = STATE_CALIBRATION;
            abortSweep   = true;
            Serial.println(F("\n[BT] Comando de RECALIBRAÇÃO recebido!"));
            Serial1.println(F("STATUS,RECALIBRANDO"));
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

        // Acumula comandos multi-caractere até '\n' (ex: "M,1,2\n" ou "B,2\n")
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
// ROTINA DE CALIBRAÇÃO / MEDIÇÃO DE UMA CÉLULA
// ===============================

void processCell(uint8_t muxA, uint8_t muxB)
{
    setMux(muxA, muxB);
    delay(5);

    float measuredRs[8];

    // ==========================================
    // ESTADO 1: CALIBRAÇÃO ADAPTATIVA
    // ==========================================
    if (currentState == STATE_CALIBRATION)
    {
        for (uint8_t ch = 0; ch < 8; ch++)
        {
            uint8_t pin = ADC_PINS[ch];
            uint8_t currentCode = calibratedCodes[muxA][muxB][ch];
            measuredRs[ch] = -1.0;

            for (uint8_t iteration = 0; iteration < MAX_ITERATIONS; iteration++)
            {
                float Rref = dpotToResistance(currentCode);
                float adc  = readADC_Synchronized(pin);

                if (adc < 0.0)
                {
                    measuredRs[ch] = -1.0;
                    break;
                }

                float Rs = calculateResistance(Rref, adc);

                if (Rs < 0.0)
                {
                    measuredRs[ch] = -1.0;
                    break;
                }

                measuredRs[ch] = Rs;

                uint8_t newCode = resistanceToDpot(Rs);

                if (abs((int)newCode - (int)currentCode) <= CODE_TOLERANCE)
                {
                    currentCode = newCode;
                    setAD5282(ch, currentCode);
                    break;
                }

                currentCode = newCode;
                setAD5282(ch, currentCode);
                delay(10);
            }

            // Salva o valor otimizado na matriz de memória
            calibratedCodes[muxA][muxB][ch] = currentCode;
        }
    }
    // ==========================================
    // ESTADO 2: MEDIÇÃO APENAS (SEM ADAPTAÇÃO)
    // ==========================================
    else if (currentState == STATE_MEASUREMENT)
    {
        // Carrega os DPots pré-calibrados para esta combinação de MUX
        for (uint8_t ch = 0; ch < 8; ch++)
        {
            setAD5282(ch, calibratedCodes[muxA][muxB][ch]);
        }
        delay(2); // Tempo curto para estabilização dos DPots

        // Mede cada canal sem reajustar os DPots
        for (uint8_t ch = 0; ch < 8; ch++)
        {
            uint8_t pin  = ADC_PINS[ch];
            uint8_t code = calibratedCodes[muxA][muxB][ch];
            float Rref   = dpotToResistance(code);

            float adc = readADC_Synchronized(pin);

            if (adc < 0.0)
            {
                measuredRs[ch] = -1.0;
            }
            else
            {
                measuredRs[ch] = calculateResistance(Rref, adc);
            }
        }
    }

    // ------------------------------------------
    // IMPRESSÃO DOS RESULTADOS VIA SERIAL USB
    // ------------------------------------------
    Serial.print(F("["));
    Serial.print(currentState == STATE_CALIBRATION ? F("CALIB") : F("MEDID"));
    Serial.print(F("] MUX A = "));
    Serial.print(muxA);
    Serial.print(F(" | MUX B = "));
    Serial.println(muxB);

    for (uint8_t ch = 0; ch < 8; ch++)
    {
        Serial.print(F("CH"));
        Serial.print(ch);
        Serial.print(F(" | Rs = "));
        Serial.print(measuredRs[ch]);
        Serial.print(F(" ohm | DPot = "));
        Serial.println(calibratedCodes[muxA][muxB][ch]);
    }
    Serial.println();

    // ------------------------------------------
    // ENVIO ESTRUTURADO CSV (BLUETOOTH / Serial1)
    // Formato: ESTADO, MUX_A, MUX_B, Rs0..Rs7
    // ------------------------------------------
    Serial1.print(currentState == STATE_CALIBRATION ? F("CALIB,") : F("MEDID,"));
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
    digitalWrite(45, LOW); digitalWrite(47, LOW); digitalWrite(49, LOW);
    digitalWrite(51, LOW); digitalWrite(53, LOW);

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

    // Inicializa toda a matriz de calibração com o valor central (128)
    for (uint8_t a = 0; a < 4; a++)
    {
        for (uint8_t b = 0; b < 8; b++)
        {
            for (uint8_t ch = 0; ch < 8; ch++)
            {
                calibratedCodes[a][b][ch] = 128;
            }
        }
    }

    analogReference(DEFAULT);
    delay(100);

    Serial.println(F("Iniciando no ESTADO DE CALIBRAÇÃO (Sweep completo)..."));
    Serial1.println(F("STATUS,INICIANDO_CALIBRACAO"));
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
    OCR1A = duty * ICR1;
    OCR1B = OCR1A;

    // ------------------------------------------
    // 2. EXECUÇÃO DA CALIBRAÇÃO OU MEDIÇÃO
    // ------------------------------------------
    abortSweep = false;

    // A calibração sempre varre toda a matriz (4 x 5);
    // A medição varre tudo se estiver em MODE_SWEEP.
    if (currentState == STATE_CALIBRATION || measureMode == MODE_SWEEP)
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

        // Conclui a calibração somente se a varredura não foi interrompida
        if (currentState == STATE_CALIBRATION && !abortSweep)
        {
            currentState = STATE_MEASUREMENT;
            Serial.println(F("============================================="));
            Serial.println(F(" CALIBRAÇÃO CONCLUÍDA! ENTRANDO EM MEDIÇÃO   "));
            Serial.println(F("=============================================\n"));
            Serial1.println(F("STATUS,CALIBRACAO_CONCLUIDA"));
        }
    }
    else if (measureMode == MODE_COLUMN)
    {
        // Varre apenas as 4 linhas (MUX A) da coluna (MUX B) selecionada
        for (uint8_t muxA = 0; muxA < 4; muxA++)
        {
            processBluetoothCommands();
            if (abortSweep) break;

            processCell(muxA, targetMuxB);
        }
    }
    else if (measureMode == MODE_SINGLE)
    {
        // Mede continuamente apenas a coordenada selecionada pelo Bluetooth
        processCell(targetMuxA, targetMuxB);
    }
}
