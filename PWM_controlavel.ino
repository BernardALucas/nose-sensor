#include <Wire.h>

const uint8_t ad5282_addresses[4] = {0x2C, 0x2E, 0x2D, 0x2F}; // os endereços do Dpot 2 e 3 aparentemente estão trocados na placa, o 2 é 10 e o 3 é 01

// Mapeamento dos pinos ADC e DPots
// A9 -> Dpot 0, A8 -> Dpot 1, ..., A2 -> Dpot 7
const uint8_t ADC_PINS[8] = {A9, A8, A7, A6, A5, A4, A3, A2};

// ===============================
// AD5282 / DIVISOR
// ===============================

const float VDD = 5.79;             // VDD REAL do divisor
const float ADC_REF = 5.00;         // Referência do ADC não alterar
const float ADC_MAX = 1023.0;       // referencia do ADC não alterar
const float ADC_DIVIDER_RATIO = 0.66; // proporção entre o Vsense e a entrada do ADC, medir empiricamente

// AD5282 de 50 kΩ
const float RAB = 50000.0; //valor maximo do Dpot
const float RW  = 170.0;  //valor minimo do Dpot, medir impiricamente 

// ===============================
// PARÂMETROS DO ALGORITMO
// ===============================

const uint8_t MAX_ITERATIONS = 2;
const uint8_t CODE_TOLERANCE = 1;

// Armazena os códigos atuais dos 8 DPots
uint8_t currentCodes[8] = {128, 128, 128, 128, 128, 128, 128, 128};

// ===============================
// ESCREVE NO AD5282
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

// ===============================
// LEITURA SINCRONIZADA DO ADC
// ===============================

float readADC_Synchronized(uint8_t pin)
{
    uint16_t highTimeTicks = ICR1;

    // Se o pulso HIGH for menor que ~30 tiques (120 us), 
    // a leitura analogRead (104 us) extrapola o tempo HIGH.
    if (highTimeTicks < 30)
    {
        return -1.0;
    }

    // Alvo: Ponto médio do pulso HIGH
    uint16_t target = (uint16_t)(highTimeTicks-4);

    // Espera início de um novo ciclo (estouro do TCNT1)
    while (TCNT1 > 10) { }

    // Espera chegar ao ponto médio do pulso HIGH
    while (TCNT1 < target) { }

    // Realiza a leitura analógica no pino desejado
    return (float)analogRead(pin);
}

// ===============================
// CALCULA RESISTÊNCIA DO SENSOR
// ===============================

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

// ===============================
// DPOT <-> RESISTÊNCIA
// ===============================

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
// SETUP
// ===============================

void setup()
{
    // Aumentado para 115200 para reduzir o tempo de bloqueio de transmissão
    Serial.begin(115200);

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

    // Inicializa todos os 8 DPots no valor central (128)
    for (uint8_t i = 0; i < 8; i++)
    {
        currentCodes[i] = 128;
        setAD5282(i, currentCodes[i]);
    }

    analogReference(DEFAULT);
    delay(100);
}

// ===============================
// LOOP
// ===============================

void loop()
{
    // ==========================================
    // 1. ATUALIZAÇÃO DO PWM
    // ==========================================

    int potFreq = analogRead(A0);
    int potDuty = analogRead(A1);

    float freq = map(potFreq, 0, 1023, 50, 1000);
    float duty = (float)potDuty / 1023.0;

    if (duty < 0.05) duty = 0.05;
    if (duty > 0.95) duty = 0.95;

    ICR1  = (16000000.0 / (64.0 * freq)) - 1;
    OCR1A = duty * ICR1;
    OCR1B = OCR1A;


    // ==========================================
    // 2. VARREDURA DOS 32 MUX
    // ==========================================

    for (uint8_t muxA = 0; muxA < 4; muxA++)
    {
        for (uint8_t muxB = 0; muxB < 8; muxB++)
        {
            // Seleciona a combinação atual
            setMux(muxA, muxB);

            // Tempo para o circuito estabilizar
            delay(5);


            // ==================================
            // 3. PROCESSA OS 8 CANAIS
            // ==================================

            float measuredRs[8];
            float measuredadc[8];

            for (uint8_t ch = 0; ch < 8; ch++)
            {
                uint8_t pin = ADC_PINS[ch];

                for (uint8_t iteration = 0;
                     iteration < MAX_ITERATIONS;
                     iteration++)
                {
                    float Rref = dpotToResistance(currentCodes[ch]);

                    float adc = readADC_Synchronized(pin);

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

                    measuredadc[ch] = adc;
                    measuredRs[ch] = Rs;

                    uint8_t newCode = resistanceToDpot(Rs);


                    // --------------------------
                    // Verifica convergência
                    // --------------------------

                    if (abs((int)newCode -
                            (int)currentCodes[ch]) <= CODE_TOLERANCE)
                    {
                        currentCodes[ch] = newCode;
                        setAD5282(ch, currentCodes[ch]);
                        break;
                    }


                    // --------------------------
                    // Atualiza DPot
                    // --------------------------

                    currentCodes[ch] = newCode;
                    setAD5282(ch, currentCodes[ch]);

                    delay(10);
                }
            }


            // ==================================
            // 4. MOSTRA RESULTADO
            // ==================================

            Serial.print(F("MUX A = "));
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
                Serial.println(currentCodes[ch]);
            }

            Serial.println();
        }
    }
}
