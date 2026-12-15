//essa versão altera apenas a resistencia de um Dpot,

#include <Wire.h>

#define AD5282_ADDR 0x2C

// ===============================
// AD5282 / DIVISOR
// ===============================

const float VDD = 5.79;             // VDD REAL do divisor
const float ADC_REF = 5.00;         // referência do ADC
const float ADC_MAX = 1023.0;
const float ADC_DIVIDER_RATIO = 0.66;

// AD5282 de 50 kΩ
const float RAB = 50000.0;
const float RW  = 503.0;

// ===============================
// PARÂMETROS DO ALGORITMO
// ===============================

// Número máximo de iterações para corrigir o DPOT
const uint8_t MAX_ITERATIONS = 2;

// Se a diferença entre os códigos for menor ou igual
// a este valor, consideramos que convergiu.
const uint8_t CODE_TOLERANCE = 1;

// Código atual do DPOT
uint8_t currentCode = 128;


// ===============================
// ESCREVE NO AD5282
// ===============================

void setAD5282(uint8_t channel, uint8_t value)
{
    Wire.beginTransmission(AD5282_ADDR);

    if (channel == 1)
        Wire.write(0x00);   // RDAC1
    else
        Wire.write(0x80);   // RDAC2

    Wire.write(value);

    byte error = Wire.endTransmission();

    if (error != 0)
    {
        Serial.print("I2C error = ");
        Serial.println(error);
    }
}


// ===============================
// LEITURA SINCRONIZADA DO ADC
// ===============================

float readADC_Synchronized()
{
    uint16_t compare = ICR1;

    // Se o duty for muito pequeno,
    // não há espaço suficiente para medir
    if (compare < 20)
        return analogRead(A9);

    /*
       Espera o início de um novo período.

       TCNT1 conta de 0 até ICR1.
    */

    while (TCNT1 > 10)
    {
        // espera
    }

    /*
       Queremos medir no meio do período HIGH.

       A saída PWM fica HIGH aproximadamente
       entre TCNT1 = 0 e TCNT1 = OCR1A.

       Portanto:
    */

    uint16_t target = (uint16_t)(compare-2);

    while (TCNT1 < target)
    {
        // espera
    }

    /*
       Faz a leitura do ADC.
    */

    const uint8_t N = 1;

    long sum = 0;

    for (uint8_t i = 0; i < N; i++)
    {
        sum += analogRead(A9);
    }

    return (float)sum / N;
}


// ===============================
// CALCULA RESISTÊNCIA DO SENSOR
// ===============================

float calculateResistance(float Rref, float adc)
{
    if (adc <= 0.0 || adc >= ADC_MAX)
        return -1.0;

    // Tensão medida diretamente pelo Arduino
    float Vadc = adc * ADC_REF / ADC_MAX;

    // Recupera a tensão original de Vsens
    // antes do divisor de proteção
    float Vdivisor = Vadc / ADC_DIVIDER_RATIO;

    /*
       Topologia:

             VDD
              |
             Rref
              |
           Vdivisor
              |
             Rs
              |
             GND

       Portanto:

       Vdivisor = VDD * Rs / (Rref + Rs)

       Isolando Rs:

       Rs = Rref * Vdivisor / (VDD - Vdivisor)
    */

    if (Vdivisor <= 0.0 || Vdivisor >= VDD)
        return -1.0;

    float Rs =
        Rref * Vdivisor / (VDD - Vdivisor);

    return Rs;
}


// ===============================
// DPOT → RESISTÊNCIA
// ===============================

float dpotToResistance(uint8_t code)
{
    /*
       Relação assumida:

       R_WA = ((256-D)/256) * RAB + RW
    */

    return ((256.0 - code) / 256.0) * RAB + RW;
}


// ===============================
// RESISTÊNCIA → DPOT
// ===============================

uint8_t resistanceToDpot(float resistance)
{
    /*
       Limita a resistência ao intervalo
       físico aproximado do DPOT.
    */

    if (resistance > 50000.0)
        resistance = 50000.0;

    if (resistance < 0.0)
        resistance = 0.0;

    /*
       Inversão da equação:

       R = ((256-D)/256)*RAB + RW

       D = 256*(RAB + RW - R)/RAB
    */

    float code =
        256.0 * (RAB + RW - resistance) / RAB;

    if (code < 0.0)
        code = 0.0;

    if (code > 255.0)
        code = 255.0;

    return (uint8_t)(code + 0.5);
}


// ===============================
// SETUP
// ===============================

void setup()
{
    Serial.begin(9600);

    // ---------------------------
    // MUX
    // ---------------------------

    pinMode(45, OUTPUT);
    pinMode(47, OUTPUT);
    pinMode(49, OUTPUT);
    pinMode(51, OUTPUT);
    pinMode(53, OUTPUT);

    digitalWrite(45, LOW);
    digitalWrite(47, LOW);
    digitalWrite(49, LOW);
    digitalWrite(51, LOW);
    digitalWrite(53, LOW);



    // ---------------------------
    // PWM D9 / Timer1
    // ---------------------------

    pinMode(11, OUTPUT);
    pinMode(12, OUTPUT);

    TCCR1A = 0;
    TCCR1B = 0;

    // Fast PWM, TOP = ICR1
    TCCR1A |= (1 << WGM11);
    TCCR1B |= (1 << WGM12) | (1 << WGM13);

    // PWM não-invertido no OC1A e OC1B
    TCCR1A |= (1 << COM1A1);
    TCCR1A |= (1 << COM1B1);

    // Prescaler = 64
    TCCR1B |= (1 << CS11) | (1 << CS10);


    // ---------------------------
    // I2C
    // ---------------------------

    Wire.begin();


    // ---------------------------
    // DPOT inicial
    // ---------------------------

    currentCode = 128;

    setAD5282(1, currentCode);
    setAD5282(2, 128);


    // ---------------------------
    // ADC
    // ---------------------------

    analogReference(DEFAULT);

    delay(100);
}


// ===============================
// LOOP
// ===============================

void loop()
{
    // ---------------------------
    // Lê trimpots
    // ---------------------------

    int potFreq = analogRead(A0);
    int potDuty = analogRead(A1);


    // ---------------------------
    // Frequência
    // ---------------------------

    float freq =
        map(potFreq, 0, 1023, 50, 1000);


    // ---------------------------
    // Duty
    // ---------------------------

    float duty =
        ((float)potDuty / 1023.0);

    if (duty < 0.05)
        duty = 0.05;

    if (duty > 0.95)
        duty = 0.95;


    // ---------------------------
    // Calcula TOP
    // ---------------------------

    ICR1 =
        (16000000.0 / (64.0 * freq)) - 1;


    // ---------------------------
    // Calcula DUTY
    // ---------------------------

    OCR1A =
        duty * ICR1;

    OCR1B = OCR1A;


    // ==================================================
    // ALGORITMO ITERATIVO
    // ==================================================

    float Rs = -1.0;
    float Rref = 0.0;
    float adc = 0.0;

    for (uint8_t iteration = 0;
         iteration < MAX_ITERATIONS;
         iteration++)
    {
        // ------------------------------------------
        // 1. Calcula a resistência atual do DPOT
        // ------------------------------------------

        Rref = dpotToResistance(currentCode);


        // ------------------------------------------
        // 2. Faz a leitura do ADC
        // ------------------------------------------

        adc = readADC_Synchronized();


        // ------------------------------------------
        // 3. Calcula a resistência do sensor
        // ------------------------------------------

        Rs = calculateResistance(Rref, adc);


        // ------------------------------------------
        // Verifica se a leitura é válida
        // ------------------------------------------

        if (Rs < 0.0)
        {
            Serial.println("Leitura invalida");
            delay(500);
            return;
        }


        // ------------------------------------------
        // 4. Calcula qual código do DPOT
        //    corresponde à resistência medida
        // ------------------------------------------

        uint8_t newCode =
            resistanceToDpot(Rs);


        // ------------------------------------------
        // Mostra a iteração
        // ------------------------------------------

        Serial.print("Iteracao = ");
        Serial.print(iteration + 1);

        Serial.print(" | ADC = ");
        Serial.print(adc);

        Serial.print(" | Vadc = ");
        Serial.print(adc * ADC_REF / ADC_MAX);

        Serial.print(" V | Rref = ");
        Serial.print(Rref);

        Serial.print(" ohm | Rs = ");
        Serial.print(Rs);

        Serial.print(" ohm | Code = ");
        Serial.print(currentCode);

        Serial.print(" -> ");
        Serial.println(newCode);


        // ------------------------------------------
        // 5. Verifica convergência
        // ------------------------------------------

        if (abs((int)newCode - (int)currentCode)
            <= CODE_TOLERANCE)
        {
            currentCode = newCode;

            setAD5282(1, currentCode);

            Serial.println("DPOT convergiu.");

            break;
        }


        // ------------------------------------------
        // 6. Atualiza o DPOT
        // ------------------------------------------

        currentCode = newCode;

        setAD5282(1, currentCode);

        /*
           Pequeno tempo para o circuito estabilizar
           depois da mudança do DPOT.
        */

        delay(10);
    }


    // ==================================================
    // RESULTADO FINAL
    // ==================================================

    Rref = dpotToResistance(currentCode);

    Serial.println();
    Serial.println("========== RESULTADO ==========");

    Serial.print("Freq = ");
    Serial.print(freq);
    Serial.println(" Hz");

    Serial.print("Duty = ");
    Serial.print(duty * 100.0);
    Serial.println(" %");

    Serial.print("DPOT code = ");
    Serial.println(currentCode);

    Serial.print("Rref = ");
    Serial.print(Rref);
    Serial.println(" ohm");

    Serial.print("Rs = ");
    Serial.print(Rs);
    Serial.println(" ohm");

    Serial.println("===============================");
    Serial.println();


    delay(500);
}
