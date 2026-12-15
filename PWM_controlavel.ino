#include <Wire.h>

#define AD5282_ADDR 0x2C

// ===============================
// AD5282
// ===============================
const float VDD = 5.79;       // VDD REAL do divisor
const float ADC_REF = 5.00;   // referência do ADC do Arduino
const float ADC_MAX = 1023.0;
const float ADC_DIVIDER_RATIO = 0.57;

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
    /*
       Espera até estar aproximadamente no
       meio do período HIGH da PWM.
    */

    uint16_t compare = ICR1;

    // Se o duty for muito pequeno, não há
    // espaço suficiente para medir no HIGH.
    if (compare < 20)
        return analogRead(A2);

    /*
       Espera até o início do próximo período.
       TCNT1 está contando de 0 até ICR1.
    */

    while (TCNT1 > 10)
    {
        // espera
    }

    /*
       Agora estamos perto do início do período.

       Queremos medir no meio do HIGH.
       Portanto:

           ponto de medição ≈ OCR1A / 2
    */

    uint16_t target = (uint16_t)(compare-2);

    while (TCNT1 < target)
    {
        // espera
    }

    /*
       Agora estamos aproximadamente no meio
       do período HIGH.

       Fazemos várias leituras.
    */

    const uint8_t N = 1;

    long sum = 0;

    for (uint8_t i = 0; i < N; i++)
    {
        sum += analogRead(A2);
    }

    return (float)sum / N;
}


// ===============================
// CALCULA RESISTÊNCIA
// ===============================

float calculateResistance(float Rref, float adc)
{
    if (adc <= 0.0 || adc >= ADC_MAX )
        return 999999999.0;

    // Tensão que o Arduino realmente mede em A2
    float Vadc = adc * ADC_REF / ADC_MAX;

    // Recupera a tensão original antes do divisor de proteção
    float Vdivisor = Vadc / ADC_DIVIDER_RATIO;

    // Divisor principal:
    //
    // VDD -> Rref -> Vdivisor -> Rs -> GND
    //
    float Rs = Rref * Vdivisor / (VDD - Vdivisor);

    return Rs;
}


// ===============================
// DPOT → RESISTÊNCIA
// ===============================

const float RAB = 50000.0;
const float RW  = 503.0;

float dpotToResistance(uint8_t code)
{
    /*
       Relação assumida anteriormente:

       R_WA = ((256-D)/256) * RAB + RW
    */

    return ((256.0 - code) / 256.0) * RAB + RW;
}


// ===============================
// RESISTÊNCIA → DPOT
// ===============================

uint8_t resistanceToDpot(float resistance)
{
  // Limita a resistência máxima que será configurada no DPOT
    if (resistance > 50000)
        resistance = 50000;

    if (resistance < 0)
        resistance = 0;

    float code =
        256.0 * (RAB + RW - resistance) / RAB;

    if (code < 0)
        code = 0;

    if (code > 255)
        code = 255;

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

    pinMode(2, OUTPUT);
    pinMode(3, OUTPUT);
    pinMode(4, OUTPUT);
    pinMode(5, OUTPUT);
    pinMode(6, OUTPUT);
    pinMode(7, OUTPUT);
    pinMode(8, OUTPUT);

    digitalWrite(2, LOW);
    digitalWrite(3, LOW);
    digitalWrite(4, LOW);
    digitalWrite(5, LOW);
    digitalWrite(6, LOW);
    digitalWrite(7, HIGH);
    digitalWrite(8, HIGH);


    // ---------------------------
    // PWM D9 / Timer1
    // ---------------------------

    pinMode(9, OUTPUT);

    TCCR1A = 0;
    TCCR1B = 0;

    // Fast PWM, TOP = ICR1
    TCCR1A |= (1 << WGM11);
    TCCR1B |= (1 << WGM12) | (1 << WGM13);

    // PWM não-invertido no OC1A (D9)
    TCCR1A |= (1 << COM1A1);

    // Prescaler = 64
    TCCR1B |= (1 << CS11) | (1 << CS10);


    // ---------------------------
    // I2C
    // ---------------------------

    Wire.begin();


    // ---------------------------
    // DPOT inicial
    // ---------------------------

    setAD5282(1, 128);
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
    // Frequência, esse codigo configura apenas valores inteiros, então nossa frequencia sempre tera um valor inteiro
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
    // Calcula duty
    // ---------------------------

    OCR1A =
        duty * ICR1;


    // ==================================================
    // MEDIÇÃO DO DIVISOR
    // ==================================================

    /*
       Rref é a resistência atualmente
       configurada no DPOT.
    */

    uint8_t currentCode = 128;

    // Neste exemplo, estamos usando o código
    // que foi colocado no DPOT.
    float Rref = dpotToResistance(currentCode);


    // ---------------------------
    // ADC sincronizado
    // ---------------------------

    float adc =
        readADC_Synchronized();


    // ---------------------------
    // Calcula Rs
    // ---------------------------

    float Rs =
        calculateResistance(Rref, adc);
    if (Rs < 0)
    {
        Serial.println("Leitura invalida");
        delay(500);
        return;
    }

    // ---------------------------
    // Mostra resultados
    // ---------------------------

    Serial.print("Freq = ");
    Serial.print(freq);

    Serial.print(" Hz | Duty = ");
    Serial.print(duty * 100.0);

    Serial.print(" % | ADC = ");
    Serial.print(adc*5/1023);

    Serial.print(" | Rref = ");
    Serial.print(Rref);

    Serial.print(" ohm | Rs = ");
    Serial.print(Rs);

    Serial.println(" ohm");


    delay(500);
}
