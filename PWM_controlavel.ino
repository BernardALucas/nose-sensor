#include <Wire.h>
#define AD5282_ADDR 0x2C

void setAD5282(uint8_t channel, uint8_t value)
{
    Wire.beginTransmission(AD5282_ADDR);

    if (channel == 1)
        Wire.write(0x00);   // RDAC1
    else
        Wire.write(0x80);   // RDAC2

    Wire.write(value);

    Wire.endTransmission();
}

void setup() {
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

  pinMode(9, OUTPUT);

  // Timer1
  TCCR1A = 0;
  TCCR1B = 0;

  // Fast PWM, TOP = ICR1
  TCCR1A |= (1 << WGM11);
  TCCR1B |= (1 << WGM12) | (1 << WGM13);

  // PWM não-invertido no OC1A (D9)
  TCCR1A |= (1 << COM1A1);

  // Prescaler = 64
  TCCR1B |= (1 << CS11) | (1 << CS10);


  Wire.begin();

    // Canal 1 = meio da escala
    setAD5282(1, 128);

    // Canal 2 = 
    setAD5282(2, 128);
}

void loop() {

  // Leitura dos trimpots
  int potFreq = analogRead(A0);
  int potDuty = analogRead(A1);

  // Frequência desejada
  float freq = map(potFreq, 0, 1023, 10, 500);

  // Duty cycle
  float duty = ((float)potDuty / 1023.0);

  // Calcula TOP
  ICR1 = (16000000.0 / (64.0 * freq)) - 1;

  // Calcula duty
  OCR1A = duty * ICR1;


  setAD5282(1, 255);
}