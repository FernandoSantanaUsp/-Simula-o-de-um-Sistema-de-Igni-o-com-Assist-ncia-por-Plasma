/****************************************************************************************
 * Projeto: Bancada de Teste para Acionamento de Velas por Plasma
 *
 * Descrição:
 *   Este código implementa a simulação de uma roda fônica 60-2 com controle de RPM via
 *   potenciômetro (A0) e geração de pulsos extras sincronizados com ângulos específicos
 *   e configuráveis, utilizados para acionamento de velas por plasma.
 *   A largura dos pulsos extras pode ser ajustada em tempo real via potenciômetro (A1).
 *   A simulação é baseada em timers do microcontrolador AVR (Timer1 e Timer2).
 *
 * Autor: Fernando Santana Batista
 * Ultima Atualização: 06/08/2025
 * Professor orientador: Ronaldo Domingues Mansano
 * Versão: 1.0 
 *
 * Hardware:
 *   - Microcontrolador: Arduino Uno (ATmega328P)
 *   - Pino  9: Saída do sinal principal da roda fônica (OC1A)
 *   - Pino  8: Saída do pulso extra (acionamento de plasma)
 *   - Pino A0: Potenciômetro para controle de RPM
 *   - Pino A1: Potenciômetro para controle da largura do pulso extra
 *
 ****************************************************************************************/


const int signalPin = 9;                  // Saída principal da roda fônica
const int extraPulsePin = 8;              // Saída do pulso extra (ângulos 5° e 21°)
const int potPin = A0;                    // Potenciômetro para controlar o RPM
const int pulseWidthPotPin = A1;          // Potênciometro para controlar a largura de pulso
const int numTeeth = 60;                  // 60-2 
const int totalEdges = numTeeth * 2;      // 2 bordas por dente
const float TARGET_ANGLE_1 = 3.0;         // primeiro pulso desejado
const float TARGET_ANGLE_2 = 21.0;        // segundo pulso desejado
volatile int rpm = 1000;                  // Variável para atribuição do RPM
volatile uint32_t pulseWidthMicros = 100; // Duração do pulso extra em microssegundos
uint32_t lastRpm = 0;                     // utilizada para trocas de variáveis
uint32_t lastPulseWidth = 0;              // utilizada para trocas de variáveis
volatile uint32_t edgeCounter = 0;        // Qual borda estamos gerando
volatile bool signalState = false;        // Estado HIGH ou LOW do sinal principal
volatile bool readRpmFlag = false;        // Flag para iniciar a leitura do potenciometro 1
volatile bool readPulseWidthFlag = false; // Flag para iniciar a leitura do potenciômetro 2
volatile float ticksPerDegree = 0;        // quantidade de ticks por grau
float toothTimeMicros = 0;                // Tempo entre cada dente em microssegundos
unsigned long numerator = 60000000UL;     // valor fixo para 60 segundos em microssegundos
uint64_t toothTicks = 0;                  // Quantidade de ticks necessários para o tempo de cada dente


void setup() {
  Serial.begin(115200);
  pinMode(signalPin, OUTPUT);
  pinMode(extraPulsePin, OUTPUT);
  digitalWrite(signalPin, LOW);
  digitalWrite(extraPulsePin, LOW);

  cli(); // Desativa interrupções

  // Timer1: para o sinal principal da roda fônica
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  TCCR1B |= (1 << WGM12);                  // Modo CTC (Clear on Compare com OCR1A)
  TCCR1B |= (1 << CS10);                   // prescaler 1 (16 ticks por µs) para a maior precisão o possivel
  TIMSK1 |= (1 << OCIE1A);                 // Habilita interrupção de comparação A (sinal principal)
                                  

  // --- Timer2: para desligar pulso extra
  TCCR2A = 0;
  TCCR2B = 0;
  TCCR2B = (1 << CS22); // Prescaler 64
  //TCCR2A |= (1 << WGM21);                  // CTC
  TIMSK2 &= ~(1 << OCIE2A);                // Desliga até necessário

  sei(); // Ativa interrupções

  updateToothTiming();
}

void loop() {
  if (readRpmFlag) {
    noInterrupts();
    readRpmFlag = false;
    interrupts();

    int potValue = analogRead(potPin);
    uint32_t newRpm = map(potValue, 0, 1023, 500 , 6000);

    if (newRpm != lastRpm) {
      rpm = newRpm;
      updateToothTiming();
      lastRpm = newRpm;
      Serial.println(rpm);
      //Serial.print("RPM atualizado: "); Serial.println(rpm);
    }
  }

  if (readPulseWidthFlag) {
    noInterrupts();
    readPulseWidthFlag = false;
    interrupts();

    int pulsePotValue = analogRead(pulseWidthPotPin);
    uint32_t newPulseWidth = map(pulsePotValue, 0, 1023, 50, 2000);

    if (newPulseWidth != lastPulseWidth) {
      pulseWidthMicros = newPulseWidth;
      lastPulseWidth = newPulseWidth;
    }
  }
}


void updateToothTiming() {
  unsigned long denominator = (unsigned long)rpm * numTeeth;

  if (denominator != 0) {
    toothTimeMicros = (float)numerator / denominator;
  } else {
    toothTimeMicros = 0.0; // evita divisão por 0
  }
  
  toothTicks = (int64_t)(toothTimeMicros * 16); // multiplica a quantidade de ticks para 1 microssegundos
  toothTicks = constrain(toothTicks, 1, 65535); // evita o estouro da variável  OCR1A

  OCR1A = toothTicks / 2;
  
  ticksPerDegree = (float)toothTicks / 6.0; //calculo de ticks necessário para cada grau
}

void startExtraPulse() {
  digitalWrite(extraPulsePin, HIGH);

  // Timer2 será usado para desligar o pulso após pulseWidthMicros
  TCCR2A = 0;
  TCCR2B = 0;
  TCCR2A |= (1 << WGM21);         // Modo CTC
  TCCR2B |= (1 << CS22);          // Prescaler 64
  TCNT2 = 0;
  OCR2A = constrain(pulseWidthMicros / 4, 1, 255); // (16 MHz / 64 = 250 kHz, ou seja, 4 µs por tick)
  TIMSK2 |= (1 << OCIE2A);        // Ativa a interrupção para desligar o pulso
}

void schedulePulseForAngle(float targetAngle) {
  targetAngle = constrain(targetAngle, 0.0, 354.0);
  int precedingEdge = floor(targetAngle / 3.0);

  if (edgeCounter == precedingEdge) {
    float precedingAngle = (float)precedingEdge * 3.0;
    float deltaAngle = targetAngle - precedingAngle;

    if (deltaAngle < 0.01) {
      startExtraPulse(); // dispara imediatamente
    } else {

      uint16_t delayTicks = (uint16_t)(ticksPerDegree * deltaAngle);
      // Timer2 usará OCR2A para delay, como agendador
      TCCR2A = 0;
      TCCR2B = 0;
      TCCR2A |= (1 << WGM21);          // Modo CTC
      TCCR2B |= (1 << CS22);           // Prescaler 64
      TCNT2 = 0;
      OCR2A = constrain(delayTicks / 64, 1, 255); // converter quantidade de ticks utilizados no prescaler 1 para o prescaler 64
      TIMSK2 |= (1 << OCIE2A);         // ativa interrupção do Timer2
    }
  }
}

ISR(TIMER1_COMPA_vect) {
  if (edgeCounter < totalEdges - 4) {
    signalState = !signalState;
    digitalWrite(signalPin, signalState);
  } else {
    digitalWrite(signalPin, LOW);
  }

  schedulePulseForAngle(TARGET_ANGLE_1);
  schedulePulseForAngle(TARGET_ANGLE_2);

  if (edgeCounter == totalEdges - 4) {
    readRpmFlag = true;
  }

  if (edgeCounter == totalEdges - 2) {
    readPulseWidthFlag = true;
  }

  edgeCounter++;
  if (edgeCounter >= totalEdges) {
    edgeCounter = 0;
  }

  OCR1A = toothTicks / 2;
}

ISR(TIMER2_COMPA_vect) {
  if (digitalRead(extraPulsePin) == LOW) { // Decide se vai ligar ou desligar
    startExtraPulse(); // liga o pulso e reconfigura o timer para desligar
  } else {
    // Fim do pulso
    digitalWrite(extraPulsePin, LOW);
    TCCR2B = 0;
    TIMSK2 &= ~(1 << OCIE2A);
  }
}
