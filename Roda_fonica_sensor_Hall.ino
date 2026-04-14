/****************************************************************************************
 * Projeto: Bancada de Teste para Acionamento de Velas por Plasma
 *
 * Descrição:
 *   Este código implementa a leitura em tempo real de uma roda fônica 60-2 física 
 *   utilizando um sensor Hall. O sistema gera pulsos extras de precisão para 
 *   acionamento de velas por plasma, operando em duas frentes:
 *   - Modo Automático: RPM calculado dinamicamente pelo tempo entre dentes, com
 *     sincronismo angular identificando a falha (gap) da roda.
 *   - Modo Manual: Disparo ativado por contagem matemática de dentes físicos, 
 *     ideal para movimentos não lineares e testes na bancada tracionados à mão.
 *   A leitura do sensor utiliza Interrupção Externa de hardware, enquanto o atraso 
 *   e a largura do pulso são rigorosamente controlados pelo Timer2 do AVR.
 *
 * Autor: Fernando Santana Batista
 * Ultima Atualização: 13/04/2026
 * Professor orientador: Ronaldo Domingues Mansano
 * Versão: 2.0.0 (Leitura Física Sensor Hall + Modos Auto/Manual)
 *
 * Hardware:
 *   - Microcontrolador: Arduino Uno (ATmega328P)
 *   - Pino  2 (INT0): Entrada do sinal da roda fônica (Sensor Hall)
 *   - Pino  3: Entrada do botão seletor de Modo (Manual / Automático)
 *   - Pino  7: Entrada do botão para ajuste da Largura de Pulso
 *   - Pino  8: Saída do pulso extra (acionamento de plasma)
 *   - Pino 10: Entrada do botão para ajuste de RPM (Modo Manual)
 *   - Pinos 4, 5, 6: LEDs para indicação binária da Largura de Pulso
 *   - Pinos 11, 12, 13: LEDs para indicação binária de RPM
 *   - Pino A2: LED indicador de status (Aceso = Modo Manual, Apagado = Modo Auto)
 *
 ****************************************************************************************/

const int signalPin = 2;                  // ENTRADA principal da roda fônica (Sensor Hall) 
const int extraPulsePin = 8;              // Saída do pulso extra (ângulos 5° e 21°)
const int pulseCounter = 7;               // Botão para trocar a largura de pulso
const int RPMCounter = 10;                // Botão para trocar o RPM
const int modeButtonPin = 3;              // Botão para trocar entre modo Manual e Automático
const int modeLedPin = A2;                // LED indicador do Modo Manual (Aceso = Manual, Apagado = Auto)
const int binaryLed[3] = {6,5,4};         // LEDs para indicação da largura de pulso
const int binaryRPMLed[3] = {11,12,13};   // LEDs para indicação do RPM
const int potPin = A0;                    // Potenciômetro para controlar o RPM (Mantido por compatibilidade)
const int pulseWidthPotPin = A1;          // Potênciometro para controlar a largura de pulso (Mantido por compatibilidade)
const int numTeeth = 58;                  // 60-2 
const int totalEdges = numTeeth;          // 1 borda lida por dente (Apenas borda de descida no Hall)
const int TARGET_TOOTH_MANUAL = 3;        // Dente exato para o disparo no Modo Manual
const float TARGET_ANGLE_1 = 3.0;         // primeiro pulso desejado
const float TARGET_ANGLE_2 = 21.0;        // segundo pulso desejado
volatile int rpm = 500;                   // Variável para atribuição do RPM
volatile int binaryPulseCounter = 0;      // Contador para a barra de LEDs do pulso
volatile int binaryRPMCounter = 0;        // Contador para a barra de LEDs do RPM
volatile uint32_t pulseWidthMicros = 100; // Duração do pulso extra em microssegundos
uint32_t lastRpm = 0;                     // utilizada para trocas de variáveis
uint32_t lastPulseWidth = 0;              // utilizada para trocas de variáveis
volatile uint32_t edgeCounter = 0;        // Qual dente físico estamos lendo no momento
volatile unsigned long lastMicros = 0;        // Armazena o tempo exato do dente anterior
volatile unsigned long lastToothInterval = 0; // Armazena a duração do último dente (Usado para achar a falha 60-2)
volatile bool isManualMode = false;           // Estado atual da IHM (True = Manual, False = Automático)
volatile float toothTimeMicros = 0;           // Tempo entre cada dente em microssegundos
unsigned long numerator = 60000000UL;         // valor fixo para 60 segundos em microssegundos
unsigned long lastRpmDebounceTime = 0;
unsigned long lastPulseDebounceTime = 0;
unsigned long lastModeDebounceTime = 0;       // utilizado para o debounce do botão de troca de modos
const long debounceDelay = 200;               // 50 milissegundos de intervalo para debounce

void setup() {
  Serial.begin(115200);
  pinMode(signalPin, INPUT_PULLUP); 
  pinMode(extraPulsePin, OUTPUT);
  pinMode(pulseCounter, INPUT_PULLUP);
  pinMode(RPMCounter, INPUT_PULLUP);
  pinMode(modeButtonPin, INPUT_PULLUP); 
  pinMode(modeLedPin, OUTPUT);          
  for(int i=0; i<3; i++) {
    pinMode(binaryLed[i], OUTPUT);
    pinMode(binaryRPMLed[i], OUTPUT);
  }
  digitalWrite(extraPulsePin, LOW);
  digitalWrite(modeLedPin, LOW); // Começa no modo Automático 

  cli(); // Desativa interrupções

  
  attachInterrupt(digitalPinToInterrupt(signalPin), hallSensorISR, FALLING);// A leitura real será feita por interrupção externa no pino 2

  // --- Timer2: //
  TCCR2A = 0;
  TCCR2B = 0;
  TCCR2B = (1 << CS22); // Prescaler 64
  TIMSK2 &= ~(1 << OCIE2A);

  sei(); // Ativa interrupções
}

void loop() {
  unsigned long currentMillis = millis();

  // Lógica do botão de troca de modo (Manual / Automático)
  if (digitalRead(modeButtonPin) == LOW && (currentMillis - lastModeDebounceTime > debounceDelay)) {
    lastModeDebounceTime = currentMillis;
    isManualMode = !isManualMode; 
    if (isManualMode==1){
        digitalWrite(modeLedPin, HIGH);
    }
    else{
      digitalWrite(modeLedPin, LOW);
    }
  }

  // Largura de pulso
  if(digitalRead(pulseCounter) == LOW && (currentMillis - lastPulseDebounceTime > debounceDelay)){
    lastPulseDebounceTime = currentMillis;
    updatePulseTiming();
    uint32_t newPulseWidth = pulseWidthMicros;
    switch(binaryPulseCounter){
      case 0: newPulseWidth = 50; break;
      case 1: newPulseWidth = 250; break;
      case 2: newPulseWidth = 500; break;
      case 3: newPulseWidth = 750; break;
      case 4: newPulseWidth = 1000; break;
      case 5: newPulseWidth = 1250; break;
      case 6: newPulseWidth = 1500; break;
      case 7: newPulseWidth = 2000; break;
    }
    
    noInterrupts();
    pulseWidthMicros = newPulseWidth;
    interrupts();
  }

  // lógica do RPM
  if (!isManualMode) {
    if (rpm != lastRpm) {
      updateRPMLedsAuto();
      lastRpm = rpm;
    }
  } 
}

// Atualiza a barra de LEDs com o RPM que está sendo lido da roda física
void updateRPMLedsAuto() {
  int displayRpm = rpm;
  if(displayRpm < 1000) binaryRPMCounter = 0;
  else if(displayRpm < 1500) binaryRPMCounter = 1;
  else if(displayRpm < 2000) binaryRPMCounter = 2;
  else if(displayRpm < 3000) binaryRPMCounter = 3;
  else if(displayRpm < 4000) binaryRPMCounter = 4;
  else if(displayRpm < 5000) binaryRPMCounter = 5;
  else if(displayRpm < 6000) binaryRPMCounter = 6;
  else binaryRPMCounter = 7;

  for (int i = 0; i < 3; i++){
    int bitvalue = (binaryRPMCounter >> i) & 1;
    digitalWrite(binaryRPMLed[i], bitvalue);
  }
}
/*
void updateRPM(){
    binaryRPMCounter++;
    if (binaryRPMCounter > 7) binaryRPMCounter=0;
    for (int i = 0; i < 3; i++){
      digitalWrite(binaryRPMLed[i], (binaryRPMCounter >> i) & 1);
    }
}*/

void updatePulseTiming(){
  binaryPulseCounter++;
  if (binaryPulseCounter > 7) binaryPulseCounter=0;
  for (int i = 0; i < 3; i++){
    digitalWrite(binaryLed[i], (binaryPulseCounter >> i) & 1);
  }
}

// Disparo da Largura do Pulso usando Timer2
void startExtraPulse() {
  digitalWrite(extraPulsePin, HIGH);

  TCCR2A = 0;
  TCCR2B = 0;
  TCCR2A |= (1 << WGM21);         
  TCCR2B |= (1 << CS22);          
  TCCR2B |= (1 << CS20); // Prescaler 
  TCNT2 = 0;
  OCR2A = constrain(pulseWidthMicros / 8, 1, 255); 
  TIMSK2 |= (1 << OCIE2A);        
}

// Agendamento temporal (Modo Automático)
void schedulePulseForAngle(float targetAngle) {
  targetAngle = constrain(targetAngle, 0.0, 354.0);// Cada dente físico lido representa 6 graus (360/60)
  int precedingTooth = floor(targetAngle / 6.0);

  if (edgeCounter == precedingTooth) {
    float precedingAngle = (float)precedingTooth * 6.0;
    float deltaAngle = targetAngle - precedingAngle;

    if (deltaAngle < 0.01) {
      startExtraPulse(); // Dispara imediatamente na exata borda do dente
    } else {
      float usPerDegree = toothTimeMicros / 6.0;
      uint32_t delayUs = usPerDegree * deltaAngle;
      uint32_t delayTicks = delayUs / 4;// Converte us para ticks do Timer2 (Prescaler 64 => 4us por tick)

      TCCR2A = 0;
      TCCR2B = 0;
      TCCR2A |= (1 << WGM21);          
      TCCR2B |= (1 << CS22);           
      TCNT2 = 0;
      OCR2A = constrain(delayTicks, 1, 255); 
      TIMSK2 |= (1 << OCIE2A);         
    }
  }
}

void hallSensorISR() {// interrupção sensor Hall
  unsigned long currentMicros = micros();
  unsigned long interval = currentMicros - lastMicros;
  lastMicros = currentMicros;

  if (isManualMode) {//modo manual

    // Apenas conta os 58 dentes de metal físicos que existem nela. ignora onde a roda fônica realmente está.
    edgeCounter++;

    // Uma roda 60-2 tem 58 dentes físicos (numTeeth - 2)
    // Se passar de 58, voltamos para o 1 
    if (edgeCounter > (numTeeth - 2)) {
      edgeCounter = 1; 
    }

    if (edgeCounter == TARGET_TOOTH_MANUAL) {
      startExtraPulse();
    }

  } else {//Modo automático
    
    
    if (interval > (lastToothInterval * 1.5) && lastToothInterval > 0) {// detecta o gap pela diferença de tempo 
      edgeCounter = 0; 
    } else {
      edgeCounter++;
      // Proteção extra: a roda virtual tem 60 espaços
      if (edgeCounter >= totalEdges) { 
        edgeCounter = 0; 
      }
    }
    
   // calcula o rpm
    if (edgeCounter > 0) {
      toothTimeMicros = interval;
      if (toothTimeMicros > 0) {
        rpm = numerator / (toothTimeMicros * numTeeth);
      }
    }
    
    lastToothInterval = interval; // Salva o tempo para comparar no próximo
    
    // Dispara usando a função que calcula o atraso em microssegundos
    schedulePulseForAngle(TARGET_ANGLE_2);
  }
}

ISR(TIMER2_COMPA_vect) { // desligamento do pulso extra
  if (digitalRead(extraPulsePin) == LOW) { 
    startExtraPulse(); 
  } else {
    digitalWrite(extraPulsePin, LOW);
    TCCR2B = 0;
    TIMSK2 &= ~(1 << OCIE2A);
  }
}