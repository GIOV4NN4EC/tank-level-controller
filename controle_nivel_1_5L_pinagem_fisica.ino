
#include <LiquidCrystal.h>

const int lcdRS = 12;   // pino  4 do LCD
const int lcdEN = 11;   // pino  6 do LCD
const int lcdD4 = 5;    // pino 11 do LCD
const int lcdD5 = 4;    // pino 12 do LCD
const int lcdD6 = 3;    // pino 13 do LCD
const int lcdD7 = 2;    // pino 14 do LCD
LiquidCrystal lcd(lcdRS, lcdEN, lcdD4, lcdD5, lcdD6, lcdD7);

// LEDs ficam em D6 e D10 porque D2 a D5 estao ocupados pelos dados do LCD.
// PWM fica em D9 porque esse pino eh atendido pelo Timer1: 
//o Timer0 sustenta o millis() e nao pode ter a frequencia alterada, e o Timer2 e de 8 bits.

const int ledAmarelo  = 6;   // sensor invalido
const int ledVermelho = 10;  // nivel critico (fixo) / transbordo (piscando)
const int trigPin     = 7;
const int echoPin     = 8;
const int fanPin      = 9;   // saida PWM para o gate do MOSFET

//GEOMETRIA DO RESERVATORIO (RF1) - formato cilindrico

const float DIAMETRO_CM      = 10.0;    // diametro interno
const float VOLUME_MAX_L     = 1.5;     // capacidade util
const float ALTURA_SENSOR_CM = 25.0;    // do sensor ate o fundo (MEDIR na montagem;
                                        // manter folga > 4 cm acima do nivel cheio)

const float AREA_BASE_CM2 = PI * (DIAMETRO_CM / 2.0) * (DIAMETRO_CM / 2.0);   // ~78,54 cm2
const float ALTURA_MAX_CM = VOLUME_MAX_L * 1000.0 / AREA_BASE_CM2;            // ~19,10 cm


  // FAIXA FISICA VALIDA PARA A LEITURA (Leitura fora desta faixa nao corresponde a nenhum nivel possivel)
const float DIST_CHEIO = ALTURA_SENSOR_CM - ALTURA_MAX_CM;   // ~5,9 cm
const float DIST_VAZIO = ALTURA_SENSOR_CM;                   // 25 cm
const float MARGEM_CM  = 2.0;

//limiares de nivel
const float NIVEL_CRITICO    = 10.0;   // abaixo disso: vermelho constante
const float NIVEL_PLENA      = 85.0;   // ate aqui a bomba fica em 100%
const float NIVEL_DESLIGA    = 97.0;   // acima daqui a bomba desliga
const float NIVEL_TRANSBORDO = 99.0;   // acima disso, com a bomba parada: vermelho piscando

const int PWM_MIN = 80;   // piso: abaixo disso o atuador nao mantem rotacao.
const int PWM_MAX = 255;

const unsigned long RAMPA_MS = 2000;   // partida  da bomba em rampa, de 0 a 100% em 2 s

// Sensor invalido so e declarado apos 10 s sem leitura valida, conforme a  tabela de sinalizacoes: 100 tentativas x 100 ms.                          
const int INVALIDAS_PARA_FALHA = 100;

// PERIODOS DAS TAREFAS (escalonamento por millis, sem espera bloqueante)

const unsigned long PER_SENSOR = 100;
const unsigned long PER_LCD    = 250;
const unsigned long PER_SERIAL = 1000;   // RF5

long  duracao;
float distanciaCm = DIST_VAZIO;
float volumeL     = 0.0;
float percentual  = 0.0;
int   pwmAtual    = 0;

bool  leituraValida     = false;
int   invalidasSeguidas = 0;

float amostras[5];        // janela do filtro de mediana
int   idxAmostra = 0;

bool          emRampa = false;
unsigned long tRampa  = 0;
unsigned long tSensor = 0, tLcd = 0, tSerial = 0;

// LEITURA DO SENSOR
// Os delayMicroseconds formam o pulso exigido pelo protocolo do HC-SR04:
// somam 12 us e nao sao espera de temporizacao.
// Retorna -1 quando nao ha eco dentro do timeout.
float medirDistancia() { // manda um pulso de 10 us no pino trig e e o sensor responde com um pulso no ECHO cujaduração é o tempo de ida e volta do som.
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2); //formam o pulso que o protocolo do sensor exige e somam 12 µs.
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10); // formam opulso que o protocolo do sensor exige e somam 12 µs.
  digitalWrite(trigPin, LOW);

  // limite de 30 000 µs (cerca de 5 m); se o eco não voltar nesse tempo, afunção devolve −1.
  duracao = pulseIn(echoPin, HIGH, 30000); 

  if (duracao == 0) return -1;          // sem eco
  return duracao * 0.0343 / 2;          // 343 m/s, ida e volta
}

// FILTRO DE MEDIANA  - Rejeita leituras isoladas erradas sem o atraso que uma media introduziria.
float medianaAmostras() { // guarda as cinco últimas leituras boas, ordena uma cópia e devolve a do meio
  float c[5];
  for (int i = 0; i < 5; i++) c[i] = amostras[i];

  for (int i = 1; i < 5; i++) {         // ordenacao por insercao
    float v = c[i];
    int j = i - 1;
    while (j >= 0 && c[j] > v) { c[j + 1] = c[j]; j--; }
    c[j + 1] = v;
  }
  return c[2];
}

/* 
   ATUALIZACAO DO NIVEL (RF1)
   1- Le a distancia e testa se e valida: tem eco e esta dentro da faixa fisica possivel
   2- Se nao for valida, incrementa o contador de invalidasSeguidas; depois de 10 s sem leitura valida, o sensor e declarado fora de servico e declara leituraValida = false
   3- Se for valida, reseta o contador de invalidasSeguidas, declara leituraValida = true, guarda a amostra e calcula a mediana das ultimas 5 amostras boas.
   4- Converte: altura da agua = altura do sensor - distancia; volume = altura * area da base; percentual = volume / volume maximo * 100
 */
void atualizaNivel() {
  float d = medirDistancia();

  bool valida = (d > 0) &&
                (d >= DIST_CHEIO - MARGEM_CM) &&
                (d <= DIST_VAZIO + MARGEM_CM);

  if (!valida) {
    invalidasSeguidas++;
    if (invalidasSeguidas >= INVALIDAS_PARA_FALHA) leituraValida = false;
    return;
  }

  invalidasSeguidas = 0;
  leituraValida = true;

  amostras[idxAmostra] = d;
  idxAmostra = (idxAmostra + 1) % 5;
  distanciaCm = medianaAmostras();

  float alturaAgua = ALTURA_SENSOR_CM - distanciaCm;
  if (alturaAgua < 0) alturaAgua = 0;

  volumeL = alturaAgua * AREA_BASE_CM2 / 1000.0;
  if (volumeL > VOLUME_MAX_L) volumeL = VOLUME_MAX_L;

  percentual = volumeL / VOLUME_MAX_L * 100.0;
}

/* 
   LEI DE CONTROLE (RF2)
     0 a 85%    -> PWM 255, 100%, plena vazao
     85 a 97%   -> map() linear de 255 ate 80
     acima 97%  -> 0%, desligada
     leitura invalida -> 0%, desligada
   */
int calculaPWM() { // aplica a lei de controle e devolve o PWM alvo, de 0 a 255:
  if (!leituraValida)              return 0;
  if (percentual >= NIVEL_DESLIGA) return 0;
  if (percentual <= NIVEL_PLENA)   return PWM_MAX;

  // O fator 10 preserva uma casa decimal, ja que map() trabalha com inteiros.
  return (int) map((long)(percentual * 10),
                   (long)(NIVEL_PLENA * 10), (long)(NIVEL_DESLIGA * 10),
                   PWM_MAX, PWM_MIN);
}

/* 
   RAMPA DE PARTIDA
Quando a bomba sai do repouso, limita o PWM a uma reta que vai de 0 a 255 em 2 s
    */
int aplicaRampa(int alvo) {
  if (alvo == 0) { emRampa = false; return 0; }

  if (pwmAtual == 0 && !emRampa) {      // saindo do repouso
    emRampa = true;
    tRampa  = millis();
  }

  if (emRampa) {
    unsigned long dt = millis() - tRampa;
    if (dt >= RAMPA_MS) { emRampa = false; return alvo; }

    int limite = (int)((long)PWM_MAX * dt / RAMPA_MS);
    return (limite < alvo) ? limite : alvo;
  }
  return alvo;
}

// SINALIZACAO POR LED (RF4)
void atualizaLeds() {
  digitalWrite(ledAmarelo,  LOW);
  digitalWrite(ledVermelho, LOW);

  // 1) Sensor invalido -> amarelo
  if (!leituraValida) {
    digitalWrite(ledAmarelo, HIGH);
    return;
  }

  // 2) Nivel critico baixo -> vermelho constante
  if (percentual < NIVEL_CRITICO) {
    digitalWrite(ledVermelho, HIGH);
    return;
  }

  // 3) Transbordo iminente -> vermelho piscando a 2 Hz
  if (percentual > NIVEL_TRANSBORDO && pwmAtual == 0) {
    digitalWrite(ledVermelho, (millis() / 250) % 2); //alterna entre 0 e 1 a cada 250 ms — ou seja, 2 piscadas por segundo.
  }
}

/* 
   DISPLAY (RF3)
   Quatro campos: distancia, volume, percentual e estado da ventoinha.
   Monta duas linhas de exatamente 16 caracteres com sprintf e as escreve por cima das
   anteriores, sem lcd.clear(), para nao piscar.
 */
void atualizaLcd() {
  if (!leituraValida) {
    lcd.setCursor(0, 0); lcd.print("SENSOR INVALIDO ");
    lcd.setCursor(0, 1); lcd.print("Bomba desligada ");
    return;
  }

  char l1[17], l2[17];

  int dInt  = (int)distanciaCm;                          // parte inteira da distancia
  int dDec  = (int)((distanciaCm - dInt) * 10);          // primeira casa decimal
  int volMl = (int)(volumeL * 1000.0 + 0.5);             // volume em mL (0 a 1500)
  int pct   = (int)(percentual + 0.5);
  int duty  = (int)((long)pwmAtual * 100 / 255);         // estado da ventoinha

  sprintf(l1, "d:%2d.%dcm  %4dmL", dInt, dDec, volMl);
  sprintf(l2, "N:%3d%%   B:%3d%% ", pct, duty);

  lcd.setCursor(0, 0); lcd.print(l1);
  lcd.setCursor(0, 1); lcd.print(l2);
}

// TELEMETRIA (RF5) - Uma linha por segundo: distancia, , volume, nivel, PWM, ciclo e o estado do sensor
void enviaTelemetria() {
  Serial.print("Dist: ");        Serial.print(distanciaCm, 1);
  Serial.print(" cm | Vol: ");   Serial.print(volumeL, 3);
  Serial.print(" L | Nivel: ");  Serial.print(percentual, 0);
  Serial.print(" % | PWM: ");    Serial.print(pwmAtual);
  Serial.print(" | Duty: ");     Serial.print(pwmAtual * 100.0 / 255.0, 0);
  Serial.print(" % | ");         Serial.println(leituraValida ? "OK" : "SENSOR INVALIDO");
}

void setup() {
  // A serial e inicializada antes do display: se o display travar na inicializacao, as mensagens ainda saem e o diagnostico fica possivel.
  Serial.begin(9600);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  pinMode(fanPin,  OUTPUT);

  pinMode(ledAmarelo,  OUTPUT);
  pinMode(ledVermelho, OUTPUT);

  lcd.begin(16, 2);

  for (int i = 0; i < 5; i++) amostras[i] = DIST_VAZIO;
  analogWrite(fanPin, 0);        // garante a bomba parada na energizacao
}

/* 
   LACO PRINCIPAL
Cada tarefa tem um instante da ultima execucao ( tSensor , tLcd ,
tSerial ) e um periodo. A cada volta, compara millis() com cada um e executa so as
que venceram.
 */
void loop() {
  unsigned long agora = millis();

  if (agora - tSensor >= PER_SENSOR) {
    tSensor = agora;
    atualizaNivel();                          // le, valida, filtra, converte
    pwmAtual = aplicaRampa(calculaPWM());     // lei de controle + rampa
    analogWrite(fanPin, pwmAtual);
  }

  atualizaLeds();                             // todo laco, para o pisca-pisca

  if (agora - tLcd >= PER_LCD) {
    tLcd = agora;
    atualizaLcd();
  }

  if (agora - tSerial >= PER_SERIAL) {
    tSerial = agora;
    enviaTelemetria();
  }
}