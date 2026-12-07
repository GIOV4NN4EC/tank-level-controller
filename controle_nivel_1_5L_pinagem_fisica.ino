/* ==========================================================================
   CONTROLADOR DE NIVEL PARA CAIXA D'AGUA
   Projeto 2 - Microcontroladores
   Grupo: Giovanna Alves, Marta Mirely, Nicolas Almeida

   Mede o nivel por ultrassom, converte em volume, controla a vazao da bomba
   por PWM em tres regimes e sinaliza as condicoes criticas por LED.

   RF1  medicao e conversao em volume e percentual
   RF2  controle de vazao por PWM em tres regimes
   RF3  LCD com distancia, volume, percentual e estado da ventoinha
   RF4  alarmes informativos por LED nas tres condicoes criticas
   RF5  telemetria serial a cada 1 s
   ========================================================================== */

/* --------------------------------------------------------------------------
   DISPLAY - LCD 16x2 paralelo (HD44780), em modo de 4 bits.
   Alem dos seis pinos de sinal abaixo, o modulo exige seis ligacoes fixas
   que a biblioteca nao controla:
     pino  1 VSS -> GND          pino  5 RW -> GND  (modo de escrita)
     pino  2 VDD -> 5 V          pino 15 A  -> 5 V atraves de 220 ohms
     pino  3 V0  -> cursor de um potenciometro de 10 k (contraste)
     pino 16 K   -> GND
   Sem o V0 e o RW o display acende mas nao escreve.
   -------------------------------------------------------------------------- */
#include <LiquidCrystal.h>

const int lcdRS = 12;   // pino  4 do LCD
const int lcdEN = 11;   // pino  6 do LCD
const int lcdD4 = 5;    // pino 11 do LCD
const int lcdD5 = 4;    // pino 12 do LCD
const int lcdD6 = 3;    // pino 13 do LCD
const int lcdD7 = 2;    // pino 14 do LCD
LiquidCrystal lcd(lcdRS, lcdEN, lcdD4, lcdD5, lcdD6, lcdD7);

/* Alternativa com modulo I2C, caso o grupo volte a ele:
   #include <Adafruit_LiquidCrystal.h>
   Adafruit_LiquidCrystal lcd(0);           // endereco 0x20
   Nesse caso D2 a D5, D11 e D12 ficam livres e o I2C usa A4 (SDA) e A5 (SCL). */

/* --------------------------------------------------------------------------
   PINOS
   Os LEDs ficam em D6 e D10 porque D2 a D5 estao ocupados pelos dados do LCD.
   O PWM fica em D9 porque esse pino e atendido pelo Timer1: o Timer0 sustenta
   o millis() e nao pode ter a frequencia alterada, e o Timer2 e de 8 bits.
   -------------------------------------------------------------------------- */
const int ledAmarelo  = 6;   // sensor invalido
const int ledVermelho = 10;  // nivel critico (fixo) / transbordo (piscando)
const int trigPin     = 7;
const int echoPin     = 8;
const int fanPin      = 9;   // saida PWM para o gate do MOSFET

/* --------------------------------------------------------------------------
   GEOMETRIA DO RESERVATORIO (RF1)
   Cilindro. Ajustar os tres valores conforme o recipiente da bancada.
   -------------------------------------------------------------------------- */
const float DIAMETRO_CM      = 10.0;    // diametro interno
const float VOLUME_MAX_L     = 1.5;     // capacidade util
const float ALTURA_SENSOR_CM = 25.0;    // do sensor ate o fundo (MEDIR na montagem;
                                        // manter folga > 4 cm acima do nivel cheio)

const float AREA_BASE_CM2 = PI * (DIAMETRO_CM / 2.0) * (DIAMETRO_CM / 2.0);   // ~78,54 cm2
const float ALTURA_MAX_CM = VOLUME_MAX_L * 1000.0 / AREA_BASE_CM2;            // ~19,10 cm

/* --------------------------------------------------------------------------
   FAIXA FISICA VALIDA
   Leitura fora desta faixa nao corresponde a nenhum nivel possivel.
   -------------------------------------------------------------------------- */
const float DIST_CHEIO = ALTURA_SENSOR_CM - ALTURA_MAX_CM;   // ~5,9 cm
const float DIST_VAZIO = ALTURA_SENSOR_CM;                   // 25 cm
const float MARGEM_CM  = 2.0;

/* --------------------------------------------------------------------------
   LIMIARES
   -------------------------------------------------------------------------- */
const float NIVEL_CRITICO    = 10.0;   // abaixo disso: vermelho constante
const float NIVEL_PLENA      = 85.0;   // ate aqui a bomba fica em 100%
const float NIVEL_DESLIGA    = 97.0;   // acima daqui a bomba desliga
const float NIVEL_TRANSBORDO = 99.0;   // acima disso, com a bomba parada: vermelho piscando

const int PWM_MIN = 80;   // piso: abaixo disso o atuador nao mantem rotacao.
                          // Definir pelo ensaio de caracterizacao.
const int PWM_MAX = 255;

const unsigned long RAMPA_MS = 2000;   // partida de 0 a 100% em 2 s

/* Sensor invalido so e declarado apos 10 s sem leitura valida, conforme a
   tabela de sinalizacoes: 100 tentativas x 100 ms.                          */
const int INVALIDAS_PARA_FALHA = 100;

/* --------------------------------------------------------------------------
   PERIODOS DAS TAREFAS (escalonamento por millis, sem espera bloqueante)
   -------------------------------------------------------------------------- */
const unsigned long PER_SENSOR = 100;
const unsigned long PER_LCD    = 250;
const unsigned long PER_SERIAL = 1000;   // RF5

/* --------------------------------------------------------------------------
   ESTADO
   -------------------------------------------------------------------------- */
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

/* ==========================================================================
   LEITURA DO SENSOR
   Os delayMicroseconds formam o pulso exigido pelo protocolo do HC-SR04:
   somam 12 us e nao sao espera de temporizacao.
   Retorna -1 quando nao ha eco dentro do timeout.
   ========================================================================== */
float medirDistancia() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  duracao = pulseIn(echoPin, HIGH, 30000);

  if (duracao == 0) return -1;          // sem eco
  return duracao * 0.0343 / 2;          // 343 m/s, ida e volta
}

/* ==========================================================================
   FILTRO DE MEDIANA
   Rejeita leituras isoladas erradas sem o atraso que uma media introduziria.
   ========================================================================== */
float medianaAmostras() {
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

/* ==========================================================================
   ATUALIZACAO DO NIVEL (RF1)
   Le, valida, filtra e converte distancia em volume e percentual.
   Leitura invalida nao substitui o ultimo valor bom; se a invalidez persistir
   por 10 s, o sensor e declarado fora de servico.
   ========================================================================== */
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

/* ==========================================================================
   LEI DE CONTROLE (RF2)
     0 a 85%    -> 100%, plena vazao
     85 a 97%   -> reducao linear ate o piso minimo
     acima 97%  -> 0%, desligada
   Sem leitura valida o alvo e zero: na duvida, o estado seguro.
   ========================================================================== */
int calculaPWM() {
  if (!leituraValida)              return 0;
  if (percentual >= NIVEL_DESLIGA) return 0;
  if (percentual <= NIVEL_PLENA)   return PWM_MAX;

  // O fator 10 preserva uma casa decimal, ja que map() trabalha com inteiros.
  return (int) map((long)(percentual * 10),
                   (long)(NIVEL_PLENA * 10), (long)(NIVEL_DESLIGA * 10),
                   PWM_MAX, PWM_MIN);
}

/* ==========================================================================
   RAMPA DE PARTIDA
   Limita o PWM na saida do repouso, 2 s de 0 a 100%, evitando o acionamento
   abrupto que numa bomba real provocaria golpe de ariete.
   ========================================================================== */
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

/* ==========================================================================
   SINALIZACAO POR LED (RF4)
   As tres condicoes criticas da tabela de sinalizacoes, em ordem de
   prioridade. Em operacao normal os dois LEDs ficam apagados: eles existem
   para avisar do que esta errado, nao para indicar o que esta certo.
   ========================================================================== */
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
    digitalWrite(ledVermelho, (millis() / 250) % 2);
  }
}

/* ==========================================================================
   DISPLAY (RF3)
   Quatro campos: distancia, volume, percentual e estado da ventoinha.
   Linhas de largura fixa escritas por cima das anteriores, sem lcd.clear(),
   para nao piscar. Inteiros, porque o sprintf do AVR nao formata float.
   ========================================================================== */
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

/* ==========================================================================
   TELEMETRIA (RF5)
   Uma linha por segundo: distancia, volume, percentual e estado da ventoinha.
   ========================================================================== */
void enviaTelemetria() {
  Serial.print("Dist: ");        Serial.print(distanciaCm, 1);
  Serial.print(" cm | Vol: ");   Serial.print(volumeL, 3);
  Serial.print(" L | Nivel: ");  Serial.print(percentual, 0);
  Serial.print(" % | PWM: ");    Serial.print(pwmAtual);
  Serial.print(" | Duty: ");     Serial.print(pwmAtual * 100.0 / 255.0, 0);
  Serial.print(" % | ");         Serial.println(leituraValida ? "OK" : "SENSOR INVALIDO");
}

/* ========================================================================== */
void setup() {
  // A serial vem primeiro: se o display travar na inicializacao, as mensagens
  // ainda saem e o diagnostico fica possivel.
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

/* ==========================================================================
   LACO PRINCIPAL
   Nenhuma espera bloqueante: cada tarefa roda na sua cadencia, comparando o
   tempo decorrido com millis().
   ========================================================================== */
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