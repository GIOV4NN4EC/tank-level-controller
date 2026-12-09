
#include <LiquidCrystal.h>

const int lcdRS = 12;   // pino 12 do Arduino -> pino 4 do LCD (isso eh um comando ou um caractere? RS: 0 = comando, 1 = caractere)
const int lcdEN = 11;   // pino 11 do Arduino -> pino 6 do LCD (posso ler agora? Enable: pulso que faz o LCD ler os dados)
const int lcdD4 = 5;    // pino 5 do Arduino  -> pino 11 do LCD (bit de dado D4)
const int lcdD5 = 4;    // pino 4 do Arduino  -> pino 12 do LCD (bit de dado D5)
const int lcdD6 = 3;    // pino 3 do Arduino  -> pino 13 do LCD (bit de dado D6)
const int lcdD7 = 2;    // pino 2 do Arduino  -> pino 14 do LCD (bit de dado D7)
LiquidCrystal lcd(lcdRS, lcdEN, lcdD4, lcdD5, lcdD6, lcdD7); //// cria o objeto do display; a ordem exigida eh RS, EN, D4, D5, D6, D7

// LEDs ficam em D6 e D10 porque D2 a D5 estao ocupados pelos dados do LCD.
// PWM fica em D9 porque esse pino eh atendido pelo Timer1: 
//o Timer0 sustenta o millis() e nao pode ter a frequencia alterada, e o Timer2 e de 8 bits.

const int ledAmarelo  = 6;  // sensor invalido
const int ledVermelho = 10; // nivel critico (fixo) / transbordo (piscando)
const int trigPin     = 7;  // saida do pulso de disparo do sensor ultrassonico (eh uma entrada do sensor, comandada pelo Arduino)
const int echoPin     = 8;  // entrada do pulso de eco do sensor ultrassonico (eh uma saida do sensor, lida pelo Arduino)
const int fanPin      = 9;  // saida PWM que comanda o gate do MOSFET, e portanto a ventoinha

//GEOMETRIA DO RESERVATORIO (RF1) - formato cilindrico

const float DIAMETRO_CM      = 10.0;    // diametro interno
const float VOLUME_MAX_L     = 1.5;     // capacidade util
const float ALTURA_SENSOR_CM = 25.0;    // do sensor ate o fundo (MEDIR na montagem;
                                        // manter folga > 4 cm acima do nivel cheio)

const float AREA_BASE_CM2 = PI * (DIAMETRO_CM / 2.0) * (DIAMETRO_CM / 2.0);   // ~78,54 cm2
const float ALTURA_MAX_CM = VOLUME_MAX_L * 1000.0 / AREA_BASE_CM2;            // ~19,10 cm


  // FAIXA FISICA VALIDA PARA A LEITURA (Leitura fora desta faixa nao corresponde a nenhum nivel possivel)
const float DIST_CHEIO = ALTURA_SENSOR_CM - ALTURA_MAX_CM;   // distancia lida com o reservatorio cheio: 25 - 19,10 = ~5,9 cm
const float DIST_VAZIO = ALTURA_SENSOR_CM;                   // distancia lida com o reservatorio vazio: 25 cm (o fundo)
const float MARGEM_CM  = 2.0;                                // tolerancia nas duas pontas: faixa valida de 3,9 a 27 cm

//limiares de nivel
const float NIVEL_CRITICO    = 10.0;   // abaixo disso: vermelho constante
const float NIVEL_PLENA      = 85.0;   // ate aqui a bomba fica em 100%
const float NIVEL_DESLIGA    = 97.0;   // acima daqui a bomba desliga
const float NIVEL_TRANSBORDO = 99.0;   // acima disso, com a bomba parada: vermelho piscando

const int PWM_MIN = 80;   // piso do PWM (~31%): abaixo disso a ventoinha nao tem torque para girar (abaixo de certa tensão, o motor não gira)
const int PWM_MAX = 255;  // teto do PWM (100%): acima disso, a ventoinha ja esta em plena velocidade

const unsigned long RAMPA_MS = 2000;   // partida  da bomba em rampa, de 0 a 100% em 2 s

// Sensor invalido so e declarado apos 10 s sem leitura valida, conforme a  tabela de sinalizacoes: 100 tentativas x 100 ms.                          
const int INVALIDAS_PARA_FALHA = 100; //sao 100 leituras invalidas seguidas, uma a cada 100 ms.

// PERIODOS DAS TAREFAS (escalonamento por millis, sem espera bloqueante)

const unsigned long PER_SENSOR = 100;   // leitura do sensor e controle da bomba a cada 100 ms
const unsigned long PER_LCD    = 250;   // atualizacao do display a cada 250 ms (4 vezes por segundo)
const unsigned long PER_SERIAL = 1000;  // telemetria a cada 1 s (RF5)

long  duracao;                          // tempo do pulso de eco, em microssegundos
float distanciaCm = DIST_VAZIO;         // distancia filtrada ate a superficie; comeca como "vazio"
float volumeL     = 0.0;
float percentual  = 0.0;                // nivel em percentual da capacidade (0 a 100)
int   pwmAtual    = 0;                  // valor de PWM aplicado neste momento a ventoinha (0 a 255)

bool  leituraValida     = false;  // o sistema comeca em estado seguro, com bomba parada, sensor invalido e nivel 0%
int   invalidasSeguidas = 0;

float amostras[5];        // janela com as 5 ultimas leituras validas, usada pelo filtro de mediana
int   idxAmostra = 0;     // posicao onde a proxima leitura sera gravada na janela (0 a 4, circular)

bool          emRampa = false; // true enquanto a rampa de partida esta em andamento
unsigned long tRampa  = 0; // instante (millis) em que a rampa comecou
unsigned long tSensor = 0, tLcd = 0, tSerial = 0; // instante da ultima execucao de cada tarefa

// LEITURA DO SENSOR
// Os delayMicroseconds formam o pulso exigido pelo protocolo do HC-SR04:
// somam 12 us e nao sao espera de temporizacao.
// Retorna -1 quando nao ha eco dentro do timeout.
float medirDistancia() { // dispara o trig, mede o pulso do ECHO com pulseIn e converte em cms. Devolver -1 se nao houver eco dentro do timeout.
  digitalWrite(trigPin, LOW); // garante o TRIG em nivel baixo antes do pulso
  delayMicroseconds(2); // espera 2 us para estabilizar o nivel baixo
  digitalWrite(trigPin, HIGH); // inicia o pulso de disparo
  delayMicroseconds(10); // mantem o pulso por 10 us, como o HC-SR04 exige
  digitalWrite(trigPin, LOW); //// encerra o pulso; o sensor emite o ultrassom

    // mede o tempo de voo do ultrassom e devolve a duração em microssegundos (quanto tempo o ECHO fica em nivel alto). Se nao houver eco dentro do timeout, devolve 0.
  duracao = pulseIn(echoPin, HIGH, 30000); // mede quanto tempo o ECHO fica em nivel alto;
                                           // desiste apos 30 000 us (~5 m) e devolve 0

  if (duracao == 0) return -1;          // sem eco dentro do limite: devolve -1 para sinalizar leitura invalida
  return duracao * 0.0343 / 2;          // converte velocidade do som em cm: som a 343 m/s = 0,0343 cm/us; divide por 2 (ida e volta)
}

// FILTRO DE MEDIANA  - Rejeita leituras isoladas erradas sem o atraso que uma media introduziria.
float medianaAmostras() { // guarda as cinco últimas leituras boas, ordena uma cópia e devolve a do meio
  float c[5]; // copia local, para nao desordenar a janela original
  for (int i = 0; i < 5; i++) c[i] = amostras[i]; // copia as 5 amostras

  for (int i = 1; i < 5; i++) {   // ordenacao por insercao: percorre a partir do 2o elemento
    float v = c[i]; // valor que sera inserido na posicao certa
    int j = i - 1;  // comeca a comparar com o elemento anterior
    while (j >= 0 && c[j] > v) { c[j + 1] = c[j]; j--; } // desloca para a direita os maiores que v
    c[j + 1] = v; // insere v na posicao encontrada
  }
  return c[2]; // com 5 valores ordenados, o do meio (indice 2) e a mediana
}

/* 
   ATUALIZACAO DO NIVEL (RF1)
   1- Le a distancia e testa se e valida: tem eco e esta dentro da faixa fisica possivel
   2- Se nao for valida, incrementa o contador de invalidasSeguidas; depois de 10 s sem leitura valida, o sensor e declarado fora de servico e declara leituraValida = false
   3- Se for valida, reseta o contador de invalidasSeguidas, declara leituraValida = true, guarda a amostra e calcula a mediana das ultimas 5 amostras boas.
   4- Converte: altura da agua = altura do sensor - distancia; volume = altura * area da base; percentual = volume / volume maximo * 100
 */
void atualizaNivel() {
  float d = medirDistancia(); // faz uma leitura nova do sensor

  bool valida = (d > 0) && // houve eco (medirDistancia nao devolveu -1)
                (d >= DIST_CHEIO - MARGEM_CM) &&  // nao esta mais perto que o nivel cheio permite
                (d <= DIST_VAZIO + MARGEM_CM); // nao esta mais longe que o fundo do reservatorio

  if (!valida) { // leitura descartada:
    invalidasSeguidas++; // soma mais uma invalida na sequencia
    if (invalidasSeguidas >= INVALIDAS_PARA_FALHA) leituraValida = false; // 10 s seguidos: sensor em falha
    return; //   sai sem alterar distancia, volume nem percentual
  }

  invalidasSeguidas = 0;  // leitura boa: zera a sequencia de invalidas
  leituraValida = true;  // o sensor volta a ser considerado confiavel

  amostras[idxAmostra] = d; // grava a leitura na janela da mediana
  idxAmostra = (idxAmostra + 1) % 5;  // faz o indice voltar a 0 apos 4, para circular na janela, cada leitura nova sobrescreve a mais antiga
  distanciaCm = medianaAmostras(); // a distancia usada pelo sistema eh a mediana, nao a leitura crua

  float alturaAgua = ALTURA_SENSOR_CM - distanciaCm; // altura da coluna de agua = altura do sensor - distancia
  if (alturaAgua < 0) alturaAgua = 0; // protege contra valor negativo por pequenos erros de medida

  volumeL = alturaAgua * AREA_BASE_CM2 / 1000.0; // volume = altura x area da base, em cm3; / 1000 converte para litros
  if (volumeL > VOLUME_MAX_L) volumeL = VOLUME_MAX_L; // limita a capacidade maxima

  percentual = volumeL / VOLUME_MAX_L * 100.0; // nivel em percentual da capacidade
}

/* 
   LEI DE CONTROLE (RF2)
     0 a 85%    -> PWM 255, 100%, plena vazao
     85 a 97%   -> map() linear de 255 ate 80
     acima 97%  -> 0%, desligada
     leitura invalida -> 0%, desligada
   */
int calculaPWM() { // aplica a lei de controle e devolve o PWM alvo, de 0 a 255:
  if (!leituraValida)              return 0;  // sensor em falha: bomba desligada, nao se bombeia as cegas
  if (percentual >= NIVEL_DESLIGA) return 0; // 97% ou mais: bomba desligada
  if (percentual <= NIVEL_PLENA)   return PWM_MAX; // ate 85%: plena vazao

  // Entre 85% e 97%: interpolacao linear de PWM_MAX (255) ate PWM_MIN (80).
  // O map() so trabalha com inteiros; multiplicar por 10 preserva uma casa decimal.
  // O fator 10 preserva uma casa decimal, ja que map() trabalha com inteiros.
  return (int) map((long)(percentual * 10), // map interpola de 255 ate 80 entre 85 e 97%
                   (long)(NIVEL_PLENA * 10), (long)(NIVEL_DESLIGA * 10), // faixa de entrada: 850 a 970
                   PWM_MAX, PWM_MIN);  // faixa de saida: 255 a 80
}

/* 
   RAMPA DE PARTIDA
Quando a bomba sai do repouso, limita o PWM a uma reta que vai de 0 a 255 em 2 s
    */
int aplicaRampa(int alvo) {
  if (alvo == 0) { emRampa = false; return 0; } // se a lei de controle pede desligar, desliga na hora e cancela a rampa

  if (pwmAtual == 0 && !emRampa) {   // a bomba estava parada e agora deve ligar:
    emRampa = true;                 // inicia a rampa
    tRampa  = millis();            //e anota o instante de inicio
  }

  if (emRampa) { // durante a rampa:
    unsigned long dt = millis() - tRampa; //   tempo decorrido desde o inicio
    if (dt >= RAMPA_MS) { emRampa = false; return alvo; } //   passaram 2 s: rampa encerrada, vale o alvo

    int limite = (int)((long)PWM_MAX * dt / RAMPA_MS); //   limite proporcional ao tempo: 255 x dt / 2000
    return (limite < alvo) ? limite : alvo;  //   aplica o menor entre o limite e o alvo
  }
  return alvo;  // fora da rampa, vale o alvo da lei de controle
}

// SINALIZACAO POR LED (RF4)
void atualizaLeds() {
  digitalWrite(ledAmarelo,  LOW);
  digitalWrite(ledVermelho, LOW);

  // 1) Sensor invalido -> amarelo
  if (!leituraValida) { // sensor em falha ha mais de 10 s:
    digitalWrite(ledAmarelo, HIGH); //   acende o amarelo
    return;
  }

  // 2) Nivel critico baixo -> vermelho constante
  if (percentual < NIVEL_CRITICO) { // nivel abaixo de 10%:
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
  if (!leituraValida) { // sensor em falha: tela de aviso
    lcd.setCursor(0, 0); lcd.print("SENSOR INVALIDO ");
    lcd.setCursor(0, 1); lcd.print("Bomba desligada ");
    return;
  }

  char l1[17], l2[17]; // buffers das duas linhas: 16 caracteres + o terminador '\0'

  int dInt  = (int)distanciaCm;                          // parte inteira da distancia
  int dDec  = (int)((distanciaCm - dInt) * 10);          // primeira casa decimal
  int volMl = (int)(volumeL * 1000.0 + 0.5);             // volume em mL (0 a 1500)
  int pct   = (int)(percentual + 0.5);                   // nivel arredondado para inteiro
  int duty  = (int)((long)pwmAtual * 100 / 255);         // ciclo de trabalho da ventoinha em % (estado da bomba)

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

  // Define se o pino eh entrada ou saida. O pino do PWM tambem precisa ser definido como saida.

  pinMode(trigPin, OUTPUT); // TRIG eh saida: o Arduino dispara o sensor
  pinMode(echoPin, INPUT); // ECHO eh entrada: o Arduino le a resposta do sensor
  pinMode(fanPin,  OUTPUT); // pino do PWM e saida

  pinMode(ledAmarelo,  OUTPUT); // LEDs sao saidas
  pinMode(ledVermelho, OUTPUT);

  lcd.begin(16, 2);  // envia ao HD44780 a sequencia de inicializacao: 16 colunas, 2 linhas, modo de 4 bits

  for (int i = 0; i < 5; i++) amostras[i] = DIST_VAZIO; // preenche a janela da mediana com "reservatorio vazio"
  analogWrite(fanPin, 0);        // garante a bomba parada na energizacao
}

/* 
   LACO PRINCIPAL
Cada tarefa tem um instante da ultima execucao ( tSensor , tLcd ,
tSerial ) e um periodo. A cada volta, o loop le o millis() uma vez e executa so as tarefas cujo periodo ja passou. As demais tarefas esperam a proxima volta do loop, sem bloquear o programa.
   1) Leitura do sensor e controle da bomba a cada 100 ms
   2) Atualizacao do display a cada 250 ms
   3) Telemetria a cada 1 s
 */
void loop() {
  unsigned long agora = millis(); // tempo desde que o Arduino ligou, em ms

  if (agora - tSensor >= PER_SENSOR) { // passaram 100 ms desde a ultima leitura?
    tSensor = agora;                   //   registra o instante desta execucao
    atualizaNivel();                          // le, valida, filtra, converte
    pwmAtual = aplicaRampa(calculaPWM());    // calcula o PWM pela lei de controle e aplica a rampa
    analogWrite(fanPin, pwmAtual);          //gera o PWM no pino 9 -> MOSFET -> ventoinha
  } 

  atualizaLeds();                           

  if (agora - tLcd >= PER_LCD) {  // passaram 250 ms desde a ultima atualizacao do display?
    tLcd = agora; 
    atualizaLcd();  //   reescreve as duas linhas
  }

  if (agora - tSerial >= PER_SERIAL) { // passou 1 s desde a ultima telemetria?
    tSerial = agora;
    enviaTelemetria();    //   envia uma linha pela serial
  }
}