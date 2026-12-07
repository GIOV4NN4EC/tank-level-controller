# Controlador de Nível para Caixa d'Água

Protótipo em Arduino que mede o nível de um reservatório por ultrassom, mostra o volume armazenado num display LCD e controla a vazão da bomba de enchimento por PWM, reduzindo-a progressivamente na aproximação do nível cheio.

Projeto 2 da disciplina de Microcontroladores.

**Grupo:** Giovanna Alves, Marta Mirely, Nicolas Almeida

---

## O problema

A solução usada na maioria das caixas d'água residenciais é a torneira de boia, que tem três limitações:

- **só distingue cheio de não cheio** — não há como saber quanto resta no reservatório, o que impede planejar o consumo em períodos de racionamento;
- **não informa nada** a ninguém;
- **é mecânica** — emperra ou passa a vazar, e a água escoa pelo ladrão por horas.

Além disso, quando a bomba é desligada de uma vez no nível cheio, a água que já está na tubulação continua entrando e o reservatório transborda.

## A solução

O sistema mede o nível sem contato com a água, converte a medida em volume e percentual a partir das dimensões do reservatório, e controla a bomba em três regimes:

| Nível do reservatório | Bomba |
| --- | --- |
| 0 a 85% | 100% — plena vazão |
| 85 a 97% | redução linear até o piso mínimo de rotação |
| acima de 97% | desligada |

Reduzir a vazão antes do cheio diminui a água que continua chegando depois do desligamento. A partida é feita em rampa de 2 s, para evitar o golpe de aríete na tubulação.

Se o sensor deixar de fornecer leitura válida por 10 s, a bomba é desligada: bombear às cegas é o que provoca transbordamento ou funcionamento a seco.

## Funcionalidades

- Medição ultrassônica da distância até a superfície, com filtro de mediana sobre as 5 últimas leituras
- Conversão em volume (mL) e percentual da capacidade
- Controle de vazão por PWM em três regimes, com rampa de partida
- Display LCD 16×2 com distância, volume, nível e ciclo de trabalho da bomba
- Sinalização por LED das condições críticas
- Telemetria pela serial a cada 1 s
- Escalonamento das tarefas por `millis()`, sem espera bloqueante

### Sinalizações

| Situação | Ativa quando | LED |
| --- | --- | --- |
| Sensor inválido | sem eco ou leitura fora da faixa física por mais de 10 s | amarelo |
| Nível crítico baixo | nível abaixo de 10% | vermelho constante |
| Transbordo iminente | nível acima de 99% com a bomba desligada | vermelho piscando |

Em operação normal os LEDs ficam apagados; o estado detalhado aparece no display.

### Display

```
d:15.0cm   785mL
N: 52%   B:100%
```

Linha 1: distância medida e volume. Linha 2: nível e ciclo de trabalho da bomba.

---

## Hardware

| Componente | Especificação | Qtd. |
| --- | --- | --- |
| Arduino | Uno R3 | 1 |
| Sensor ultrassônico | HC-SR04 | 1 |
| Display | LCD 16×2 paralelo (HD44780) | 1 |
| Ventoinha | 5 V, 40 mm — representa a bomba | 1 |
| MOSFET | IRLZ44N (*logic level*) | 1 |
| Diodo | 1N4007 (roda livre) | 1 |
| LEDs | amarelo e vermelho | 2 |
| Resistores | 220 Ω (gate, LEDs, luz de fundo do LCD) | 4 |
| Resistores | 10 kΩ (pulldown do gate) | 1 |
| Resistor | 2,2 kΩ (contraste do LCD) | 1 |
| Capacitor | 100 µF eletrolítico | 1 |
| Protoboard e jumpers | — | 1 |

Todo o circuito é alimentado pela porta USB do Arduino.

### Ligações no Arduino

| Pino | Função |
| --- | --- |
| D2 | LCD — pino 14 (D7) |
| D3 | LCD — pino 13 (D6) |
| D4 | LCD — pino 12 (D5) |
| D5 | LCD — pino 11 (D4) |
| D6 | LED amarelo (via 220 Ω) |
| D7 | HC-SR04 — TRIG |
| D8 | HC-SR04 — ECHO |
| D9 | PWM para o gate do MOSFET (via 220 Ω) |
| D10 | LED vermelho (via 220 Ω) |
| D11 | LCD — pino 6 (Enable) |
| D12 | LCD — pino 4 (RS) |

O PWM está no pino 9 porque ele é atendido pelo Timer1. O Timer0, dos pinos 5 e 6, também mantém o `millis()`, e alterar sua frequência afetaria o escalonamento do programa.

### Display LCD

| Pino | Nome | Ligação |
| --- | --- | --- |
| 1 | VSS | GND |
| 2 | VDD | 5 V |
| 3 | V0 | 2,2 kΩ até o GND (contraste) |
| 4 | RS | D12 |
| 5 | RW | GND |
| 6 | E | D11 |
| 7–10 | D0–D3 | não conectados (modo de 4 bits) |
| 11 | D4 | D5 |
| 12 | D5 | D4 |
| 13 | D6 | D3 |
| 14 | D7 | D2 |
| 15 | A | 5 V via 220 Ω |
| 16 | K | GND |

### Acionamento da ventoinha

| Componente | Ligação |
| --- | --- |
| Ventoinha | terminal + no 5 V; terminal − no dreno do MOSFET |
| MOSFET | gate em D9 via 220 Ω; 10 kΩ do gate ao GND; fonte no GND |
| Diodo | em paralelo com a ventoinha, faixa (catodo) do lado do 5 V |
| Capacitor | entre 5 V e GND, próximo à ventoinha |

O diodo absorve o pico de tensão gerado pelo enrolamento do motor a cada corte do MOSFET. O resistor de 10 kΩ mantém o MOSFET desligado enquanto o Arduino inicializa.

---

## Como usar

### Ajustar ao reservatório

As dimensões ficam no topo do código. O restante é calculado a partir delas:

```cpp
const float DIAMETRO_CM      = 10.0;   // diâmetro interno do reservatório
const float VOLUME_MAX_L     = 1.5;    // capacidade útil
const float ALTURA_SENSOR_CM = 25.0;   // do sensor até o fundo
```

Meça a altura do sensor na montagem e mantenha pelo menos 4 cm de folga acima do nível cheio: o HC-SR04 não mede abaixo de 2 cm.

### Carregar no Arduino

1. Abra o arquivo `.ino` na Arduino IDE. A biblioteca `LiquidCrystal` já vem instalada.
2. Selecione a placa **Arduino Uno** e a porta.
3. Carregue o programa.
4. Abra o Monitor Serial a **9600 baud** para acompanhar a telemetria.

### Simulação

O projeto foi desenvolvido e validado primeiro no Tinkercad. Na simulação, a ventoinha é representada por um motor CC e o MOSFET por um transistor NPN com 1 kΩ na base. Para variar o nível, clique no sensor ultrassônico durante a simulação e arraste o controle de distância.

### Comportamento esperado

| Distância | Nível | PWM | Ciclo | LED |
| --- | --- | --- | --- | --- |
| 25 cm | 0% | 255 | 100% | vermelho constante |
| 15 cm | 52% | 255 | 100% | apagado |
| 9 cm | 84% | 255 | 100% | apagado |
| 8 cm | 89% | 197 | 77% | apagado |
| 7 cm | 94% | 121 | 47% | apagado |
| 6 cm | 99% | 0 | 0% | vermelho piscando |
| sem eco por 10 s | — | 0 | 0% | amarelo |

### Exemplo de telemetria

```
Dist: 15.0 cm | Vol: 0.785 L | Nivel: 52 % | PWM: 255 | Duty: 100 % | OK
```

---

## Estrutura do código

| Função | Responsabilidade |
| --- | --- |
| `medirDistancia()` | dispara o HC-SR04 e converte o tempo de eco em centímetros |
| `medianaAmostras()` | devolve a mediana das 5 últimas leituras válidas |
| `atualizaNivel()` | valida a leitura e converte distância em volume e percentual |
| `calculaPWM()` | aplica a lei de controle |
| `aplicaRampa()` | limita a subida do PWM na partida |
| `atualizaLeds()` | sinaliza as condições críticas |
| `atualizaLcd()` | atualiza o display |
| `enviaTelemetria()` | envia uma linha pela serial |

O `loop()` não usa `delay()`. Cada tarefa roda no seu período, comparando `millis()` com o instante da última execução:

| Tarefa | Período |
| --- | --- |
| leitura do sensor e controle | 100 ms |
| display | 250 ms |
| serial | 1 s |
| LEDs | a cada volta do laço |

---

## Limitações

- **O nível é simulado manualmente**, aproximando e afastando um anteparo do sensor. O volume é calculado a partir da posição do objeto.
- **A ventoinha representa a bomba.** A variação de rotação mostra a resposta ao PWM, mas como o protótipo não movimenta água, a vazão não é medida.
- **O enchimento não é automático.** A ventoinha não altera a posição do anteparo, portanto no protótipo o controle é em malha aberta. Comprovar que o sistema evita um transbordamento real exige um teste com bomba e reservatório.
- **O PWM opera a cerca de 490 Hz**, frequência padrão do Arduino, o que produz um zumbido audível na ventoinha. Configurar o Timer1 para 25 kHz eliminaria o ruído.
- O valor de `PWM_MIN` é provisório e deve ser confirmado em bancada, subindo o ciclo até a ventoinha girar de forma estável.