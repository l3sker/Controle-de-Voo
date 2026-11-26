<div align="center">

# UNIVERSIDADE FEDERAL DO PIAUÍ
**Curso de Graduação em Engenharia Elétrica**
Disciplina: Programação Estruturada

---

# Controlador PID com Auto-Ajuste em Mecânica de Voo

**Pedro Guilherme Bacelar**
Outubro de 2026

</div>

---

## Sumário

1. [Síntese do Problema](#1-síntese-do-problema)
2. [Objetivo](#2-objetivo)
3. [Método](#3-método)
4. [Modelo de Aeronave](#4-modelo-de-aeronave)
5. [Modelo Físico e Matemático do Problema](#5-modelo-físico-e-matemático-do-problema)
6. [Simulação dos Sensores e Filtro Complementar](#6-simulação-dos-sensores-e-filtro-complementar)

---

## 1. Síntese do Problema

A instabilidade de uma aeronave em torno do **eixo de arfagem (pitch)**, mostrado na Figura 1, é o problema de manter o "nariz" na inclinação desejada, sem que ele suba ou desça de forma descontrolada. Esse problema ocorre porque vários fatores atuam ao mesmo tempo: **perturbações externas, como rajadas de vento e turbulência**, empurram a aeronave para fora da posição correta, a distribuição de peso pode estar desequilibrada, deslocando o centro de gravidade, os motores podem entregar potências ligeiramente diferentes, e as condições de voo mudam constantemente, o que exige correções rápidas e na medida certa.

<div align="center">

**Figura 1 - Eixos de Uma Aeronave**

![Figura 1 - Eixos de uma aeronave: arfagem (eixo lateral), rolagem (eixo longitudinal) e guinada (eixo vertical)](docs/figuras/figura1_eixos.png)

</div>

Quando essas correções são lentas ou exageradas, a aeronave passa a oscilar de forma contínua ou a reagir tarde demais. Isso compromete a **estabilidade do voo**, aumenta o consumo de energia, reduz a precisão da trajetória e o conforto a bordo e, nos casos mais graves, pode levar à perda total de controle, causando acidentes, danos ao equipamento e risco à vida de quem estiver envolvido.

---

## 2. Objetivo

O objetivo deste projeto é desenvolver um programa em linguagem C que mantenha a estabilidade de um **drone** no eixo de arfagem. Para resolver isso, o programa roda continuamente em um ciclo de leitura, cálculo e ação: ele lê os sensores (giroscópio e acelerômetro), estima o ângulo real, calcula o erro em relação ao ângulo desejado e envia a correção aos atuadores, que são os motores, repetindo tudo várias vezes por segundo. O cálculo da correção é feito pelo **algoritmo PID**, uma técnica de controle consagrada e usada em muitas áreas, como controle de temperatura em fornos e estufas, velocidade em motores e veículos, nível de líquidos em tanques e processos industriais, o que mostra que ele é confiável e adaptável a problemas diferentes.

Como o desempenho do PID depende do ajuste dos seus ganhos, **o projeto também implementa a técnica de auto ajuste, em que o programa testa combinações de valores e escolhe a melhor, dispensando o ajuste manual por tentativa e erro.** Por fim, o objetivo final é validar o controlador em simulação, de modo que ele consiga se estabilizar com precisão e segurança diante de perturbações.

---

## 3. Método

O método adotado neste projeto é o desenvolvimento e a validação por simulação, feitos em etapas. Primeiro, a aeronave é representada por um modelo físico do movimento de arfagem, escrito em **linguagem C**, que calcula a cada instante como o ângulo muda a partir da diferença de empuxo entre os motores, das perturbações e do amortecimento do ar. Sobre esse modelo, o programa simula os sensores, giroscópio e acelerômetro (*Sensor Feedback*), com erros parecidos com os reais, **e mistura as duas leituras com um filtro complementar para estimar o ângulo**. Com o ângulo estimado, o programa calcula o **erro** (*Error*) em relação ao ângulo desejado, e um controlador PID (*Compensator*) transforma esse erro em uma correção enviada aos motores (*Actuator Output*), isso retorna ao drone (*Plant*) em um ciclo que se repete continuamente.

<div align="center">

**Figura 2 - Diagrama de blocos de um sistema fechado**

![Figura 2 - Diagrama de blocos de um sistema em malha fechada](docs/figuras/figura2_diagrama_blocos.png)

</div>

Diagrama equivalente em texto:

```
Set Point ──►(+/−)── Error ──► Compensator ──► Actuator Output ──► System (Plant)
               ▲                                                        │
               │                                                        │ Sensor Feedback
               └──────────────── Process Variable ◄─────────────────────┘
```

Os ganhos do PID não são ajustados à mão: o programa usa a técnica de auto ajuste, que roda a simulação várias vezes, com diferentes combinações de ganhos, dá uma nota a cada uma conforme a precisão, a rapidez e a estabilidade da resposta e escolhe a melhor. Com os ganhos definidos, uma janela gráfica mostra a aeronave se estabilizando ao vivo, inclusive diante de um empurrão simulado de vento, e os resultados são gravados em um arquivo CSV para gerar gráficos que comprovam o desempenho.

---

## 4. Modelo de Aeronave

Diante de diversas aplicações de um controlador de voo em aeronaves, o projeto foca a utilização em um drone no eixo entre 2 motores. O modelo adotado trabalha com medidas de um **drone real**, chamado **Quanser QDrone**, observado na Figura 3:

<div align="center">

**Figura 3 - Drone Quanser**

![Figura 3 - Drone Quanser QDrone](docs/figuras/figura3_quanser.png)

</div>

O modelo com as medidas foi retirado do documento da Quanser (*Drone Parametrization*, v 0.4). A seguir, a tabela com as dimensões do drone:

**Tabela 1: Dimensões e massas do drone no eixo de arfagem**

| Grandeza | Símbolo | Valor | Unidade | Origem |
|---|:---:|:---:|:---:|---|
| Distância entre os motores (frente e trás) | - | 0,1758 | m | Quanser |
| Distância de cada lado ao centro de gravidade (braço do momento) | d | 0,0879 | m | Calculado (metade da distância entre motores) |
| Massa do drone (sem bateria) | - | 0,854 | kg | Quanser |
| Massa da bateria | - | 0,267 | kg | Quanser |
| Massa total | m | 1,121 | kg | Quanser |
| Momento de inércia em torno do eixo de arfagem | I | 0,0082 | kg·m² | Quanser |
| Peso total | P = m·g | 11,0 | N | Calculado (g = 9,81 m/s²) |
| Empuxo de equilíbrio por lado | F₀ = P/2 | 5,5 | N | Calculado |

O valor de `d` não foi medido diretamente. Ele vem de uma estimativa do próprio documento da Quanser, em que o braço do momento é metade da distância entre motores. No código, todas as medidas são implementadas em `config.h`, localizado em `src/include/config.h`. O objetivo é sintetizar todas as medidas, parâmetros e dimensões físicas calculadas que são constantes em um único arquivo, facilitando o entendimento do algoritmo.

---

## 5. Modelo Físico e Matemático do Problema

Um drone pode girar em três direções. A arfagem (*pitch*) é o giro em torno de um eixo imaginário que vai de um lado do drone ao outro. **Por motivos didáticos, vamos adotar uma imagem que trata o eixo de arfagem com 2 motores para ajudar a visualização do problema.** Usamos a letra θ (theta) para o ângulo desse giro. Quando θ = 0°, o drone está nivelado com o horizonte; quando θ é positivo, o nariz está para cima; quando é negativo, está para baixo. O drone do projeto tem quatro motores, como dito antes; neste modelo, o eixo de arfagem será a soma vetorial dos motores: F₁ é a soma dos dois motores da frente e F₂, a soma dos dois de trás.

<div align="center">

**Figura 4 – Eixo de Arfagem do Drone**

![Figura 4 - Eixo de arfagem do drone, com F1, F2, centro de gravidade e d = 0,0879 m](docs/figuras/figura4_eixo_arfagem.png)

*Aqui F₁ é maior que F₂: o nariz sobe e o ângulo θ é positivo.*

</div>

Os dois motores ficam à mesma distância `d` do centro de gravidade. Se um empurra mais que o outro, o drone gira em torno desse ponto.

### Peso e empuxo de equilíbrio

Para pairar, os motores empurram para cima exatamente o peso do drone. Dividindo por 4 motores, cada um empurra 2,75 N, e cada lado empurra F_eq = 5,5 N. Pois, P = M · g = 1,121 × 9,81 ≈ 11,0 N; assim, com as forças de cada lado iguais a 5,5 N é o suficiente para sustentar o drone em uma situação onde o ângulo é 0°.

### Força máxima

O documento mostra que 53,8% de comando sustenta o peso. Estendendo em linha reta até 100%, cada motor chega a 5,11 N, e cada lado a 10,22 N. Isso é importante, visto que uma correção do controlador PID deve respeitar os limites físicos do drone e não ultrapassar 10,22 N em um lado. Justificativa matemática apresentada pelo documento:

$$K_f = \frac{M \cdot g}{4 \cdot u_{hover}} = \frac{1{,}121 \times 9{,}81}{4 \times 0{,}538} \approx 5{,}11\ \text{N por motor}$$

**K_f** é a **constante de empuxo** do motor, ou seja, é o fator de escala que traduz o sinal elétrico de controle enviado ao motor na **força física de empuxo** que a hélice de fato gera para empurrar o drone para cima; esse coeficiente depende inteiramente do drone usado. **u_hover** é o **sinal de controle** necessário para que o drone fique parado no ar, mantendo uma altitude constante.

Três equações descrevem o que faz o ângulo mudar e o que precisamos calcular para corrigi-lo.

### Equação 1

Como o drone gira, considere a Segunda Lei de Newton:

$$F = m \cdot a$$

A massa (m) é a "resistência" do corpo ao movimento. Em rotações, isso significa o **Momento de inércia** (I), que mede a resistência de um corpo a alterar o seu estado de movimento de rotação em torno de um eixo; neste caso, o eixo de rotação é o centro de massa. Unidade: **kg·m²**.

A aceleração (a) é o efeito visível dessa mudança, ou seja, o quanto o objeto ganha ou perde velocidade a cada segundo após vencer essa resistência. Em paralelo, existe a aceleração angular (θ″), que mede a mudança de velocidade angular. Novamente, em um sistema de rotação a força resultante é traduzida como o torque resultante (τ), entendido como a "força de giro" aplicada ao corpo, responsável por gerar a aceleração angular. Neste caso, vamos ter o torque de perturbação, o torque de controle e o torque de amortecimento gerado pelo ar. Assim, a Equação 1 fica:

$$I \cdot \theta'' = \tau_{controle} + \tau_{perturbação} + \tau_{ar}$$

Perceba que o torque de amortecimento é sempre contrário ao movimento e depende da velocidade angular instantânea (θ′) do drone e do coeficiente de amortecimento (b); para fins didáticos, vamos adotar **b = 0,01 N·m·s/rad**. Para maior entendimento de τ_ar, considere o drone girando com pouca velocidade: as partículas do ar vão empurrar o drone contra o movimento, mas quando o drone gira com uma alta velocidade, mais partículas de ar e com maior força colidem com o corpo, gerando uma maior resistência e um torque contrário ao movimento. Logo, τ_ar = −b·θ′.

$$I \cdot \theta'' = \tau_{controle} + \tau_{perturbação} - b \cdot \theta' \tag{1}$$

### Equação 2

O giro criado pelos motores. Considere o conceito geral de torque:

$$\tau_{controle} = F \cdot d \cdot \operatorname{sen}\theta$$

Seja θ o ângulo entre a força e a linha de distância. Toda força gerada pelo motor possui 90° (veja a Figura 4), logo sen 90° = 1. A distância (d) é a metade do braço do drone, definida pelas medidas do drone. A força resultante (F) é determinada como a diferença entre F₁ e F₂ dos motores, pois cada força do motor possui rotação contrária ao motor oposto. Assim, a Equação 2 fica:

$$\tau_{controle} = d \cdot (F_1 - F_2) \tag{2}$$

### Equação 3

O erro:

$$e = \theta_{desejado} - \theta \tag{3}$$

O erro é a diferença entre a inclinação que queremos e a que o drone tem agora.

### Relação 1

O comando de controle ao drone é um retorno de um número aplicado no torque dos motores. Vamos adotar o nome Delta (Δ), entendido como um sistema linear:

$$F_1 = F_{eq} + \Delta$$
$$F_2 = F_{eq} - \Delta$$

Existe um Δmax, onde Δmax = F − F_eq = 10,22 − 5,5 = 4,72 N. Isso significa que existe um limite físico do motor para a correção dos motores. Chegando a essa conclusão, vamos considerar o torque máximo de correção no código, dessa forma se assemelhando a um modelo real, o que é importante ao projeto:

$$\tau_{controle} = d \cdot [F_{eq} + \Delta - (F_{eq} - \Delta)]$$

$$\tau_{controle} = 2 \cdot d \cdot \Delta$$

$$\tau_{max} = 2 \cdot d \cdot \Delta_{max} = 2 \cdot 0{,}0879 \cdot 4{,}72 = 0{,}83\ \text{N·m}$$

### Implementação da planta no código

No código, a parte de visualização física é sintetizada no conjunto de arquivos referente à **planta**. Em controle, o termo vem de "planta industrial" e significa o sistema físico que você quer controlar, o "objeto" que reage às suas ordens de acordo com as leis físicas da natureza. Os arquivos são encontrados em `src/include/planta.h` e `src/planta.c`. O estado físico do drone é definido por `struct Planta`, que guarda o ângulo de inclinação e a velocidade instantânea; assim, podemos determinar a posição e a direção da mudança.

Em `planta.c` é observada a função `planta_passo`, que serve para atualizar o estado do drone a cada instante e obedece às equações 1 e 2, guardando na estrutura da planta o ângulo e a velocidade angular do drone.

**Figura 5 – planta.c**

```c
void planta_passo(Planta *sistema, double t_perturbacao, double delta){
    double t_controle, ac_angular; /*Torque de controle e aceleração angular*/
    if(delta < -DELTA_MAX){ /*Saturação em relação ao delta máximo físico*/
        delta = -DELTA_MAX;
    }else if(delta > DELTA_MAX){
        delta = DELTA_MAX;
    }
    t_controle = 2 * D_BRACO * delta;
    /*Equação 1*/
    ac_angular=(t_controle + t_perturbacao - B_AMORT*sistema->vel_angular)/I_ARF;
    sistema->vel_angular += ac_angular*DT;
    sistema->ang_inclinacao += sistema->vel_angular*DT;
    sistema->ang_inclinacaoGraus = sistema->ang_inclinacao * 180/PI_C; /*Converte para graus*/
}
```

Também possui a inicialização da planta, que recebe o ângulo em graus e converte para radianos para usar nos cálculos, introduzida pela função `planta_inicia`.

**Figura 6 – planta.c**

```c
void planta_inicia(Planta *planta, double ang_inicial){
    ang_inicial *= PI_C/180; /*Converte para radianos*/
    planta->vel_angular = 0; /*Começa parado*/
    planta->ang_inclinacao = ang_inicial;
    planta->ang_inclinacaoGraus = ang_inicial * 180/PI_C; /*Converte para graus*/
}

Forca planta_empuxo(double delta){
    Forca f;
    if(delta < -DELTA_MAX){
        delta = -DELTA_MAX;
    }else if(delta > DELTA_MAX){
        delta = DELTA_MAX;
    }
    f.f1 = F_EQUIL + delta;
    f.f2 = F_EQUIL - delta;
    return f;
}
```

Veja que existe uma função `planta_empuxo` que recebe `delta` e aplica em `f1` e `f2`, a força direita e esquerda do motor do drone, respectivamente.

### Conclusão

Na Equação 1, se existe uma perturbação e nenhum torque de controle para contrariá-la, o lado direito não se equilibra e θ″ deixa de ser zero. Com a perturbação, por exemplo, 0,05 N·m, o giro acelera a 6,1 rad/s² e, em meio segundo, o nariz já subiu cerca de 36°; em 1 segundo, passa de 100°, ou seja, **sem correção, o ângulo foge.**

<div align="center">

**Figura 7 – Simulação sem correção**

![Figura 7 - Ângulo θ crescendo sem correção, chegando a 121° em 1 s](docs/figuras/figura7_sem_correcao.png)

</div>

Dessa forma, uma correção na medida errada gera oscilação: como o drone tem inércia, ele não para de girar no instante em que o torque muda. Uma correção fraca demora a trazer o ângulo de volta; uma correção exagerada faz o drone passar do ponto, voltar e passar de novo. Só uma correção bem calibrada leva o ângulo ao valor desejado de forma rápida e sem balançar. Em 1,5 s, a correção fraca ainda marca 1,2°, e a exagerada passa do ponto (−7,2°) e oscila. A ajustada chega a 0° em cerca de 0,4 s, sem balançar (veja a Figura 8):

<div align="center">

**Figura 8 – Resultado da correção de 0,05 N·m**

![Figura 8 - Ângulo inicial de 10° corrigido de três maneiras: fraca, exagerada e ajustada](docs/figuras/figura8_tres_correcoes.png)

</div>

---

## 6. Simulação dos Sensores e Filtro Complementar

Um drone precisa de sensores para estimar seu ângulo em relação ao eixo horizontal e a velocidade angular. O sensor mais conhecido é o **MPU6050**, que utiliza um acelerômetro e um giroscópio e funciona como o "senso de equilíbrio" de um dispositivo eletrônico, traduzindo movimentos físicos em dados digitais que um microcontrolador consegue ler. Ele faz isso combinando três componentes internos em um só chip.

No projeto, a planta sabe o ângulo verdadeiro do drone, mas um drone real nunca tem acesso à verdade: só tem o que o MPU6050 mede, e essa medida vem suja. O módulo pega a verdade da planta e a estraga de propósito, do mesmo jeito que o sensor real estragaria. Assim, o filtro e o PID são testados em condições realistas. Utilizando o datasheet do sensor, é possível observar que o giroscópio mede a velocidade de giro em rad/s e o ruído padrão possui **velocidade real + bias (erro fixo) + ruído pequeno (variável)**; o acelerômetro mede o ângulo e o seu ruído característico é determinado por **ângulo real + ruído maior (variável)**. Novamente utilizando o datasheet, os valores de intervalo dos ruídos foram retirados considerando a pior situação de erro, até 5 vezes maior que o nominal.

| Parâmetro | Valor no Datasheet | Adotado |
|---|:---:|:---:|
| Ruído Giroscópio | 0,005 rad/s | 0,015 rad/s |
| Ruído Acelerômetro | 0,02 rad | 0,15 rad |
| Bias | 0,02 rad/s | 0,06 rad |

No código, com o objetivo de randomizar o ruído a cada momento, utilizam-se as funções `rand()` e `srand(time(NULL))` para gerar valores aleatórios. O `rand` é uma função pseudoaleatória e precisa da *seed* oferecida por `srand()`, onde `time(NULL)` atualiza o valor a cada segundo. Utilizando esse conceito para um intervalo [−Ruído máximo, Ruído máximo], a fórmula é:

```c
int numero = min + (rand() / RAND_MAX) * (max - min)
```

Implementando nas funções `gerar_ruido` e `sensores_inicia`, essa parte é encontrada em `src/controlador.c`:

**Figura 9 – controlador.c**

```c
Ruido gerar_ruido(void){
    Ruido gerador;
    double min = -RUIDOMAX_GIROSCOPIO;
    double max = RUIDOMAX_GIROSCOPIO;

    gerador.ruido_menorGiro = min + ((double)rand() / RAND_MAX) * (max - min);

    min = -RUIDOMAX_ACELEROMETRO;
    max = RUIDOMAX_ACELEROMETRO;

    gerador.ruido_maiorAcc = min + ((double)rand() / RAND_MAX) * (max - min);
    return gerador;
}

void sensores_inicia(void){
    srand(time(NULL));
}
```

Todos os valores são guardados no sistema através da função `sensor_ler`, também encontrada em `controlador.c`.

---

## Estrutura de arquivos mencionada

```
.
├── src/
│   ├── controlador.c
│   ├── planta.c
│   └── include/
│       ├── config.h
│       └── planta.h
└── docs/
    └── figuras/        # imagens das Figuras 1 a 8
```

## Referências

- Quanser. *Drone Parametrization*, v 0.4.
- Datasheet do sensor MPU6050 (acelerômetro e giroscópio).