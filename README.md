# Controle de Voo: PID com autoajuste para estabilização de drone em arfagem

Simulação em C de um drone que mantém o nariz no ângulo desejado (eixo de arfagem, ou *pitch*) mesmo com vento e turbulência. A correção é calculada por um **controlador PID**, e os ganhos (Kp, Ki e Kd) são escolhidos por um **autoajuste automático**: o programa testa combinações, dá uma nota a cada uma e fica com a melhor.

Feito apenas em simulação, sem drone real.

![Estabilização do Drone](graficos/janela.gif)

> Relatório completo (problema, modelo físico, equações, código comentado e resultados): [docs/relatorio.pdf](docs/relatorio.pdf)

## O problema

Vento, turbulência, peso mal distribuído e motores com potências diferentes empurram o drone para fora do ângulo desejado. Se a correção for lenta, ele demora a voltar; se for exagerada, ele oscila. O programa precisa corrigir na medida certa, centenas de vezes por segundo.

## Como funciona

A cada passo de 5 ms, o programa repete este ciclo:

```
sensores (MPU6050 simulado) -> filtro complementar -> erro -> PID -> motores -> planta
```

| Módulo | Arquivo | O que faz |
|---|---|---|
| Planta | `src/planta.c` | Modelo físico do drone (parâmetros do Quanser QDrone). |
| Sensores | `src/controlador.c` | Simulam giroscópio e acelerômetro com ruído e erro fixo (*bias*). |
| Filtro complementar | `src/controlador.c` | Combina os dois sensores para estimar o ângulo e o bias do giroscópio. |
| PID | `src/controlador.c` | Calcula a correção Δ (em newtons) com anti-windup. |
| Simulação e autoajuste | `src/simulacao/simulacao.c` | Roda o ciclo completo, calcula as métricas e busca os melhores ganhos. |
| Janela | `src/janela/main_janela.c` | Mostra o drone ao vivo (raylib + raygui). Só desenha e lê o mouse; a física fica nos outros módulos. |

### Modelo físico

```
I · θ'' = τ_controle + τ_perturbação − b · θ'        (1)
τ_controle = d · (F1 − F2) = 2 · d · Δ               (2)
e = θ_desejado − θ                                   (3)
F1 = F_eq + Δ        F2 = F_eq − Δ
```

`θ` é o ângulo, `I` o momento de inércia, `b` o amortecimento do ar, `d` a distância de cada lado ao centro de gravidade, `F1` a força dos dois motores da frente e `F2` a dos dois de trás.

Parâmetros do QDrone (todos em `src/include/config.h`): distância entre motores 0,1758 m (d = 0,0879 m), massa total 1,121 kg, I = 0,0082 kg·m², F_eq = 5,5 N por lado. O limite do motor é 10,22 N por lado, então Δ fica entre −4,72 N e +4,72 N, o que dá um torque máximo de 0,83 N·m. O amortecimento b = 0,01 N·m·s/rad é um valor adotado, e não vem da Quanser.

### Sensores e filtro complementar

O giroscópio mede a velocidade de giro: é rápido, mas acumula erro (deriva). O acelerômetro mede o ângulo pela gravidade: não deriva, mas é ruidoso. O filtro usa o melhor de cada um:

```
ângulo = α · (ângulo + velocidade_corrigida · dt) + (1 − α) · ângulo_acelerômetro      (4)
bias_estimado = bias_estimado − (ângulo_acelerômetro − ângulo_estimado) · dt           (5)
α = τ / (τ + dt) = 0,98039        (τ = 0,25 s, dt = 0,005 s)                           (6)
```

| Parâmetro | Valor no datasheet (MPU6050) | Adotado na simulação |
|---|---|---|
| Ruído do giroscópio | 0,005 rad/s | 0,015 rad/s |
| Ruído do acelerômetro | 0,02 rad | 0,15 rad |
| Bias do giroscópio | 0,02 rad/s | 0,06 rad/s |

O ruído é sorteado com `rand()` e uma semente fixa (`srand(1)`), então cada simulação com os mesmos ganhos dá o mesmo resultado.

### PID

```
Δ = Kp · e  +  Ki · ∫e dt  −  Kd · velocidade_angular
```

- **Termo D:** usa a velocidade angular que o giroscópio já mede, em vez de derivar o erro. Assim não há "tranco" quando o ângulo desejado muda, e não se amplifica o ruído do ângulo.
- **Saturação:** a saída é limitada a ±4,72 N, o limite físico dos motores.
- **Anti-windup:** quando a saída satura, a integral para de acumular, o que evita ultrapassagens grandes depois que a perturbação termina.

### Perturbação

O vento é uma função afim com janela de tempo: `τ(t) = b + a · (t − t_ini)`, valendo 0 antes de `t_ini`, congelada em `t_fim` e limitada entre um mínimo e um máximo. Com uma fórmula só dá para fazer vento constante (a = 0), rajada ou rampa.

### Autoajuste

1. **Cenários fixos:** (A) começa a 10° sem vento, (B) vento constante de 0,05 N·m e (C) vento em rampa de 0,1 N·m/s.
2. **Métricas** de cada simulação: ITAE (erros que demoram a sumir pesam mais), IAE (erro acumulado), pico (maior erro, em graus) e instável (|ângulo| > 60°).
3. **Nota (custo):** soma, nos 3 cenários, de `1,0 × ITAE + 0,05 × pico`. Se o drone fica instável em algum cenário, a nota vira 1.000.000 e a combinação nunca vence.
4. **Busca grossa:** grade de 6 × 6 × 6 = 216 combinações em escala logarítmica (cada valor é cerca de 2,5 vezes o anterior), com Kp e Ki entre 1 e 100 e Kd entre 0,1 e 10.
5. **Refinamento recursivo:** testa 3 × 3 × 3 vizinhos do melhor ponto, reduz o passo (o fator vira a raiz quadrada a cada nível) e se chama de novo, por 3 níveis. O custo nunca piora de um nível para o outro, porque o centro sempre é testado.

Resultado no meu teste: **Kp = 100, Ki ≈ 39,81, Kd ≈ 3,98** (custo ≈ 1,06). Os valores podem variar um pouco entre computadores, porque o `rand()` do Windows e o do Linux são diferentes.

## Pré-requisitos

- [gcc](https://www.msys2.org/) (testado com gcc 16.2.0, MSYS2 UCRT64, no Windows)
- [raylib](https://www.raylib.com/) instalada no compilador
- [gnuplot](http://www.gnuplot.info/) no PATH (opcional, só para o gráfico)

## Como compilar e executar (PowerShell)

Na pasta do projeto:

```powershell
gcc src/janela/main_janela.c src/simulacao/simulacao.c src/planta.c src/controlador.c -Isrc/include -Wall -Wextra -o controle.exe -lraylib -lopengl32 -lgdi32 -lwinmm -lm
.\controle.exe
```

A pasta `dados/` precisa existir (o programa grava o CSV nela).

Quer só testar? Baixe o `controle-v1.0-windows.zip` na aba [Releases](../../releases), extraia a pasta inteira (o `.exe`, a `libraylib.dll` e a pasta `dados`) e abra o `controle.exe`. Não precisa instalar nada.

## Como usar

1. Ao abrir, o programa roda o autoajuste e imprime no terminal os ganhos escolhidos.
2. Na tela de configuração, preencha o vento e o ângulo inicial:

| Campo | Significado | Unidade | Padrão |
|---|---|---|---|
| `b` | valor inicial do vento | N·m | 0,0 |
| `a` | quanto o vento cresce por segundo | N·m/s | 0,3 |
| `t_ini` | quando o vento começa | s | 1,0 |
| `t_fim` | quando o vento deixa de crescer | s | 3,0 |
| `minimo` e `maximo` | limites do vento | N·m | −1,0 e 1,0 |
| `ang_ini` | ângulo inicial do drone (−60° a 60°) | graus | 0,0 |

3. Clique em **Iniciar**. A janela mostra o drone se estabilizando, em câmera lenta (0,25×).
4. **Feche a janela** para finalizar o arquivo `dados/teste_janela.csv` (colunas: `tempo, angulo_real, angulo_estimado, desejado, delta, perturbacao`).
5. Para gerar o gráfico, rode:

```powershell
gnuplot graficos/janela.gp
```

O gráfico é salvo em `graficos/janela.png`. Dica: use `ang_ini = 10` para ver o drone voltando a 0° antes do vento.

## Estrutura

```
src/
  planta.c            física do drone
  controlador.c       sensores, filtro complementar e PID
  simulacao/          simulação, métricas e autoajuste
  janela/             interface (raylib + raygui)
  include/            arquivos .h, config.h (constantes) e raygui.h
graficos/             script do gnuplot e imagens
dados/                CSV gerado pela simulação
```

## Limitações

- Modelo simplificado: apenas o eixo de arfagem, sem aerodinâmica completa.
- Ruído, bias, amortecimento e perturbações de teste foram adotados por mim, e não medidos em um drone real.
- O pico mede o maior erro, incluindo o ângulo inicial. Por isso, no cenário A ele vale sempre 10°.
- Kp ficou no limite superior da faixa do autoajuste, e a nota não penaliza ganho alto nem esforço de controle.
- As forças F1 e F2 (`planta_empuxo`) estão implementadas, mas ainda não foram usadas.

## Referências

- QUANSER. *Drone Parametrization: Physical System Parameters, Autonomous Vehicles Research Studio*. Versão 0.4. Quanser Inc.
- MOJUMDER, M. R. H.; ROY, N. K. *Review of meta-heuristic optimization algorithms to tune the PID controller parameters for automatic voltage regulator*. arXiv:2409.00538v1, 2024. https://arxiv.org/abs/2409.00538
- ISLAM, T. et al. *Comparison of complementary and Kalman filter based data fusion for attitude heading reference system*. AIP Conference Proceedings, v. 1919, 020002, 2017. https://doi.org/10.1063/1.5018520
- INVENSENSE. *MPU-6000 and MPU-6050 Product Specification*. Revisão 3.2, 2011.
- RODRIGUES, E. S. S. *Desenvolvimento de sistema de captura de movimento humano utilizando IMU*. Monografia, UnB Gama, 2018.
- BUDIONO, P. P. *Optimasi kendali PID dengan metode Ant Colony Optimization pada quadrotor pada keadaan melayang*. Universitas Gadjah Mada, 2015.
- NEVES, M. G. S. *Auto-tuning de Controladores PID pelo método Relay*. Dissertação de mestrado.
- [raylib](https://www.raylib.com/) e [raygui](https://github.com/raysan5/raygui), de Ramon Santamaria (Raysan).