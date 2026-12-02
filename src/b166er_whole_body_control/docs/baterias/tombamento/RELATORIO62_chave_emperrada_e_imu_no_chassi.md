# RELATORIO62 — chave emperrada, tombamento e a IMU no chassi — 02 Dez 2026

Marco, depois do teste completo na bancada (01 Dez): "vamos mudar a IMU para o chassi", e antes disso "a gente ainda deve
realizar simulações onde a força para abrir uma chave possa gerar um possível tombamento, e a IMU seria o sensor que
detectaria isso"; "a chave poderia estar emperrada". Branch `feat/imu-chassi-tombamento`.

## Resumo

- **A IMU no chassi detecta o tombamento tão bem quanto no L1.** Nas duas montagens, o alerta do `tilt_monitor` saiu 0,05
  a 0,4 s *antes* de a inclinação real passar do limiar, e nenhum tombo aconteceu sem alerta. Com o robô de pé, o erro
  médio da IMU foi 0,22–0,23° nas duas. A IMU no L1 teve picos de erro maiores (até 16,6°) com o braço forçando a chave,
  compatíveis com a flexão do J1 sob carga. A mudança para o chassi não perde a detecção.
- **Com a chave emperrada, a missão tomba o robô.** Em 19 execuções com a lâmina dura, muito dura ou travada, o robô
  virou (inclinação real ≥ 45°) em **10**, e em outras 2 passou de 25°. A IMU avisou em todas. **O problema é a reação**:
  o alerta não faz nada, e o ABORT continua mexendo o braço e a base com o robô inclinado.
- O punho trabalha **no limite** (J4 a 4,2 N·m) já com a chave nominal.

## Desenho

| condição | como foi emulada | força no olhal (ordem) |
|---|---|---|
| nominal | atrito da lâmina 1,5 N·m (o de sempre) | ~7,5 N |
| dura | atrito 10 N·m | ~50 N |
| muito dura | atrito 40 N·m | ~200 N |
| travada | `blade_joint` **fixa** | sem limite |
| lingueta travada | `lingueta_joint` **fixa** (o destrava não acontece) | — |

- Montagens da IMU: `imu_mount:=l1` (como no robô hoje) e `imu_mount:=chassi` (sobre o `top_plate`, posição provisória).
- 3 execuções por condição e montagem (a muito dura no L1 tem 4: a `run0` é de antes de um reset falhar).
- Stack: `mode:=gazebo braco:=malha_aberta garra_dx:=0.0`, missão completa (`chave_mission.launch garra_dx:=0.0`).
- Sonda a 20 Hz (`sonda_tombamento.py`): inclinação real pelo Gazebo, inclinação pela IMU, alerta e crítico do
  `tilt_monitor` (0,25 e 0,45 rad = 14,3° e 25,8°), ângulo da lâmina, curso da lingueta, esforço do J4, comandos e
  velocidade real da base.
- **Duas emulações descartadas:** travar a lâmina com curso zero (limite inferior = superior) **derrubou o gzserver**
  (segfault), e travar por atrito alto não segurou a lingueta (ela percorreu os 20 mm, e as 3 execuções "travadas" deram
  OK; ficaram em `v1/l1/lingueta_atrito_invalida`, fora da contagem). A versão válida usa junta fixa com
  `preserveFixedJoint`.

## Resultado

| condição | IMU no L1 | IMU no chassi |
|---|---|---|
| nominal | 3 OK, inclinação ≤ 0,7° | 2 OK + 1 aborto do engate (chave não abriu), ≤ 0,7° |
| dura | **3 viraram** (80°, 55°, 55°) | **1 virou** (76°), 1 abortou a 3,4°, 1 OK (1,9°) |
| muito dura | **3 viraram** (56°, 73°, 74°), 1 abortou a 20° | **2 viraram** (73°, 55°), 1 abortou a 1,2° |
| travada | **1 virou** (74°), 17°, 6° | 26°, **31°**, 1°, nenhuma virou |
| lingueta travada | 14°, 17°, 7°, nenhuma virou | 2°, 7°, 5°, nenhuma virou |

A diferença entre as colunas nas condições de lâmina **não é efeito da IMU**: ela só mede. É variação de execução para
execução (pequenas diferenças no engate decidem se o punho satura e o ABORT entra), e 3 execuções por célula não medem uma
taxa. Somando as montagens, com a lâmina emperrada: **10 tombos em 19**.

### Detecção (o que compara as montagens)

| | IMU no L1 | IMU no chassi |
|---|---|---|
| erro médio com o robô de pé (inclinação real < 25°) | 0,23° | 0,22° |
| erro máximo de pé (maioria das execuções) | ≤ 1° | ≤ 1° |
| picos de erro de pé | 16,6°, 11,2°, 5,9°, 4,3° | 5,9° (uma vez) |
| alerta × inclinação real cruzando 14,3° | 0,05–0,4 s antes | 0,1–0,35 s antes |
| tombos sem alerta | 0 | 0 |

### Como o robô tomba

| | o que a sonda mostra |
|---|---|
| 14° → 25° | **ainda na manipulação** (libera, arco1, arco2, destrava), em 7 a 35 s, com a base praticamente parada (vx ≈ −0,01 m/s): **o braço força a chave e inclina o robô**; o alerta dispara e nada reage |
| crítico (25,8°) | a missão aborta |
| ≥ 30° | **no ABORT**: em 8 de 11 casos com a base parada, durante a saída do anel (`saida_sobe`, `saida_eixo`), que empurra a chave emperrada; em 3 casos com a base **girando** (wz ±0,40, o retorno à partida) |

No ABORT (`chave_mission.py:2508–2545`) a sequência é sair do anel pelo eixo, recuar 0,25 m com as rodas, recolher o
braço e navegar de volta à partida. Nenhum passo consulta o `tilt_critical`; a missão só o usa para *entrar* no ABORT, e
o corte do `fuzzy_wb_controller` não vale porque o ABORT publica no `/cmd_vel` por conta própria.

## Ressalvas

- O robô simulado pesa **54,3 kg** no modelo; o real, 60 a 65 kg (estimativa de 01 Out). A simulação tende a tombar com
  um pouco menos de força: é conservadora.
- A força que inclina vem do braço (J2 80 N·m e J3 50 N·m no modelo). Sustentar o próprio braço já exige ~40 N·m no J2
  real, então a ordem de grandeza é plausível, mas o torque máximo real dos motores não é conhecido.
- A chave real nunca foi medida: não sabemos se ela chega a 10 N·m de atrito. "Emperrada" aqui é um cenário de falha.
- Gazebo/ODE: juntas com curso zero derrubam o servidor; atrito em junta prismática com `implicitSpringDamper` não segurou.

## Propostas (decisão do Marco)

1. **Seguir com a IMU no chassi.** A detecção é a mesma, e com ela o rumo da base passa a ser medido
   (`base_yaw_source:=imu`, commit 1cf26f71). No modelo, a posição é provisória até a IMU ser fixada e medida.
2. **Reagir no alerta:** ao passar do alerta durante a manipulação, parar de forçar e aliviar o braço, antes do crítico.
3. **ABORT com o robô inclinado:** não fazer as manobras de saída do anel nem mover a base enquanto houver alerta ou
   crítico; aliviar e esperar nivelar. Vale também no robô real, que usa os mesmos nós.
4. **Baixar os limiares** (por exemplo 5° de alerta e 10° de crítico): a operação normal fica abaixo de 1°, e 25,8° está
   perto do ponto de virar (as execuções travadas pararam em 26° e 31° sem virar).

Depois das correções, repetir esta bateria (`bateria_tombamento.sh`) para medir.

## Arquivos

- `sonda_tombamento.py`, `bateria_tombamento.sh`, `analisa_tombamento.py` — sonda, roteiro e resumo.
- `v1/resumo.tsv` — uma linha por execução; `v1/progresso.txt` — linha do tempo da bateria.
- `v1/<montagem>/<condição>/runN/` — `run.log` da missão, `reset.log` e `sonda_2hz.csv` (sonda reduzida de 20 para 2 Hz).
