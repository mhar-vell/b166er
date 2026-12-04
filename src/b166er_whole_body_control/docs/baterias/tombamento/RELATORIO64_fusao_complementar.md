# RELATORIO64 — o rumo da IMU por filtro complementar — 04 Dez 2026

Marco, depois do RELATORIO63: "vamos seguir com o refino da fusão". Branch `feat/tombamento-reacao` (PR #134).

## Resumo

- **Com o filtro complementar (τ = 0,1 s), 10 de 10 missões nominais com o rumo pela IMU**, contra 8 de 10 com a
  orientação crua (RELATORIO63) e 5 de 5 com a odometria.
- O problema não era o erro de posição da fusão: era o **ruído do rumo**. A orientação crua oscila ~0,34° entre leituras
  (até 1,4°); com a ferramenta a ~0,7 m da base, cada grau move a ponta estimada ~12 mm, perto do limite de 15 mm do teste
  de perda do olhal.
- Achado de infraestrutura: **o stack de simulação degrada depois de ~2500 s**. Todas as execuções que começaram depois
  disso falharam (5 de 5); nenhuma bateria anterior tinha passado de 5 execuções por stack. O roteiro agora reinicia o
  stack a cada 5.

## Diagnóstico

Na manipulação (bateria `reacao_v2`, orientação crua), o erro de posição da base fica **constante** (~9 mm), e o teste
de perda do olhal mede a deriva **desde a captura** — um erro constante se cancela. O que varia é o erro de rumo:

| erro de rumo na manipulação | valor |
|---|---|
| desvio | 0,33° |
| variação entre leituras (50 ms) | média 0,34°, máx. 1,41° |
| depois de média móvel de 1 s | desvio 0,09° |

É ruído rápido, que um filtro remove.

## O filtro

`imu_yaw_mode:=complementar` (padrão): a cada leitura da IMU, o rumo avança pelo giroscópio (com o viés estimado com a
base parada) e é puxado para a orientação com constante de tempo τ; reinicia na orientação em saltos > 20° (teleporte).

A primeira versão, com **τ = 1 s**, piorou: herdou o giroscópio simulado, que tem viés (~1,4 °/s residual) e escala
(~+20%) ruins — erro de −1,4° parado e −3,4° nos giros, posição até 33 mm, 2 nominais abortadas. Varredura fora do ROS
com esses defeitos reproduzidos (orientação com ruído de 0,5°):

| τ | erro médio parado | ruído parado | erro girando a 17 °/s |
|---|---|---|---|
| 1,0 s | +1,37° | 0,06° | 4,74° |
| 0,2 s | +0,25° | 0,12° | 1,16° |
| **0,1 s** | **+0,11°** | **0,17°** | **0,81°** |
| sem filtro | 0,00° | 0,51° | 1,27° |

Com τ = 0,1 s o ruído cai a ~1/3 sem o viés da versão de 1 s. No robô real, com um giroscópio de verdade, o filtro só
tende a melhorar.

## Baterias (IMU no chassi, rumo pela IMU, janelas abertas)

| bateria | filtro | execuções válidas | OK | rumo (máx / médio) | posição máx. |
|---|---|---|---|---|---|
| `reacao_v2` + `rumo_imu` | orientação crua | 10 | 8 | 2–3° / −0,4° | 13–15 mm |
| `fusao_cf` | τ = 1 s | 2 | 0 | 6° / −1,5° | 25–33 mm |
| `fusao_cf2` (1–5) + `fusao_cf3` | **τ = 0,1 s** | 10 | **10** | ~2,0° / −0,37° | 10–16 mm |
| `odom_cmp` | odometria | 5 | 5 | — | 7 mm |

Desvio do rumo na manipulação com τ = 0,1 s: 0,14° (crua 0,33°).

## O stack que degrada

Juntando todas as baterias pelo tempo de simulação desde que o stack subiu:

| início da execução | execuções | OK |
|---|---|---|
| até ~2100 s (as 5 primeiras de cada stack) | 25 | 23 (as 2 falhas: orientação crua, perda do olhal) |
| depois de ~2500 s (`fusao_cf2` 6–10) | 5 | **0** |

As cinco falharam no destrava ou na libera (whole-body a 27–31 mm do alvo, tolerância 20 mm), com o erro de rumo e de
posição **iguais** aos das cinco OK. A causa não está identificada (candidatos: estado da chave depois de dezenas de
resets, firmware emulado, precisão do tempo de simulação). `bateria_tombamento.sh` agora reinicia o stack a cada
`RUNS_POR_STACK` (padrão 5) execuções. Vale rever as baterias antigas de 25 execuções: se rodaram num stack só, as
últimas podem ter sofrido o mesmo.

A chave dura com τ = 0,1 s (`fusao_cf2`, 3 execuções, stack novo) abortou sem tombar (≤ 1,2°), com erro de rumo médio
−1° e posição 25–27 mm, pior que nas nominais; não investigado.

## Propostas (decisão do Marco)

1. Incorporar o filtro complementar (τ = 0,1 s) como padrão do rumo pela IMU (já nesta PR).
2. Investigar a degradação do stack depois de ~2500 s, que afeta todas as baterias longas.
3. Na bancada, depois de mover a IMU: giro de 50° comparando `complementar`, `orientation` e `gyro`.

## Arquivos

`fusao_cf/`, `fusao_cf2/`, `fusao_cf3/` — `progresso.txt` e, por execução, `run.log`, `reset.log`, `sonda_2hz.csv`.
