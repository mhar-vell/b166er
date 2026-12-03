# RELATORIO63 — reagir ao tombamento: alerta, ABORT inclinado e limiares — 03 Dez 2026

Marco, sobre as três propostas do RELATORIO62: "Aprovo as três". Branch `feat/tombamento-reacao`, em cima de
`feat/imu-chassi-tombamento` (PR #133).

## Resumo

- **Zero tombos em 24 execuções com a chave emperrada** (dura, muito dura, travada, lingueta travada), contra **10 em 19**
  no RELATORIO62. A inclinação real máxima caiu de 55–80° para **≤ 5,9°**.
- A reação foi exercitada na primeira bateria: o alerta disparou a 5°, a missão parou de forçar, o ABORT esperou **sem
  manobra** e o robô **nivelou sozinho em 9,1 s**; só então seguiu. Parar o braço bastou, sem recuo ativo.
- **Nenhum alarme falso** dos limiares novos (5° e 10°) em 10 missões nominais: a operação normal ficou ≤ 0,7°.
- Na simulação, o rumo pela IMU custa um pouco: nominal 8/10 com a IMU contra 5/5 com a odometria (que na simulação é a
  pose verdadeira). As duas falhas foram perda do olhal no arco1, com o erro de posição da fusão (≤ 15 mm) do tamanho do
  limite do teste (15 mm).

## As três correções

| | antes | agora |
|---|---|---|
| limiares (`tilt_monitor`) | alerta 0,25 rad (14°), crítico 0,45 rad (26°) | **0,087 rad (5°)**, **0,175 rad (10°)** |
| reação da missão | só o crítico abortava as fases | **alerta ou crítico** (`tilt_alarme`) aborta fases, recuo e navegação |
| navegação (`_navigate_to`) | não consultava a inclinação | para a base no alerta |
| ABORT | saída do anel, recuo e retorno sempre | com alerta/crítico: **base parada, nenhum comando ao braço**, espera nivelar até `~abort_nivelar_s` (30 s); nivelou → segue; não nivelou → encerra parado |

O braço para porque a missão deixa de comandá-lo (e o controlador é silenciado no ABORT); o servo e o firmware emulado
continuam parando os motores no crítico, como antes.

## Baterias (IMU no chassi, rumo pela IMU, janelas abertas)

| bateria | condição | execuções | resultado | inclinação real máx. | alerta |
|---|---|---|---|---|---|
| `reacao_v1` | dura | 3 | 1 OK, 2 abortadas | 0,7°, **5,0°**, 0,9° | 1 (nivelou em 9,1 s) |
| | muito dura | 3 | abortadas | 3,8°, 0,8°, 4,4° | — |
| | travada | 3 | abortadas | **4,6°**, 0,7°, 0,7° | 1 |
| | lingueta travada | 3 | abortadas | **5,9°**, 1,2°, 0,7° | 1 |
| `reacao_v2` (código final) | nominal | 5 | **3 OK** | ≤ 0,7° | — |
| | dura | 3 | abortadas | ≤ 1,7° | — |
| | muito dura | 3 | 1 OK, 2 abortadas | ≤ 0,7° | — |
| | travada | 3 | abortadas | ≤ 3,3° | — |
| | lingueta travada | 3 | abortadas (a 3ª passou da janela de 11 min ainda voltando no ABORT) | ≤ 2,6° | — |
| `odom_cmp` (mesmo código, rumo pela odometria) | nominal | 5 | **5 OK** | ≤ 0,7° | — |

Na `reacao_v2` o robô não chegou ao alerta: as fases abortaram antes pelos critérios normais (tempo da libera, saídas que
não fecham). Não sei separar quanto disso vem das correções e quanto da configuração (rumo pela IMU) — a pergunta que
importa, se a missão tomba o robô com a chave emperrada, tem resposta: não, em 24 de 24.

`reacao_v1` rodou com um defeito da fusão (−25° de rumo fixos depois do teleporte do reset; ver abaixo), que derrubou as
5 nominais dela (fora da tabela); as de chave emperrada ficaram, porque o que medem é a inclinação.

## A fusão do rumo: mais um defeito, corrigido

Depois de um salto da odometria (o teleporte do reset), a primeira leitura da IMU posterior ao salto ainda trazia a
orientação de antes, porque a física fica pausada no reset; virava a referência e o rumo ficava −25° fora a missão
inteira. Agora a referência só é tomada com uma leitura **0,3 s depois do salto** (`~fus_reancora_s`); até lá o rumo segue
a odometria. No robô real a odometria não salta.

## IMU × odometria na simulação

| | rumo pela IMU (`rumo_imu` + `reacao_v2`) | rumo pela odometria (`odom_cmp`) |
|---|---|---|
| nominais OK | 8/10 | 5/5 |
| erro de posição da base (máx.) | 13–15 mm | 7 mm (só o atraso entre as mensagens) |
| falhas | 2× perdeu o olhal no arco1 (−20 e −15,3 mm, limite 15) | — |

Na simulação a odometria é a verdade, então a fusão só pode perder ali; no robô real é o contrário (odometria 9× no giro).
A diferença sugere que o erro de posição da fusão pesa no teste de perda do olhal; 5 contra 10 execuções não bastam para
afirmar.

## Propostas (decisão do Marco)

1. Incorporar as três correções (esta PR).
2. **Rumo pela IMU:** manter como planejado para o robô real, e reduzir o erro de posição da fusão antes da bancada — por
   exemplo, filtrar o ruído da orientação da IMU ou corrigir o rumo pela parede medida no laser durante a manipulação.
   Alternativa: só aumentar a tolerância do teste de perda do olhal (hoje 15 mm). Recomendo a primeira.
3. Depois de mover a IMU no robô: giro de 50° na bancada comparando os modos `orientation` e `gyro`.

## Arquivos

- `reacao_v1/`, `reacao_v2/`, `odom_cmp/` — `resumo.tsv`, `progresso.txt` e, por execução, `run.log`, `reset.log` e
  `sonda_2hz.csv`.
- O roteiro passou a recolocar a chave uma segunda vez quando ela some do mundo logo depois de o stack subir (aconteceu
  duas vezes com a interface gráfica aberta).
