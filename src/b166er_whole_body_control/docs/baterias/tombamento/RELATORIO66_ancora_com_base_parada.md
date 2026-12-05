# RELATORIO66 — a fusão do rumo ancorada com a base parada — 05 Dez 2026

Marco: "pode seguir com a recomendação revista" (passo 1: corrigir a ancoragem da fusão; passo 2, antes da bancada: A
pelo homing nos switches; passo 3: B como ajuste fino). Branch `fix/fusao-ancora-parada`.

## Resumo

- **15 de 15 missões nominais com o rumo pela IMU**, em três sessões de 5 (stack reiniciado a cada 5).
- O desvio de rumo por sessão, que no RELATORIO65 ia de −0,1° a −0,55° e decidia se a missão falhava (5/5 a 1/10), ficou
  **abaixo de 0,17° em todas as sessões** (média no destrava de −0,17° a +0,05°).
- No robô real nada muda: a base está parada ao ligar e a ancoragem acontece logo.

## A correção

Antes, a referência da IMU era tomada na primeira leitura disponível, com a base ainda assentando depois do spawn ou de um
teleporte, e o descompasso entre a IMU e a odometria virava um desvio fixo que nunca mais era refeito. Agora:

- a pose fundida segue a odometria até a base ficar **parada pela janela** (`~parada_janela_s`, 0,5 s: menos de 1 mm e
  0,1° em relação a agora);
- só então a IMU vira referência (`fusão ancorada com a base parada` no registro);
- o mesmo depois de um salto da odometria (teleporte do reset), respeitando a espera de `~fus_reancora_s`.

Não há reancoragem periódica na odometria: no robô real o rumo dela é o errado (9× nos giros, 01 Dez).

Fora do ROS, com o robô assentando 0,5° nos primeiros 0,4 s e a IMU atrasada 20 ms e com ruído de 0,3°: desvio de +0,11°
depois de ancorar; num giro real de 60° com a odometria marcando 9 vezes isso, a fusão deu 60,2°.

## Bateria `ancora_parada` (IMU no chassi, rumo pela IMU, filtro complementar, janelas abertas)

| sessão | execuções | OK | rumo médio no destrava | rumo máx. | posição máx. |
|---|---|---|---|---|---|
| 1 | 5 | 5 | −0,03° a −0,17° | 1,3–1,9° | 9–11 mm |
| 2 | 5 | 5 | −0,04° a −0,11° | 1,4–1,8° | 8–10 mm |
| 3 | 5 | 5 | −0,02° a +0,05° | 1,6–1,7° | 8–12 mm |

Comparação com o RELATORIO65 (mesmo código, sem esta correção): `fusao_cf3` 5/5 (−0,1°), `fusao_cf2` 5/10 (−0,33°),
`stack_imu10` 1/10 (−0,55°).

## O que continua em aberto

Esta correção resolve o desvio da **fusão** em relação à odometria. Não resolve o desalinhamento entre o referencial da
base e o da T265 no **robô real** (RELATORIO65), que nasce grande porque a T265 começa no punho. Para isso continua o
passo 2: ancorar a base no referencial da T265 com o braço numa postura de juntas conhecidas pelos switches (homing
terminando com as cinco juntas nos fins de curso), junto com o homing do J5 pelo curso real.

## Arquivos

`ancora_parada/` — `progresso.txt` e, por execução, `run.log`, `reset.log` e `sonda_2hz.csv`.
