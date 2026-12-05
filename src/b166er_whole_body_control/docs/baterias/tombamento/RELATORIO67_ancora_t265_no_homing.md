# RELATORIO67 — a T265 ancorada no referencial da base pelo homing — 05 Dez 2026

Marco: "pode começar o passo 2" (recomendação revista do RELATORIO65: ancorar a base no referencial da T265 com as juntas
conhecidas pelos switches, junto com o homing do J5 pelo curso real). Branch `feat/ancora-t265-homing`.

## Resumo

- **9 de 10 missões nominais na configuração do robô real**: T265 nascendo na própria pose (como a real, no punho), IMU
  no chassi, rumo da base pela IMU. A única falha foi a subida na libera (o arame passa por cima do degrau), antiga e
  rara, sem relação com a âncora.
- **Âncora precisa:** rumo entre −0,15° e +0,11° e posição a ~1–3 mm da verdade em todas as execuções.
- Os ensaios mostram a necessidade e a precisão exigida: **sem âncora** a missão perde a tag na aproximação; **com a
  âncora imprecisa** (1,6°, 2,7 cm) falha no destrava; **com a âncora precisa**, abre a chave.

## O que mudou

| peça | mudança |
|---|---|
| `arm_switches.yaml` | J5: switch de origem na borda **anti-horária, −135° provisório** (curso medido em 25 Nov ≈ −135…+540° das marcas; origem escolhida pelo Marco), `home_side` J5 = −1; limite da IK do J5 −133,5° (`kinematics.py`); o lado positivo fica em +180° como limite de software. Novo `ancora_junta`/`ancora_lado` (J4 ao switch de cima), `park_por_tempo`, `ancora_v_deg` (2 °/s), `ancora_afasta_s` (1,5 s) |
| `arm_joint_servo` | **passo da âncora** no fim do homing: chega (J4 ao switch de cima, as outras encostadas nas suas) → afasta 1,5 s → **reencosta a 2 °/s** → com as cinco acionadas publica `/b166er/arm_anchor` (ângulos dos switches) → J4 volta a 0° **por tempo**. Estacionar depois de qualquer switch passou a ser por tempo a partir dele, não pela estimativa (desalinhada antes da âncora). Falha no passo falha o homing (`ANCORA` no resultado) |
| `state_estimator` | guarda a T265 crua e usa a **alinhada** (`_C`: rumo + translação) na IK e no `ee_pose`; a cada âncora, `_C = base · montagem · FK(q_switches) · T265_crua⁻¹`, só rumo e translação; identidade até a primeira âncora |
| `gazebo_sensor_sim` | `t265_origem_propria:=true`: a T265 simulada nasce na primeira pose da câmera (posição + rumo), como a real. Padrão `false` |

Todos os consumidores da pose da T265 (localização da tag, servo, missão, controlador, sequenciador) leem o
`robot_state.ee_pose`, então o alinhamento mora inteiro no estimador.

## Ensaios

| ensaio | o que aconteceu | aprendizado |
|---|---|---|
| `ancora_smoke` | homing novo inteiro, **sem choque**; a âncora não saiu: J2 e J3 tinham relaxado e saído dos switches (lido `[1,0,0,1,−1]`); missão perdeu a tag na aproximação | sem âncora, a T265 realista derruba a missão (controle negativo) |
| `ancora_smoke2` | passo encostando todas: âncora saiu com **1,6° e 2,7 cm** de erro; missão foi até o destrava e falhou | chegando a 5–10 °/s as juntas passam do ponto; com o J4 em cima a ferramenta fica quase vertical e J1 e J5 viram rumo da T265 |
| `ancora_smoke3` | reencosto lento: âncora com **−0,02° e ~1 mm**; **MISSION_OK** | precisão necessária alcançada |

## Validação `ancora_t265` (10 nominais, 2 sessões, janelas abertas)

| | |
|---|---|
| missões | **9/10 OK** (falha: subida na libera, execução 10) |
| rumo da âncora | −0,15° a +0,11° (verdade 0°) |
| posição da âncora | ~1–3 mm da verdade (uma leitura com 14 mm em z) |

Os alinhamentos de cada homing estão em `ancora_t265/alinhamentos.txt`.

## O que fica para a bancada

1. **Medir a borda anti-horária do J5 com o giroscópio da T265** e trocar o −135° provisório: a âncora usa esse ângulo, e
   com o J4 em cima o erro dele vira erro de rumo direto.
2. Conferir no robô que, com J2 atrás, J3 dobrado, J4 em cima, J5 e J1 nos switches, nada bate (na simulação não bateu).
3. Conferir que o reencosto lento acontece de verdade no firmware real (2 °/s está acima da zona morta de 1,5 °/s).
4. As velocidades reais de estacionamento por tempo dependem do PWM de cada junta: conferir que o J4 volta a ~0°.

## Arquivos

`ancora_smoke/`, `ancora_smoke2/`, `ancora_smoke3/`, `ancora_t265/` — `progresso.txt` e, por execução, `run.log`,
`reset.log` e `sonda_2hz.csv`; `ancora_t265/alinhamentos.txt`.
