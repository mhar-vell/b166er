# RELATORIO65 — o referencial da base e o da T265 não estão alinhados — 05 Dez 2026

Marco: "pode investigar a degradação do stack"; depois, sobre o achado: "essa situação deve ser registrada e guardada para
corroborar o artigo e a tese". Branch `docs/relatorio65-alinhamento`.

## Resumo

- A "degradação do stack" do RELATORIO64 **não existe**. O que existe é um **desvio fixo de rumo** entre a pose fundida
  da base (rumo pela IMU) e a verdade, tomado quando a fusão se ancora no início da sessão e **nunca corrigido**. Ele varia
  de sessão para sessão (−0,1° a −0,55°), e a taxa de falha da missão acompanha o desvio.
- O desvio importa porque o `state_estimator` **supõe que a pose da base e a pose da T265 estão no mesmo referencial**
  (`T_ArmBase_t265 = (T_world_base · T_BASELINK_ARM)⁻¹ · T_world_t265`). Na simulação isso vale por construção com a
  odometria, porque os dois tópicos saem da verdade do Gazebo. Com a fusão, a base fica girada em relação à T265 e a
  estimativa das juntas sai torta.
- **Implicação maior, para o robô real e independente da IMU:** no robô, a odometria do Pioneer nasce na base e a T265
  nasce no próprio punho, a ~0,7 m, com o rumo da postura do braço no momento em que liga. Os referenciais nascem
  desalinhados por dezenas de centímetros e possivelmente dezenas de graus, e **nada no código os alinha hoje**. A
  simulação escondia essa lacuna.

## Como chegamos aqui

| passo | resultado | conclusão |
|---|---|---|
| `fusao_cf2` (RELATORIO64): 10 nominais num stack, rumo pela IMU | 5 OK, depois 5 falhas a partir de ~2500 s de simulação | hipótese: o stack degrada com o tempo |
| chave simulada: 40 resets e 40 ciclos de abrir e fechar sem o robô | lingueta e lâmina sempre em 0 | a chave não degrada |
| âncora da base (recurso só da simulação) | corrige 29 a 89 vezes por execução, boas e ruins | não é a âncora |
| fator de tempo real | ~470 s de simulação por ~480 s de relógio, igual nas duas metades | não é lentidão |
| viés do giroscópio estimado ao longo da sessão | oscila entre −1,2 e +1,0 °/s, sem tendência | não é o viés |
| **controle `stack_odom10`**: 10 nominais num stack, rumo pela **odometria** | **10/10**, inclusive 3 depois de 2500 s | **não é o stack**: só o modo IMU falha |
| **repetição `stack_imu10`**: 10 nominais num stack, rumo pela **IMU** | **1/10**, falhando desde a 1ª | não é o tempo: é algo da sessão |

## O desvio por sessão

Erro de rumo médio no destrava (estimado − real) e erro de posição da base no destrava:

| sessão | erro de rumo | erro de posição | resultado |
|---|---|---|---|
| `fusao_cf3` | −0,02° a −0,14° | 3–4 mm | **5/5** |
| `fusao_cf2` | −0,33° (constante) | 5–9 mm, crescendo de uma execução para a outra (início 0,1 → 5,7 mm) | 5 OK, depois 5 falhas |
| `stack_imu10` | −0,55° (constante) | 8–13 mm | **1/10** |

Dentro de cada sessão o desvio de rumo é praticamente constante (±0,03°). A pose fundida só se reancora em saltos da
odometria acima de 0,3 m ou 30°; como o robô volta à partida navegando antes de cada reset, o teleporte é pequeno, e em
toda a sessão `fusao_cf2` o reancoramento aconteceu uma vez. O erro de posição, então, também se acumula entre as
execuções. Com a ferramenta a ~0,7 m da base, meio grau de rumo vira alguns milímetros na ponta estimada, o suficiente
para o destrava (tolerância 20 mm) não fechar. Na falha, o destrava termina a 26–31 mm do alvo.

## Consequências de não alinhar

1. **Simulação:** o modo IMU fica dependente da sessão (5/5 a 1/10), e as baterias com a IMU não servem para avaliar
   outras mudanças.
2. **Robô real:** desalinhamento de partida grande (a T265 nasce no punho), com ou sem a IMU. A estimativa das juntas pela
   T265 — a única medida das juntas do braço sem encoder — sai errada desde o início.
3. **Deriva:** mesmo alinhados no início, a T265 (odometria visual) e a base derivam de modos diferentes; o desalinhamento
   cresce durante a missão.

## Opções

| | como funciona | prós | contras |
|---|---|---|---|
| **A. Ancorar em postura conhecida** | com as juntas conhecidas (fim do homing, braço recolhido), a pose da T265 determina a pose da base no referencial dela | exata, barata, usa o que existe, vale no real, corrige a cada missão | só nesses instantes; depende do homing (J5 pendente) |
| **B. Referência comum na parede** | a T265 vê a tag e o laser vê a parede: o mesmo objeto nos dois referenciais | corrige perto da tarefa; acompanha a deriva | só com tag e parede à vista; tag com viés de 5–8 cm na profundidade |
| **C. Estimar o alinhamento continuamente** | a transformação entre os referenciais como incógnita ajustada aos poucos | corrige sempre | complexo; sem encoders pode ficar mal condicionado |
| **D. Não depender do alinhamento** | ponta em relação à parede direto pela câmera, sem passar pela base | elimina o problema | refazer boa parte da missão |

**Recomendação: A como base e B como complemento.** A resolve o desalinhamento de partida (o grande, no robô real) a
cada início de missão; B corrige a deriva perto da chave, onde os milímetros importam. Decisão do Marco.

## Para o artigo e a tese

Este é um resultado de método, não só um defeito: **a simulação construída como ensaio da bancada escondia uma hipótese
implícita do estimador** (base e câmera no mesmo referencial), porque ali os dois sensores derivam da mesma verdade. Só
quando um sensor passou a ter erro próprio (o rumo pela IMU) a hipótese apareceu, como falha intermitente, sessão a
sessão. Vale como argumento sobre os limites da simulação ideal e sobre por que testar com sensores imperfeitos antes da
bancada. Também registra que manipuladores móveis sem encoders, que estimam as juntas pela pose do efetuador, dependem do
alinhamento entre o referencial da base e o do sensor do efetuador.

## Também nesta PR

`bateria_tombamento.sh` não apaga e recoloca a chave nominal quando ela já está no mundo: fazer isso logo depois de o stack
subir derrubou o gzserver (04 Dez) e fez a bateria pular a condição inteira.

## Arquivos

`stack_odom10/` e `stack_imu10/` — `progresso.txt` e, por execução, `run.log`, `reset.log` e `sonda_2hz.csv`. As sessões
`fusao_cf2` e `fusao_cf3` estão no RELATORIO64.
