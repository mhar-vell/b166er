#!/usr/bin/env bash
#
# bateria_tombamento.sh — chave emperrada × montagem da IMU (2026-12-01).
#
# Pergunta: com a chave dura ou travada, a missão tomba o robô? E a IMU
# no chassi detecta o tombamento como a IMU no L1?
#
# Para cada montagem da IMU (l1, chassi) o stack sobe de novo, porque o
# robot_description muda. Para cada condição da chave a fixture é
# re-spawnada com os argumentos de chave_seccionadora_lf.urdf.xacro.
# Cada execução grava a missão (run.log) e a sonda (sonda.csv).
#
# Uso: [EXTRA_STACK_ARGS="base_yaw_source:=imu"] bateria_tombamento.sh dir_de_saida [n_repeticoes] [montagens] [condicoes]
#   montagens: "l1 chassi" (padrão)   condicoes: "nominal dura muito_dura travada lingueta"

set -uo pipefail

OUT="${1:?dir de saída}"
N="${2:-3}"
MONTAGENS="${3:-l1 chassi}"
CONDICOES="${4:-nominal dura muito_dura travada lingueta}"
AQUI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$AQUI/../../../../.." && pwd)"
SCR="$WS/src/b166er_whole_body_control/scripts"
mkdir -p "$OUT"
PROG="$OUT/progresso.txt"

set +u
source "${CONDA_SH:-$HOME/miniforge3/etc/profile.d/conda.sh}"
conda activate ros_env
source "$WS/devel/setup.bash"
set -u

args_chave() {
    case "$1" in
        nominal)    echo "chave_atrito:=1.5" ;;
        dura)       echo "chave_atrito:=10" ;;
        muito_dura) echo "chave_atrito:=40" ;;
        travada)    echo "chave_travada:=true" ;;
        lingueta)   echo "lingueta_travada:=true" ;;
        *) echo "condição desconhecida: $1" >&2; return 1 ;;
    esac
}

respawn_chave() {
    # Chave nominal já no mundo (o sim_stack.sh start a coloca): não apaga e
    # recoloca. Apagar e recolocar logo depois de o stack subir derrubou o
    # gzserver algumas vezes (04 Dez: spawn OK aos 64 s de simulação e o
    # Gazebo morto em seguida — a bateria inteira pulada).
    if [ "$1" = nominal ] && timeout 30 rosservice call /gazebo/get_world_properties 2>/dev/null \
            | grep -q chave_seccionadora_fixture; then
        return 0
    fi
    rosservice call /gazebo/delete_model "model_name: 'chave_seccionadora_fixture'" >/dev/null 2>&1
    sleep 2
    # shellcheck disable=SC2046
    timeout 60 roslaunch b166er_robot spawn_chave_fixture.launch $(args_chave "$1") \
        > "$OUT/spawn_$1.log" 2>&1
    sleep 3
    # Com tempo limite: em 2026-12-02 o gzserver morreu depois do spawn e
    # este echo esperou uma hora por uma mensagem que nunca viria.
    for tentativa in 1 2; do
        for _ in 1 2 3; do
            timeout 30 rosservice call /gazebo/get_world_properties 2>/dev/null \
                | grep -q chave_seccionadora_fixture && return 0
            sleep 5
        done
        # Logo depois de o stack subir, a chave já spawnou com sucesso e
        # mesmo assim sumiu do mundo (2× com gui:=true): spawna de novo.
        [ "$tentativa" = 1 ] && timeout 60 roslaunch b166er_robot spawn_chave_fixture.launch \
            $(args_chave "$1") >> "$OUT/spawn_$1.log" 2>&1 && sleep 3
    done
    return 1
}

# Gazebo vivo? (segfault do gzserver não derruba o roslaunch do stack)
gazebo_vivo() {
    timeout 10 rosservice call /gazebo/get_world_properties >/dev/null 2>&1
}

sobe_stack() {
    "$SCR/sim_stack.sh" restart mode:=gazebo gui:=true rviz:=true \
        braco:=malha_aberta garra_dx:=0.0 imu_mount:="$1" ${EXTRA_STACK_ARGS:-} \
        >> "$OUT/stack_$1.log" 2>&1
    "$SCR/sim_stack.sh" preflight >> "$OUT/stack_$1.log" 2>&1
}

echo "bateria inicio $(date +%T) montagens=[$MONTAGENS] condicoes=[$CONDICOES] n=$N" | tee -a "$PROG"
for m in $MONTAGENS; do
    if ! sobe_stack "$m"; then
        echo "$m: PREFLIGHT REPROVADO — pulando a montagem" | tee -a "$PROG"
        continue
    fi
    for c in $CONDICOES; do
        if ! gazebo_vivo; then
            echo "$m/$c: Gazebo fora do ar — reiniciando o stack $(date +%T)" | tee -a "$PROG"
            sobe_stack "$m" || { echo "$m/$c: stack não subiu — interrompida" | tee -a "$PROG"; exit 1; }
        fi
        if ! respawn_chave "$c"; then
            echo "$m/$c: FIXTURE NÃO SPAWNOU — pulando" | tee -a "$PROG"
            continue
        fi
        for i in $(seq 1 "$N"); do
            # STACK NOVO A CADA ~RUNS_POR_STACK execuções (2026-12-04): a
            # bateria fusao_cf2 deu 5 OK e depois 5 abortadas seguidas, todas
            # depois de ~2500 s de simulação no mesmo stack (RELATORIO64);
            # nenhuma bateria anterior tinha passado de 5 por stack.
            if [ "$i" -gt 1 ] && [ $(( (i - 1) % ${RUNS_POR_STACK:-5} )) -eq 0 ]; then
                echo "$m/$c: reiniciando o stack depois de $((i - 1)) execuções $(date +%T)" | tee -a "$PROG"
                sobe_stack "$m" && respawn_chave "$c" || { echo "$m/$c: stack não subiu — interrompida" | tee -a "$PROG"; exit 1; }
            fi
            D="$OUT/$m/$c/run$i"; mkdir -p "$D"
            echo "$m/$c/run$i inicio $(date +%T)" | tee -a "$PROG"
            if ! python3 "$SCR/reset_sim.py" > "$D/reset.log" 2>&1; then
                # Robô tombado com o braço preso na chave: o reset não
                # resolve. Stack novo + chave nova e uma segunda tentativa.
                echo "$m/$c/run$i: reset falhou — reiniciando o stack $(date +%T)" | tee -a "$PROG"
                if ! sobe_stack "$m" || ! respawn_chave "$c" || \
                        ! python3 "$SCR/reset_sim.py" >> "$D/reset.log" 2>&1; then
                    echo "$m/$c/run$i: RESET FALHOU 2x — interrompida" | tee -a "$PROG"
                    exit 1
                fi
            fi
            sleep 4
            python3 "$AQUI/sonda_tombamento.py" "$D/sonda.csv" > "$D/sonda.log" 2>&1 &
            sonda=$!
            # garra_dx igual ao do stack: a missão confere e recusa se não bater.
            roslaunch b166er_whole_body_control chave_mission.launch garra_dx:=0.0 \
                > "$D/run.log" 2>&1 &
            pid=$!
            for _ in $(seq 1 330); do          # até 11 min
                grep -qE "resultado: MISSION" "$D/run.log" 2>/dev/null && break
                sleep 2
            done
            sleep 3
            pkill -9 -f chave_mission.py 2>/dev/null
            rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}' >/dev/null 2>&1
            wait $pid 2>/dev/null
            kill -INT $sonda 2>/dev/null; wait $sonda 2>/dev/null
            r=$(grep -oE "MISSION_(OK|ABORTED)" "$D/run.log" | tail -1)
            echo "$m/$c/run$i: ${r:-SEM_RESULTADO} $(date +%T)" | tee -a "$PROG"
        done
    done
done
"$SCR/sim_stack.sh" stop > /dev/null 2>&1
echo "bateria fim $(date +%T)" | tee -a "$PROG"
