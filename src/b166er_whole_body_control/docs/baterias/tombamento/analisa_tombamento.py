#!/usr/bin/env python3
"""Resume a bateria de tombamento: uma linha por execução.

Colunas:
  resultado     MISSION_OK / MISSION_ABORTED / sem resultado
  tilt_gz_max   inclinação real máxima do chassi (graus)
  fase_max      estado/fase da missão no instante dessa inclinação
  tilt_imu_max  inclinação máxima pela IMU (graus)
  err_imu_max   maior |tilt_imu − tilt_gz| (graus): a IMU acompanha o chassi?
  warn_t, crit_t  instante do 1º alerta e do 1º crítico (s desde o início)
  lamina_max    abertura máxima da lâmina (graus)
  lingueta_max  curso máximo da lingueta (mm)
  j4_max        maior |esforço| do J4 (N·m), o punho que cede
  patina        menor razão vx_real/vx_cmd com a base mandada (|vx_cmd| > 0,03)

Uso: analisa_tombamento.py dir_da_bateria
"""

import csv
import glob
import math
import os
import re
import sys


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float('nan')


def resumo(run):
    log = os.path.join(run, 'run.log')
    res = 'sem_resultado'
    if os.path.exists(log):
        m = re.findall(r'MISSION_(OK|ABORTED)', open(log, errors='replace').read())
        if m:
            res = m[-1]
    caminho = os.path.join(run, 'sonda.csv')
    if not os.path.exists(caminho):
        return [res] + ['-'] * 9
    linhas = list(csv.DictReader(open(caminho)))
    if not linhas:
        return [res] + ['-'] * 9
    t0 = f(linhas[0]['t'])
    gz = [(f(r['tilt_gz']), r) for r in linhas if not math.isnan(f(r['tilt_gz']))]
    gmax, rmax = max(gz, key=lambda x: x[0]) if gz else (float('nan'), {})
    imu = [f(r['tilt_imu']) for r in linhas if not math.isnan(f(r['tilt_imu']))]
    err = [abs(f(r['tilt_imu']) - f(r['tilt_gz'])) for r in linhas
           if not math.isnan(f(r['tilt_imu'])) and not math.isnan(f(r['tilt_gz']))]

    def primeiro(campo):
        for r in linhas:
            if r[campo] == '1':
                return '%.0f' % (f(r['t']) - t0)
        return '-'
    lam = [f(r['lamina']) for r in linhas if not math.isnan(f(r['lamina']))]
    lin = [f(r['lingueta']) for r in linhas if not math.isnan(f(r['lingueta']))]
    j4 = [abs(f(r['j4_esf'])) for r in linhas if not math.isnan(f(r['j4_esf']))]
    pat = [f(r['vx_real']) / f(r['vx_cmd']) for r in linhas
           if abs(f(r['vx_cmd'])) > 0.03 and not math.isnan(f(r['vx_real']))]
    g = math.degrees
    return [res,
            '%.1f' % g(gmax), (rmax.get('estado') or '-')[:22],
            '%.1f' % g(max(imu)) if imu else '-',
            '%.1f' % g(max(err)) if err else '-',
            primeiro('warn'), primeiro('crit'),
            '%.1f' % g(max(lam)) if lam else '-',
            '%.1f' % (1000 * max(lin)) if lin else '-',
            '%.2f' % max(j4) if j4 else '-',
            '%.2f' % min(pat) if pat else '-'][:11]


def main():
    base = sys.argv[1]
    cab = ['montagem', 'condicao', 'run', 'resultado', 'tilt_gz_max', 'fase_max',
           'tilt_imu_max', 'err_imu_max', 'warn_t', 'crit_t', 'lamina_max',
           'lingueta_max', 'j4_max', 'patina']
    print('\t'.join(cab))
    for run in sorted(glob.glob(os.path.join(base, '*', '*', 'run*'))):
        c = os.path.basename(os.path.dirname(run))
        m = os.path.basename(os.path.dirname(os.path.dirname(run)))
        print('\t'.join([m, c, os.path.basename(run)] + resumo(run)))


if __name__ == '__main__':
    main()
