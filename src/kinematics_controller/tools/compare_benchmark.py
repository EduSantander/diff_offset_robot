#!/usr/bin/env python3
"""
Compara dos o mas ejecuciones del banco de pruebas (por ejemplo, baseline frente a una mejora).

  python3 src/kinematics_controller/tools/compare_benchmark.py benchmark_results/<A> benchmark_results/<B> ...

Imprime una tabla por metrica (filas = objetivos, columnas = ejecuciones, mas una fila "media")
y la guarda, junto con una grafica de barras, en benchmark_results/comparaciones/.
Solo tiene sentido comparar ejecuciones de la MISMA suite (se avisa si no lo son).
"""
import argparse
import datetime
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
import yaml  # noqa: E402

METRICS = [('success_pct', 'Exito [%]'), ('t_total_s_mean', 'Tiempo total [s]'),
           ('err_pos_mm_mean', 'Error final posicion [mm]'), ('err_ori_deg_mean', 'Error final orientacion [deg]'),
           ('ee_track_max_mm_mean', 'Seguimiento efector max [mm]'),
           ('base_track_max_mm_mean', 'Seguimiento torreta max [mm]'),
           ('share_base_pct_mean', 'Movimiento hecho por la base [%]'),
           ('sat_pct_mean', 'Tiempo en saturacion [%]')]
PLOT = ['t_total_s_mean', 'err_pos_mm_mean', 'ee_track_max_mm_mean', 'base_track_max_mm_mean']


def md_table(tab):
    """Tabla markdown sin dependencias extra (pandas.to_markdown necesita tabulate)."""
    cell = lambda v: '' if pd.isna(v) else f'{v:.1f}'  # noqa: E731
    rows = ['| objetivo | ' + ' | '.join(tab.columns) + ' |', '|---' * (len(tab.columns) + 1) + '|']
    rows += [f'| {i} | ' + ' | '.join(cell(v) for v in r) + ' |' for i, r in tab.iterrows()]
    return '\n'.join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+', help='carpetas de ejecuciones')
    ap.add_argument('--out', default=None, help='carpeta de salida (por defecto <padre>/comparaciones)')
    a = ap.parse_args()
    runs = []
    for r in a.runs:
        with open(os.path.join(r, 'meta.yaml')) as f:
            meta = yaml.safe_load(f)
        g = pd.read_csv(os.path.join(r, 'summary_by_goal.csv')).set_index('goal')
        dirty = ' *' if meta['git']['uncommitted_changes'] else ''
        runs.append((f'{meta["label"]} ({meta["mode"]}, {meta["git"]["commit"]}{dirty})', meta, g))
    suites = {m['suite'] for _, m, _ in runs}
    lines = [f'# Comparacion del banco de pruebas ({datetime.datetime.now():%Y-%m-%d %H:%M})', '']
    if len(suites) > 1:
        lines += [f'> AVISO: suites distintas {sorted(suites)}: los objetivos no son los mismos.', '']
    lines += ['Ejecuciones:', ''] + [f'- **{n}**: {os.path.abspath(p)}' for (n, _, _), p in zip(runs, a.runs)]
    lines += ['', '`*` = habia cambios sin commitear.', '']
    goals = list(dict.fromkeys(g for _, _, df in runs for g in df.index))
    for key, title in METRICS:
        tab = pd.DataFrame({n: df[key].reindex(goals) if key in df else np.nan for n, _, df in runs}, index=goals)
        tab.loc['**media**'] = tab.mean(numeric_only=True)
        lines += [f'## {title}', '', md_table(tab), '']
    text = '\n'.join(lines)
    print(text)

    out = a.out or os.path.join(os.path.dirname(os.path.abspath(a.runs[0])), 'comparaciones')
    os.makedirs(out, exist_ok=True)
    stem = f'{datetime.datetime.now():%Y-%m-%d_%H%M}_' + '_vs_'.join(m['label'] for _, m, _ in runs)
    with open(os.path.join(out, stem + '.md'), 'w') as f:
        f.write(text + '\n')

    fig, ax = plt.subplots(2, 2, figsize=(14, 8))
    x = np.arange(len(goals))
    w = 0.8 / len(runs)
    titles = dict(METRICS)
    for axi, key in zip(ax.flat, PLOT):
        for i, (n, _, df) in enumerate(runs):
            axi.bar(x + (i - (len(runs) - 1) / 2) * w, df[key].reindex(goals).to_numpy(), w, label=n)
        axi.set_xticks(x)
        axi.set_xticklabels(goals, rotation=35, ha='right', fontsize=8)
        axi.set_title(titles[key])
        axi.grid(axis='y', alpha=0.3)
    ax[0, 0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out, stem + '.png'), dpi=110)
    print(f'\nGuardado en {os.path.join(out, stem)}.md / .png')


if __name__ == '__main__':
    main()
