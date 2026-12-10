#!/usr/bin/env python3
"""
Graficas de una ejecucion del banco de pruebas.

  python3 src/kinematics_controller/tools/plot_benchmark.py benchmark_results/<ejecucion> [--all]

Genera en <ejecucion>/plots/:
  resumen.png                 tiempo, error final y errores de seguimiento por objetivo (media +- desviacion)
  prueba_<objetivo>_r<n>.png  ruta, errores, beta y reparto del movimiento de cada prueba
                              (por defecto solo la repeticion 1; --all para todas)
"""
import argparse
import glob
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
import yaml  # noqa: E402

PHASE_COLORS = {1: ('#cfe3f5', 'recoger'), 2: ('#fde4c8', 'traslado'), 3: ('#d6efd4', 'aproximacion'),
                4: ('#eeeeee', 'final')}
GROUPS = {'base (ruedas + torreta)': [0, 1, 2], 'columna': [3], 'brazo UR10': [4, 5, 6, 7, 8, 9]}


def shade_phases(ax, d):
    t = d['t'].to_numpy() - d['t'].to_numpy()[0]
    ph = d['phase'].to_numpy()
    start = 0
    for i in range(1, len(ph) + 1):
        if i == len(ph) or ph[i] != ph[start]:
            c = PHASE_COLORS.get(int(ph[start]))
            if c:
                ax.axvspan(t[start], t[min(i, len(t) - 1)], color=c[0], lw=0)
            start = i


def plot_trial(path, meta, goal_pose, out_png):
    d = pd.read_csv(path)
    if d.empty:
        return
    d = d[d['state'].isin([4, 5])]
    if d.empty:
        return
    t = d['t'].to_numpy() - d['t'].to_numpy()[0]
    prm = meta['controller_params']
    lim = np.r_[prm['max_wheel_speed'], prm['max_wheel_speed'], prm['max_phi_speed'],
                prm['max_column_speed'], [prm['max_joint_speed']] * 6]
    fig, ax = plt.subplots(2, 2, figsize=(13, 9))
    name = os.path.basename(path).replace('_debug.csv', '')
    fig.suptitle(f'{meta["label"]} ({meta["mode"]}, commit {meta["git"]["commit"]}): {name}')

    a = ax[0, 0]
    a.plot(d['refb_x'].to_numpy(), d['refb_y'].to_numpy(), '--', color='0.5', label='torreta: referencia (ruta Nav2 suavizada)')
    a.plot(d['x_P'].to_numpy(), d['y_P'].to_numpy(), color='tab:blue', label='torreta: real')
    a.plot(d['ref_x'].to_numpy(), d['ref_y'].to_numpy(), ':', color='tab:red', label='efector: referencia')
    a.plot(d['ee_x'].to_numpy(), d['ee_y'].to_numpy(), color='tab:red', alpha=0.6, label='efector: real')
    a.plot(goal_pose[0], goal_pose[1], 'k*', ms=14, label='objetivo')
    a.set_aspect('equal', adjustable='datalim')
    a.set_xlabel('x mapa [m]')
    a.set_ylabel('y mapa [m]')
    a.set_title('Recorrido en planta')
    a.legend(fontsize=8)
    a.grid(alpha=0.3)

    a = ax[0, 1]
    shade_phases(a, d)
    a.plot(t, 1000 * np.linalg.norm(d[['ep_x', 'ep_y', 'ep_z']].to_numpy(), axis=1), color='tab:red',
           label='efector vs referencia [mm]')
    a.plot(t, 1000 * np.linalg.norm(d[['eb_x', 'eb_y']].to_numpy(), axis=1), color='tab:blue',
           label='torreta vs ruta [mm]')
    a.plot(t, 1000 * d['e_fin'].to_numpy(), color='k', alpha=0.4, label='efector vs objetivo final [mm]')
    a.set_yscale('symlog', linthresh=10)
    a.set_xlabel('t [s]')
    a.set_title('Errores (fondo de color = fase)')
    a.legend(fontsize=8)
    a.grid(alpha=0.3)

    a = ax[1, 0]
    shade_phases(a, d)
    a.plot(t, d['beta'].to_numpy(), color='tab:purple', label='beta (1 = trabaja la base)')
    a.plot(t, d['scale'].to_numpy(), color='tab:gray', label='escala de tiempo de la referencia')
    a.set_ylim(-0.05, 1.1)
    a.set_xlabel('t [s]')
    a.set_title('beta y escalado de tiempo')
    a.legend(fontsize=8)
    a.grid(alpha=0.3)

    a = ax[1, 1]
    shade_phases(a, d)
    un = np.abs(d[[f'u{i}' for i in range(10)]].to_numpy()) / lim
    for (g, idx), c in zip(GROUPS.items(), ('tab:blue', 'tab:orange', 'tab:red')):
        a.plot(t, un[:, idx].sum(axis=1), color=c, label=g)
    a.set_xlabel('t [s]')
    a.set_title('Esfuerzo de cada grupo (suma de |u| / limite)')
    a.legend(fontsize=8)
    a.grid(alpha=0.3)

    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c, _ in PHASE_COLORS.values()]
    fig.legend(handles, [n for _, n in PHASE_COLORS.values()], loc='lower center', ncol=4, fontsize=9)
    fig.tight_layout(rect=(0, 0.03, 1, 0.96))
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


def plot_summary(run, meta, out_png):
    g = pd.read_csv(os.path.join(run, 'summary_by_goal.csv'))
    panels = [('t_total_s', 'Tiempo total [s]'), ('err_pos_mm', 'Error final de posicion [mm]'),
              ('ee_track_max_mm', 'Seguimiento efector: maximo [mm]'),
              ('base_track_max_mm', 'Seguimiento torreta: maximo [mm]')]
    fig, ax = plt.subplots(2, 2, figsize=(13, 8))
    fig.suptitle(f'{meta["label"]} ({meta["mode"]}, suite {meta["suite"]}, commit {meta["git"]["commit"]})')
    x = np.arange(len(g))
    for a, (k, title) in zip(ax.flat, panels):
        a.bar(x, g[f'{k}_mean'].to_numpy(), yerr=g[f'{k}_std'].fillna(0).to_numpy(), capsize=3, color='tab:blue')
        a.set_xticks(x)
        a.set_xticklabels(g['goal'], rotation=35, ha='right', fontsize=8)
        a.set_title(title)
        a.grid(axis='y', alpha=0.3)
    for i, s in enumerate(g['success_pct']):
        if s < 100:
            ax[0, 0].annotate(f'{s:.0f}% exito', (i, 0), ha='center', va='bottom', color='red', fontsize=8)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run', help='carpeta de una ejecucion (benchmark_results/<fecha>_<etiqueta>)')
    ap.add_argument('--all', action='store_true', help='graficar todas las repeticiones')
    a = ap.parse_args()
    with open(os.path.join(a.run, 'meta.yaml')) as f:
        meta = yaml.safe_load(f)
    with open(meta['suite_file']) as f:
        goals = {g['name']: g['pose'] for g in yaml.safe_load(f)['goals']}
    out = os.path.join(a.run, 'plots')
    os.makedirs(out, exist_ok=True)
    if os.path.isfile(os.path.join(a.run, 'summary_by_goal.csv')):
        plot_summary(a.run, meta, os.path.join(out, 'resumen.png'))
    pattern = '*_debug.csv' if a.all else '*_r1_debug.csv'
    for p in sorted(glob.glob(os.path.join(a.run, 'trials', pattern))):
        name = os.path.basename(p).replace('_debug.csv', '')
        goal = name.rsplit('_r', 1)[0]
        plot_trial(p, meta, goals.get(goal, [np.nan] * 6), os.path.join(out, f'prueba_{name}.png'))
    print(f'Graficas en {out}')


if __name__ == '__main__':
    main()
