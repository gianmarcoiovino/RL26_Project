#!/usr/bin/env python3
"""plot_step_response (Step 4a.6.2): risposta al gradino dai CSV di pd_step_test, per le slide.

Una colonna per giunto (A1..A7). Riga sopra: posizione normalizzata y = (q - q_0) / gradino con
la banda di assestamento +-2 %; riga sotto: coppia comandata dal PD [Nm] (con un margine di fase
basso la posizione resta pulita ma la coppia oscilla). Una curva per label: l'ultimo run di ogni
label, al massimo 3 (i 3 colori sono validati per il daltonismo come serie confrontate a coppie).
La tabella dei numeri e' logs/step4a6_tuning.csv.

Non usa ROS: basta python3 con matplotlib (anche sull'host).
  python3 scripts/plot_step_response.py                                # ultime 3 label
  python3 scripts/plot_step_response.py --labels provvisori finali --tmax 0.4
"""
import argparse
import csv
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')  # niente display nel container
import matplotlib.pyplot as plt  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SERIES = ['#257de0', '#f47230', '#00b894']          # slot 1-3 della palette di riferimento
INK, INK2, GRID, AXIS = '#191919', '#666666', '#e7e7e7', '#c2c2c2'
JOINTS = [f'joint_a{i}' for i in range(1, 8)]


def load(path, phase):
    """{label: {run: {joint: (t, y, t_tau, tau)}}} per la fase scelta."""
    data = {}
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            if r['phase'] != phase:
                continue
            d = data.setdefault(r['label'], {}).setdefault(r['run'], {})
            t, y, tt, tau = d.setdefault(r['joint'], ([], [], [], []))
            t.append(float(r['t_s']))
            y.append(float(r['y']))
            if r['tau_nm'] != '':
                tt.append(float(r['t_s']))
                tau.append(float(r['tau_nm']))
    return data


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--raw', default=os.path.join(REPO, 'logs', 'step4a6_tuning_raw.csv'))
    ap.add_argument('--labels', nargs='+', help='label da confrontare (max 3), in ordine')
    ap.add_argument('--phase', default='andata', choices=['andata', 'ritorno'])
    ap.add_argument('--tmax', type=float, default=0.5, help='fine dell\'asse dei tempi [s]')
    ap.add_argument('--out', default=os.path.join(REPO, 'logs', 'step4a6_step_response.png'))
    a = ap.parse_args()

    data = load(a.raw, a.phase)
    if not data:
        sys.exit(f'nessun dato in {a.raw} per la fase {a.phase}')
    last_run = {lab: max(runs) for lab, runs in data.items()}   # run = data_ora, ordinabile
    labels = a.labels or sorted(last_run, key=last_run.get)
    missing = [lab for lab in labels if lab not in data]
    if missing:
        sys.exit(f'label assenti nel CSV: {missing}; presenti: {sorted(data)}')
    if len(labels) > len(SERIES):
        print(f'{len(labels)} label: tengo le ultime {len(SERIES)} (oltre, i colori non si '
              'distinguono in modo affidabile)')
        labels = labels[-len(SERIES):]

    plt.rcParams.update({'font.size': 9, 'axes.edgecolor': AXIS, 'axes.labelcolor': INK2,
                         'xtick.color': INK2, 'ytick.color': INK2, 'text.color': INK})
    fig, ax = plt.subplots(2, 7, figsize=(16, 5.4), sharex=True)
    y_hi = 1.1
    for c, j in enumerate(JOINTS):
        top, bot = ax[0, c], ax[1, c]
        top.axhspan(0.98, 1.02, color=GRID, lw=0, zorder=0)       # banda +-2 %
        top.axhline(1.0, color=AXIS, lw=0.8, zorder=1)
        bot.axhline(0.0, color=AXIS, lw=0.8, zorder=1)
        for k, lab in enumerate(labels):
            run = last_run[lab]
            if j not in data[lab][run]:
                continue
            t, y, tt, tau = data[lab][run][j]
            keep = [i for i, ti in enumerate(t) if ti <= a.tmax]
            top.plot([t[i] for i in keep], [y[i] for i in keep], color=SERIES[k], lw=1.6,
                     solid_capstyle='round', solid_joinstyle='round', zorder=3, label=lab)
            keep = [i for i, ti in enumerate(tt) if ti <= a.tmax]
            bot.plot([tt[i] for i in keep], [tau[i] for i in keep], color=SERIES[k], lw=1.6,
                     solid_capstyle='round', solid_joinstyle='round', zorder=3)
            y_hi = max(y_hi, max(y[i] for i in range(len(t)) if t[i] <= a.tmax) + 0.05)
        top.set_title(j.replace('joint_a', 'A'), color=INK, fontsize=10, loc='left')
        for axx in (top, bot):
            axx.spines['top'].set_visible(False)
            axx.spines['right'].set_visible(False)
            axx.grid(axis='y', color=GRID, lw=0.6)
            axx.set_axisbelow(True)
            axx.set_xlim(0.0, a.tmax)
        bot.set_xlabel('t [s]')
    for c in range(7):
        ax[0, c].set_ylim(-0.05, min(y_hi, 3.0) if math.isfinite(y_hi) else 3.0)
    ax[0, 0].set_ylabel('y = (q - q0) / gradino')
    ax[1, 0].set_ylabel('coppia comandata [Nm]')
    handles, names = ax[0, 0].get_legend_handles_labels()
    fig.legend(handles, names, loc='upper right', ncol=len(names), frameon=False,
               bbox_to_anchor=(0.99, 0.995))
    fig.suptitle(f'PD con compensazione di gravita\': risposta al gradino, un giunto alla volta '
                 f'(fase {a.phase}; banda grigia = +-2 %)', x=0.01, ha='left', fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
    fig.savefig(a.out, dpi=200, facecolor='white')
    print(f'grafico: {a.out}')
    for lab in labels:
        print(f'  {lab}: run {last_run[lab]}')


if __name__ == '__main__':
    main()
