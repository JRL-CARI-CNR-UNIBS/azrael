#!/usr/bin/env python3
"""
Analisi di sensitivita' agli errori di modello per mecanum_sim.py.

L'impianto simulato viene perturbato un parametro alla volta (e poi tutti
insieme, Monte Carlo), mentre i controllori restano tarati sui valori
nominali. Si confrontano il firmware attuale (PID di ruota) e il controllore
della nota in alcune configurazioni.

Uso:
  python3 mecanum_sensitivity.py --out figs/sens            # completo
  python3 mecanum_sensitivity.py --mc 0                     # solo uno alla volta
  python3 mecanum_sensitivity.py --jobs 8 --modes fw,full_ts
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import mecanum_sim as m

# nome, descrizione, livelli, tipo ("rel": fattore sul nominale, "abs": valore)
PARAMS = [
    ("M", "massa $M$", [0.7, 0.85, 1.2, 1.4], "rel"),
    ("J", "inerzia di imbardata $J$", [0.5, 0.75, 1.5, 2.0], "rel"),
    ("a_pwm", "coppia motore $a$", [0.7, 0.85, 1.2, 1.4], "rel"),
    ("w_noload", r"velocit\`a a vuoto $\omega_0$", [0.8, 0.9, 1.1, 1.2], "rel"),
    ("bearing", "attrito cuscinetti", [0.0, 0.5, 2.0, 3.0], "rel"),
    ("B_body", "smorzamento di corpo $B$", [0.25, 0.5, 2.0, 4.0], "rel"),
    ("Jw", "inerzia ruota $J_w$", [0.5, 0.75, 1.5, 2.0], "rel"),
    ("r", "raggio ruota $r$", [0.97, 0.985, 1.015, 1.03], "rel"),
    ("lxy", "$l_x+l_y$", [0.95, 0.975, 1.025, 1.05], "rel"),
    ("mu_base", r"aderenza pavimento $\mu$", [0.35, 0.45, 0.8, 1.0], "abs"),
    ("est_delay", "ritardo stima [s]", [0.01, 0.08, 0.12, 0.16], "abs"),
    ("link_lat", "latenza NUC-Raspberry [s]", [0.0, 0.005, 0.01, 0.02], "abs"),
]
NOMINAL_ABS = {"mu_base": 0.6, "est_delay": 0.04, "link_lat": 0.002}

METRICS = [
    ("slip medio, scivoloso [m/s]", "slittamento medio, zona scivolosa [m/s]"),
    ("errore path RMS [m]", "errore di path RMS [m]"),
    ("errore path max [m]", "errore di path max [m]"),
    ("errore orient. path RMS [deg]", "errore di orientamento RMS [deg]"),
    ("rms err vel vs target scalato [m/s]", "errore di velocita' vs target scalato [m/s]"),
    ("rms err vel vs target scalato, buono [m/s]", "errore di velocita' vs target scalato, buono [m/s]"),
    ("allarme slittamento, buono [frazione]", "allarme slittamento, pavimento buono"),
]


def build(perturb: dict):
    """Costruisce gli argomenti di simulate() con l'impianto perturbato."""
    pp = m.PlantParams()
    ep = m.EstimatorParams()
    mu = m.MuMap()
    link = m.LinkParams()
    for k, v in perturb.items():
        if k == "M":
            pp.M *= v
        elif k == "J":
            pp.J *= v
        elif k == "a_pwm":
            pp.a_pwm *= v
        elif k == "w_noload":
            pp.w_noload *= v
        elif k == "bearing":
            pp.tau_bc *= v; pp.b_bv *= v
        elif k == "B_body":
            pp.B_body = tuple(b * v for b in pp.B_body)
        elif k == "Jw":
            pp.Jw *= v
        elif k == "r":
            pp.r *= v
        elif k == "lxy":
            pp.lx *= v; pp.ly *= v
        elif k == "mu_base":
            mu.mu_base = v
        elif k == "est_delay":
            ep.delay = v
        elif k == "link_lat":
            link.lat_down = link.lat_up = v
        else:
            raise KeyError(k)
    return dict(pp=pp, ep=ep, mu_map=mu, link=link)


def run(job):
    tag, mode_key, perturb = job
    cp = m.CtrlParams()
    try:
        r = m.simulate(m.MODES[mode_key], cp=cp, **build(perturb))
        mt = m.metrics(r, cp)
    except Exception as e:                      # instabilita' numerica, ecc.
        print(f"  errore in {tag} {mode_key}: {e}")
        mt = {k: np.nan for k, _ in METRICS}
    return tag, mode_key, perturb, mt


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--modes", default="fw,full,full_ts,full_ts_meas,full_ts_w")
    ap.add_argument("--mc", type=int, default=40, help="campioni Monte Carlo (0 = nessuno)")
    ap.add_argument("--jobs", type=int, default=10)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="sens_out")
    args = ap.parse_args()
    modes = [k.strip() for k in args.modes.split(",")]
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)

    jobs = [("nominale", mk, {}) for mk in modes]
    for name, _, levels, _ in PARAMS:
        for lv in levels:
            for mk in modes:
                jobs.append((f"{name}={lv}", mk, {name: lv}))
    rng = np.random.default_rng(args.seed)
    mc_samples = []
    for i in range(args.mc):
        smp = {}
        for name, _, levels, kind in PARAMS:
            lo, hi = min(levels), max(levels)
            if kind == "rel" and lo > 0:
                smp[name] = float(np.exp(rng.uniform(np.log(lo), np.log(hi))))
            else:
                smp[name] = float(rng.uniform(lo, hi))
        mc_samples.append(smp)
        for mk in modes:
            jobs.append((f"mc{i}", mk, smp))

    print(f"{len(jobs)} simulazioni su {args.jobs} processi ...", flush=True)
    with Pool(args.jobs) as pool:
        res = pool.map(run, jobs, chunksize=1)

    # CSV
    with open(out / "sensitivita.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["caso", "modo"] + [p[0] for p in PARAMS] + [k for k, _ in METRICS])
        for tag, mk, pert, mt in res:
            w.writerow([tag, mk] + [pert.get(p[0], "") for p in PARAMS] + [mt[k] for k, _ in METRICS])

    table = {(tag, mk): mt for tag, mk, _, mt in res}
    names = {mk: m.MODES[mk].name for mk in modes}

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # --- uno alla volta: una figura per metrica, un pannello per parametro
    for mkey, mlabel in METRICS:
        fig, axs = plt.subplots(3, 4, figsize=(15, 9.5))
        for ax, (name, desc, levels, kind) in zip(axs.flat, PARAMS):
            nom = 1.0 if kind == "rel" else NOMINAL_ABS[name]
            xs = sorted(levels + [nom])
            for mk in modes:
                ys = [table[("nominale", mk)][mkey] if x == nom else table[(f"{name}={x}", mk)][mkey]
                      for x in xs]
                ax.plot(xs, ys, "o-", ms=3, lw=1.2, label=names[mk])
            ax.axvline(nom, color="k", lw=0.6, ls=":")
            ax.set_title(desc.replace("$", "").replace("\\`a", "à").replace("\\", ""), fontsize=9)
            ax.set_xlabel("fattore" if kind == "rel" else "valore", fontsize=8)
            ax.tick_params(labelsize=7); ax.grid(alpha=0.3)
        axs.flat[0].legend(fontsize=7)
        fig.suptitle(mlabel)
        fig.tight_layout()
        fname = mkey.split("[")[0].strip().replace(" ", "_").replace(",", "").replace(".", "")
        fig.savefig(out / f"oat_{fname}.png", dpi=110)
        plt.close(fig)

    # --- Monte Carlo: boxplot
    if args.mc:
        fig, axs = plt.subplots(2, 4, figsize=(18, 7.5))
        for ax, (mkey, mlabel) in zip(axs.flat, METRICS):
            data = [[table[(f"mc{i}", mk)][mkey] for i in range(args.mc)] for mk in modes]
            data = [[v for v in d if np.isfinite(v)] for d in data]
            ax.boxplot(data, showfliers=True)
            for j, mk in enumerate(modes):
                ax.plot(j + 1, table[("nominale", mk)][mkey], "r*", ms=9)
            ax.set_xticks(range(1, len(modes) + 1), modes)
            ax.set_title(mlabel, fontsize=9); ax.grid(alpha=0.3)
        for ax in axs.flat[len(METRICS):]:
            ax.axis("off")
        fig.suptitle(f"Monte Carlo: {args.mc} impianti con tutti i parametri perturbati (stella: nominale)")
        fig.tight_layout()
        fig.savefig(out / "montecarlo.png", dpi=110)
        plt.close(fig)

    # --- riepilogo testuale
    print("\nValore nominale e peggiore (uno alla volta) per metrica:")
    for mkey, _ in METRICS:
        print(f"\n{mkey}")
        for mk in modes:
            vals = {tag: mt[mkey] for (tag, mm), mt in table.items() if mm == mk and not tag.startswith("mc")}
            worst = max(vals, key=lambda k: -np.inf if not np.isfinite(vals[k]) else vals[k])
            print(f"  {mk:8s} nominale {vals['nominale']:.4f}  peggiore {vals[worst]:.4f} ({worst})")
    if args.mc:
        print("\nMonte Carlo (mediana / 90o percentile / max):")
        for mkey, _ in METRICS:
            print(f"\n{mkey}")
            for mk in modes:
                v = np.array([table[(f"mc{i}", mk)][mkey] for i in range(args.mc)])
                v = v[np.isfinite(v)]
                print(f"  {mk:8s} {np.median(v):.4f} / {np.percentile(v, 90):.4f} / {np.max(v):.4f}")
    print(f"\nrisultati in {out.resolve()}/")


if __name__ == "__main__":
    main()
