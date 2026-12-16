#!/usr/bin/env python3
"""
Simulatore di prova per il controllo centralizzato di una piattaforma mecanum
con limiti di trazione adattivi (vedi nota "Piattaforma mecanum: controllo
centralizzato con limiti di trazione adattivi").

Contenuto:
  * Impianto "vero": corpo planare 3 DoF + 4 ruote con inerzia, motore DC
    (PWM -> coppia con fem), attrito cuscinetti, contatto mecanum con attrito
    di Coulomb regolarizzato (con caduta statico->dinamico) lungo l'asse del
    rullo e rullo libero in direzione ortogonale; mappa di mu con zone
    scivolose.
  * Stima "Nav2": velocita' di corpo vera + rumore, campionata a bassa
    frequenza e consegnata in ritardo; possibile buco di stima.
  * Controllore della nota: rate limiter con jerk legato a theta, PI di corpo
    con feedforward e anti-windup per back-calculation, allocazione con nullo
    di H^T (minimax, sezione ternaria) e scalatura kappa, conversione in PWM
    con modello inverso, anello di ruota P, SlipMonitor -> theta,
    supervisore (stima vecchia / cmd_vel mancante), scalatura s opzionale.
  * Confronto fra configurazioni e metriche (par. 8 della nota).

Uso:
  python3 mecanum_sim.py                 # confronto standard, salva i grafici
  python3 mecanum_sim.py --show          # e li mostra
  python3 mecanum_sim.py --modes full    # solo una configurazione
  python3 mecanum_sim.py --list          # elenco configurazioni
  python3 mecanum_sim.py --mu-patch 0.6  # tutto pavimento buono (falsi allarmi)
  python3 mecanum_sim.py --no-pos-loop   # cmd_vel diretto, senza anello di posizione
  python3 mecanum_sim.py --plant v5      # impianto e modello del controllore dal modello v5 identificato

Convenzioni (come azrael_driver_udp, telemetria della base): ordine ruote
FR, FL, BL, BR; x avanti, y a sinistra, z in alto; omega_i > 0 fa avanzare la
ruota. H (4x3): omega = H @ [vx, vy, wz], con r = 0.1016 m e lxy = lx+ly = 0.71 m:
    FR: ( vx + vy + lxy wz)/r     FL: ( vx - vy - lxy wz)/r
    BL: ( vx + vy - lxy wz)/r     BR: ( vx - vy + lxy wz)/r
(e' l'inversa dell'odometria di azrael_driver_udp, call_odom()).
"""

from __future__ import annotations

import argparse
import dataclasses
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

SQ2 = np.sqrt(2.0)
G = 9.81


# ============================================================================
# Parametri (valori plausibili: sostituire con quelli identificati)
# ============================================================================

@dataclass
class PlantParams:
    """Impianto vero (il controllore non li conosce tutti)."""
    M: float = 150.0           # massa [kg]                       (DA CONFERMARE)
    J: float = 18.0            # inerzia di imbardata [kg m^2]    (DA CONFERMARE)
    r: float = 0.1016          # raggio ruota [m]                 (azrael_base_driver)
    lx: float = 0.355          # semipasso [m]  lx + ly = 0.71    (azrael_base_driver; ripartizione ipotizzata)
    ly: float = 0.355          # semicarreggiata [m]
    Jw: float = 0.05           # inerzia ruota+motore riportata alla ruota [kg m^2]
    B_body: tuple = (30.0, 30.0, 5.0) # smorzamento viscoso di corpo [N/(m/s)], [Nm/(rad/s)]
    c_roller: float = 20.0     # resistenza del rullo libero [N/(m/s)]
    # contatto
    v_s: float = 0.02          # regolarizzazione Coulomb [m/s]
    mu_kin_ratio: float = 0.8  # mu_dinamico / mu_statico
    v_str: float = 0.08        # velocita' di Stribeck [m/s]
    # cuscinetti
    tau_bc: float = 0.5        # Coulomb [Nm]
    b_bv: float = 0.05         # viscoso [Nm/(rad/s)]
    # motore: tau_m = a*pwm - b*omega, pwm in [-1, 1]
    a_pwm: float = 40.0        # coppia di stallo a PWM pieno [Nm]  (DA CONFERMARE)
    w_noload: float = 7.1      # velocita' a vuoto [rad/s]: dal feedforward del PID
                               # di azrael_base_driver (ffw = 14 %PWM per rad/s)
    # Jw, tau_bc, w_noload, tau_bs: un valore o quattro (FR, FL, BL, BR)
    pwm_delay: float = 0.0     # ritardo puro PWM -> coppia [s] (v5: 20 ms)
    tau_bs: object = None      # coppia di distacco della ruota [Nm] (None: nessun attrito statico)
    w_s: float = 0.1           # [rad/s] larghezza del picco statico (Stribeck)
    ground_v5: tuple = None    # attrito nei rulli del v5 (mu_r, mu_rc, mu_s, mu_sc, eps) [-, -, m, m, m/s]


@dataclass
class MuMap:
    """mu(x, y) in coordinate mondo: base + rettangoli [x0, x1, y0, y1, mu]."""
    mu_base: float = 0.6
    patches: list = field(default_factory=lambda: [(-1.5, 0.9, -1.5, 1.5, 0.10)])
    wheel_scale: tuple = (1.0, 1.0, 1.0, 1.0)   # fattore per ruota (FR, FL, BL, BR), es. ruota usurata

    def __call__(self, xy: np.ndarray) -> np.ndarray:
        mu = np.full(xy.shape[0], self.mu_base)
        for x0, x1, y0, y1, m in self.patches:
            inside = (xy[:, 0] >= x0) & (xy[:, 0] <= x1) & (xy[:, 1] >= y0) & (xy[:, 1] <= y1)
            mu[inside] = m
        if xy.shape[0] == 4:
            mu = mu * np.asarray(self.wheel_scale)
        return mu


@dataclass
class EstimatorParams:
    """Stima di Nav2 simulata (indipendente dalle ruote: IMU/lidar)."""
    rate: float = 30.0         # [Hz]
    delay: float = 0.04        # [s]
    noise: tuple = (0.01, 0.01, 0.02)   # dev. std [m/s, m/s, rad/s]
    dropouts: list = field(default_factory=lambda: [(15.3, 15.9)])   # finestre senza stima


@dataclass
class HwParams:
    """Sensori e attuatori reali (azrael_base_driver)."""
    enabled: bool = True
    enc_cpr: int = 2080          # 520 x 4 conteggi/giro (driver.cpp)
    enc_interval: float = 0.008  # PhidgetEncoder_setDataInterval(8) [s]
    pwm_period: float = 0.01     # softPwm: range 100 x 100 us = 10 ms
    pwm_res: float = 0.01        # duty intero in % (int)
    filt_fs: float = 500.0       # Butterworth 2o ordine progettato a 500 Hz ...
    filt_fc: float = 30.0        # ... con taglio a 30 Hz


@dataclass
class LinkParams:
    """Architettura divisa: NUC (anello di corpo, allocazione, SlipMonitor,
    supervisore) <-> Raspberry (encoder, anello di ruota, tau -> PWM) via UDP.
    split=False: tutto sullo stesso calcolatore, senza latenza."""
    split: bool = True
    lat_down: float = 0.002      # NUC -> Raspberry (tau, omega_ref, theta) [s]
    lat_up: float = 0.002        # Raspberry -> NUC (omega) [s]
    telem_period: float = 0.005  # periodo di invio delle omega [s]


@dataclass
class CtrlParams:
    Ts: float = 0.01           # anello esterno [s] (100 Hz)
    Ts_wheel: float = 0.002    # anello di ruota [s] (500 Hz, CONTROL_LOOP_DT)
    # modello identificato (puo' differire dall'impianto)
    M_hat: float = 150.0
    J_hat: float = 18.0
    B_hat: tuple = (30.0, 30.0, 5.0)
    r: float = 0.1016
    lxy: float = 0.71          # lx + ly: per H basta la somma
    tau_bc_hat: float = 0.5
    b_bv_hat: float = 0.05
    a_pwm_hat: float = 40.0
    w_noload_hat: float = 7.1
    pwm_max: float = 0.9       # max_output = 90 in pid.h
    # compensazione della fem nel modello inverso: "meas" usa omega misurata
    # (cancella lo smorzamento naturale; un b stimato in eccesso diventa
    # retroazione positiva che la saturazione di coppia non contiene),
    # "ref" usa omega_ref (feedforward, come ffw nel firmware).
    bemf_mode: str = "ref"
    bemf_frac: float = 1.0     # frazione compensata (rho)
    limiter: str = "axis"      # "axis": limiti indipendenti per asse | "dir": conserva la direzione
    # limiti
    tau_max0: float = 10.0     # limite di coppia a terra per ruota [Nm] (prova di rampa)
    lam: tuple = (1.0, 0.7, 0.8)        # lambda per asse (laterale piu' basso)
    a_cap: tuple = (1.0, 1.0, 2.0)      # tetto assoluto (MAX_LIN_ACCEL, MAX_ANG_ACCEL)
    # jerk del limitatore interno: alto, perche' il riferimento del planner e'
    # gia' limitato in jerk; con un jerk basso due limitatori in cascata
    # producono un ritardo a^2/(2j) su ogni rampa (0.25 m/s con a=1, j=2)
    j_max: tuple = (20.0, 20.0, 40.0)   # jerk [m/s^3], [rad/s^3]
    # PI di corpo: banda per asse [rad/s]
    wc: tuple = (3.0, 3.0, 3.0)
    Ti_factor: float = 4.0     # Ti = Ti_factor / wc
    Kaw_factor: float = 1.0    # Kaw = Kaw_factor * wc
    # anello di ruota P [Nm/(rad/s)]
    Kw: float = 5.0            # ~ smorzamento naturale a/w0 sfruttato dal firmware
    # feedforward dei termini di Coriolis del corpo (M*(dv - wz x v))
    coriolis_ff: bool = True
    # SlipMonitor
    W: tuple = (1.0, 1.0, 0.5)           # pesi per asse (wz -> m/s con ~lxy)
    m_on: float = 0.08
    m_off: float = 0.04
    tau_f: float = 0.2
    tau_down: float = 0.2
    tau_up: float = 2.0
    theta_min: float = 0.25
    # SlipMonitor per ruota: residuo al contatto (r/sqrt2)(omega - H v_est) [m/s]
    mw_on: float = 0.05
    mw_off: float = 0.025
    theta_min_w: float = 0.1
    # supervisore
    est_timeout: float = 0.2
    cmd_timeout: float = 0.5
    # scalatura s (opzionale)
    s_min: float = 0.3
    s_k_down: float = 3.0      # [1/s] per unita' di (1 - kappa)
    s_tau_up: float = 3.0      # [s]


@dataclass
class Mode:
    """Configurazione del controllore da confrontare."""
    name: str
    alloc: str = "minimax"     # "minimax" (nullo + kappa) | "pinv" (pinv + kappa) | "clip" (pinv + sat. per ruota)
    adaptive: bool = True      # theta da SlipMonitor; altrimenti theta = 1
    per_wheel: bool = False    # theta per ruota da residuo per ruota (invece di theta unico)
    use_s: bool = False        # scalatura s del riferimento
    outer_loop: bool = True    # PI di corpo (False: solo feedforward + ruota)
    time_scaling: bool = False # s applicata dall'anello esterno come scalatura
                               # temporale del riferimento (dsigma/dt = s)
    kind: str = "new"          # "new" (controllore della nota) | "firmware" (PID attuale)
    fw_timing: str = "real"    # firmware: "real" (ciclo come in driver.cpp) | "nominal"
    cp_overrides: dict = None  # modifiche a CtrlParams per questa configurazione


MODES = {
    "clip":    Mode("pinv + sat. per ruota, theta=1", alloc="clip", adaptive=False),
    "kappa":   Mode("nullo + kappa, theta=1", alloc="minimax", adaptive=False),
    "full":    Mode("nullo + kappa + theta adattivo", alloc="minimax", adaptive=True),
    "full_s":  Mode("completo + scalatura s", alloc="minimax", adaptive=True, use_s=True),
    "pinv_k":  Mode("pinv + kappa + theta adattivo", alloc="pinv", adaptive=True),
    "ff_only": Mode("solo FF + ruota, theta adattivo", alloc="minimax", adaptive=True, outer_loop=False),
    "full_ts": Mode("completo + s nell'anello esterno", alloc="minimax", adaptive=True,
                    use_s=True, time_scaling=True),
    "full_ts_meas": Mode("full_ts, fem compensata su omega misurata", alloc="minimax",
                         adaptive=True, use_s=True, time_scaling=True,
                         cp_overrides={"bemf_mode": "meas"}),
    "full_ts_w": Mode("full_ts, theta per ruota", alloc="minimax", adaptive=True,
                      use_s=True, time_scaling=True, per_wheel=True),
    "full_ts_wd": Mode("full_ts, theta per ruota, limitatore direzionale", alloc="minimax",
                       adaptive=True, use_s=True, time_scaling=True, per_wheel=True,
                       cp_overrides={"limiter": "dir"}),
    "full_ts_d": Mode("full_ts, limitatore direzionale", alloc="minimax", adaptive=True,
                      use_s=True, time_scaling=True, cp_overrides={"limiter": "dir"}),
    "full_w":  Mode("full, theta per ruota", alloc="minimax", adaptive=True, per_wheel=True),
    "fw":      Mode("firmware attuale (PID di ruota)", kind="firmware", fw_timing="real"),
    "fw_nom":  Mode("firmware, ciclo nominale 2 ms", kind="firmware", fw_timing="nominal"),
}


# ============================================================================
# Parametri identificati: modello v5 (azrael_dynamic_model, data/modello_v5.yaml del 16/12/2026,
# ruote sollevate in anello aperto + terra: dati vecchi e tre giri in anello aperto). Ordine FR, FL, BL, BR.
# ============================================================================

V5 = dict(
    alpha=25.75,                                   # [N m/duty]
    Jw=(0.1017, 0.1040, 0.1264, 0.1146),           # [kg m^2] ruota + motore riportati alla ruota
    c1=(3.102, 3.175, 3.215, 3.032),               # [N m s/rad] smorzamento (fem + cuscinetti)
    c0=(0.788, 0.814, 1.081, 0.978),               # [N m] Coulomb
    s_g=(0.0868, 0.0876, 0.0951, 0.0924),          # [duty] distacco a terra (k_g s)
    m_p=110.9, I_p=14.46,                          # [kg], [kg m^2] telaio (senza le ruote riflesse)
    m_tot=154.2, I_tot=36.3,                       # con l'inerzia delle ruote riflessa
    fr=(0.3345, 0.1287, 0.0081, 0.0123), eps=0.02, # attrito nei rulli (mu_r, mu_rc, mu_s, mu_sc)
    D=(0.0, 364.0, 55.0),                          # smorzamento lineare equivalente (N s/m, N m s)
    delay=0.020,                                   # [s] PWM -> coppia
)


def plant_v5(**kw):
    """Impianto con i parametri del v5: ritardo, distacco per ruota, attrito nei rulli; il contatto mecanum
    (aderenza mu) resta quello del simulatore, senza smorzamento di corpo ne' resistenza dei rulli aggiuntivi."""
    a = V5["alpha"]
    return PlantParams(M=V5["m_p"], J=V5["I_p"], Jw=V5["Jw"], B_body=(0.0, 0.0, 0.0), c_roller=0.0,
                       tau_bc=V5["c0"], b_bv=0.0, a_pwm=a, w_noload=tuple(a / c for c in V5["c1"]),
                       pwm_delay=V5["delay"], tau_bs=tuple(a * s for s in V5["s_g"]),
                       ground_v5=(*V5["fr"], V5["eps"]), **kw)


def ctrl_v5(**kw):
    """Modello del controllore dal v5: massa e inerzia con le ruote riflesse (il driver non compensa J_w),
    smorzamento lineare equivalente, a, w0 e tau_bc per ruota."""
    a = V5["alpha"]
    kw = {"mw_on": 0.08, "mw_off": 0.04, **kw}    # soglie per ruota dai dati del 16/12 (fullbody_driver.yaml)
    return CtrlParams(M_hat=V5["m_tot"], J_hat=V5["I_tot"], B_hat=V5["D"], tau_bc_hat=V5["c0"], b_bv_hat=0.0,
                      a_pwm_hat=a, w_noload_hat=tuple(a / c for c in V5["c1"]), **kw)


# ============================================================================
# Cinematica e allocazione (par. 2)
# ============================================================================

WHEELS = ("FR", "FL", "BL", "BR")


def wheel_geometry(lx, ly):
    """Posizioni delle ruote (FR, FL, BL, BR) e direzione dell'asse del rullo
    a contatto (configurazione X)."""
    p = np.array([[lx, -ly], [lx, ly], [-lx, ly], [-lx, -ly]])
    d = np.array([[1, 1], [1, -1], [1, 1], [1, -1]]) / SQ2
    return p, d


def driver_H(r, lxy):
    """H come in azrael_driver_udp (inversa di call_odom()), ordine FR, FL, BL, BR."""
    return np.array([[1, 1, lxy], [1, -1, -lxy], [1, 1, -lxy], [1, -1, lxy]]) / r


def geometric_H(r, lx, ly):
    """H dalla geometria: omega_i = (sqrt2/r) * d_i . v_contatto_i."""
    p, d = wheel_geometry(lx, ly)
    return (SQ2 / r) * np.column_stack([d[:, 0], d[:, 1],
                                        p[:, 0] * d[:, 1] - p[:, 1] * d[:, 0]])


class Kinematics:
    def __init__(self, r, lxy):
        self.H = driver_H(r, lxy)
        self.Ht = self.H.T                       # f = Ht @ tau
        self.Ht_pinv = np.linalg.pinv(self.Ht)   # 4x3
        self.H_pinv = np.linalg.pinv(self.H)     # 3x4: v_ruote = H_pinv @ omega
        _, _, Vt = np.linalg.svd(self.Ht)
        self.n = Vt[-1]                          # nullo di Ht (norma 1)
        assert np.allclose(self.Ht @ self.n, 0, atol=1e-9)


def minimax_alpha(tau0, n, iters=None, lim=None):
    """argmin_alpha max_i |tau0_i + alpha n_i| / lim_i, soluzione esatta.

    g(alpha) e' il massimo di 8 rette +-(tau0_i + alpha n_i)/lim_i: convessa e
    lineare a tratti, con minimo nell'incrocio di una retta crescente e di una
    decrescente. Si valutano tutti gli incroci (al piu' 16) e si tiene il migliore.
    (iters e' ignorato: resta per compatibilita' con la vecchia ricerca ternaria.)"""
    w = np.ones(4) if lim is None else 1.0 / np.asarray(lim, float)
    a = np.concatenate([w * tau0, -w * tau0])        # intercette
    b = np.concatenate([w * n, -w * n])              # pendenze
    best_a, best_g = 0.0, np.inf
    for i in np.nonzero(b > 0)[0]:
        for j in np.nonzero(b < 0)[0]:
            al = (a[j] - a[i]) / (b[i] - b[j])
            g = np.max(a + b * al)
            if g < best_g - 1e-15 or (abs(g - best_g) <= 1e-15 and abs(al) < abs(best_a)):
                best_a, best_g = al, g
    return float(best_a)


def allocate(kin, f_cmd, tau_lim, method="minimax"):
    """Ritorna (tau, kappa). kappa < 1 = saturazione."""
    """tau_lim scalare o vettore (limite per ruota)."""
    tau0 = kin.Ht_pinv @ f_cmd
    lim = np.broadcast_to(np.asarray(tau_lim, float), (4,))
    if method == "clip":                         # saturazione ruota per ruota
        tau = np.clip(tau0, -lim, lim)
        peak = np.max(np.abs(tau0) / lim)
        return tau, min(1.0, 1.0 / max(peak, 1e-9))
    if method == "minimax":
        w = None if np.all(lim == lim[0]) or not np.all(np.isfinite(lim)) else lim
        tau0 = tau0 + minimax_alpha(tau0, kin.n, lim=w) * kin.n
    kappa = min(1.0, 1.0 / max(np.max(np.abs(tau0) / lim), 1e-9))
    return kappa * tau0, kappa


def axis_capacity(kin, tau_max0):
    """F_asse = max forza/coppia pura per asse con |tau_i| <= tau_max0 (scalare o per ruota)."""
    lim = np.broadcast_to(np.asarray(tau_max0, float), (4,))
    F = np.zeros(3)
    for k in range(3):
        e = np.zeros(3); e[k] = 1.0
        tau0 = kin.Ht_pinv @ e
        tau0 = tau0 + minimax_alpha(tau0, kin.n, lim=lim) * kin.n
        F[k] = 1.0 / np.max(np.abs(tau0) / lim)
    return F


# ============================================================================
# Blocchi del controllore (par. 3-5)
# ============================================================================

def limit_ref_dir(v_ref, a_prev, v_t, Ts, a_max, j_max, settle=True):
    """Come limit_ref, ma con un unico fattore per i tre assi: v_ref si muove
    lungo la retta verso v_t e gli assi arrivano insieme (direzione conservata)."""
    dv = v_t - v_ref
    adv = np.abs(dv)
    nz = adv > 1e-9
    if not np.any(nz):
        a_des = np.zeros(3)
    else:
        c = np.min(np.minimum(a_max[nz] / adv[nz], np.sqrt(2.0 * j_max[nz] / adv[nz])))
        if settle:
            c = min(c, 1.0 / Ts)
        a_des = c * dv
    da = a_des - a_prev
    k = np.min(np.where(np.abs(da) > 1e-12, j_max * Ts / np.maximum(np.abs(da), 1e-12), np.inf))
    a = a_prev + min(1.0, k) * da
    return v_ref + a * Ts, a


def limit_ref(v_ref, a_prev, v_t, Ts, a_max, j_max, settle=False):
    """Rate limiter con jerk limitato. settle=True aggiunge il limite |dv|/Ts:
    senza, vicino al target sqrt(2 j |dv|) produce in tempo discreto
    un'oscillazione di a attorno all'arrivo (fino a 0.2 m/s^2, cioe' ~20 N di
    feedforward M a). Il controllore usa settle=True; il generatore del profilo
    nominale (make_profile) resta con settle=False."""
    dv = v_t - v_ref
    lim = np.minimum(a_max, np.sqrt(2.0 * j_max * np.abs(dv)))
    if settle:
        lim = np.minimum(lim, np.abs(dv) / Ts)
    a_des = np.sign(dv) * lim
    a = a_prev + np.clip(a_des - a_prev, -j_max * Ts, j_max * Ts)
    return v_ref + a * Ts, a


class SlipMonitor:
    def __init__(self, Ts, W, m_on, m_off, tau_f, tau_down, tau_up, theta_min):
        self.Ts, self.W = Ts, np.diag(W)
        self.m_on, self.m_off = m_on, m_off
        self.af = min(1.0, Ts / tau_f)
        self.td, self.tu, self.theta_min = tau_down, tau_up, theta_min
        self.m_f, self.slipping, self.theta = 0.0, False, 1.0

    def update(self, e_slip, frozen=False):
        if frozen:
            return self.theta
        m = np.linalg.norm(self.W @ e_slip)
        self.m_f += self.af * (m - self.m_f)
        if self.m_f > self.m_on:
            self.slipping = True
        elif self.m_f < self.m_off:
            self.slipping = False
        target, tau = (self.theta_min, self.td) if self.slipping else (1.0, self.tu)
        self.theta += (target - self.theta) * self.Ts / tau
        return self.theta


class WheelSlipMonitor:
    """Un indicatore e un theta per ruota dal residuo s_i = (r/sqrt2)(omega_i - (H v_est)_i)."""
    def __init__(self, Ts, m_on, m_off, tau_f, tau_down, tau_up, theta_min):
        self.Ts, self.m_on, self.m_off = Ts, m_on, m_off
        self.af = min(1.0, Ts / tau_f)
        self.td, self.tu, self.theta_min = tau_down, tau_up, theta_min
        self.m_f = np.zeros(4); self.slip_w = np.zeros(4, bool); self.theta = np.ones(4)

    @property
    def slipping(self):
        return bool(self.slip_w.any())

    def update(self, res, frozen=False):
        if frozen:
            return self.theta
        self.m_f += self.af * (np.abs(res) - self.m_f)
        self.slip_w = np.where(self.m_f > self.m_on, True, np.where(self.m_f < self.m_off, False, self.slip_w))
        target = np.where(self.slip_w, self.theta_min, 1.0)
        tau = np.where(self.slip_w, self.td, self.tu)
        self.theta = self.theta + (target - self.theta) * self.Ts / tau
        return self.theta


class Controller:
    def __init__(self, cp: CtrlParams, mode: Mode):
        self.cp, self.mode = cp, mode
        self.kin = Kinematics(cp.r, cp.lxy)
        self.Mv = np.array([cp.M_hat, cp.M_hat, cp.J_hat])
        self.Bv = np.array(cp.B_hat)
        wc = np.array(cp.wc)
        self.Kp = self.Mv * wc
        self.Ki = self.Kp * wc / cp.Ti_factor
        self.Kaw = cp.Kaw_factor * wc
        self.tau_max0 = cp.tau_max0
        self.F_axis = axis_capacity(self.kin, self.tau_max0)
        self.a_nom = np.minimum(np.array(cp.lam) * self.F_axis / self.Mv, np.array(cp.a_cap))
        self.monitor = SlipMonitor(cp.Ts, cp.W, cp.m_on, cp.m_off, cp.tau_f,
                                   cp.tau_down, cp.tau_up, cp.theta_min)
        self.wmon = WheelSlipMonitor(cp.Ts, cp.mw_on, cp.mw_off, cp.tau_f,
                                     cp.tau_down, cp.tau_up, cp.theta_min_w)
        self.res_w = np.zeros(4)
        self.buf_w = []
        # stato
        self.v_ref = np.zeros(3); self.a_ref = np.zeros(3)
        self.I = np.zeros(3)
        self.s = 1.0
        self.kappa = 1.0
        self.tau_alloc = np.zeros(4)
        self.omega_ref = np.zeros(4)
        self.theta = 1.0
        self.v_t = np.zeros(3); self.t_cmd = -np.inf
        self.v_est = np.zeros(3); self.t_est_stamp = -np.inf
        self.vwh_at_stamp = np.zeros(3)
        self.e_slip = np.zeros(3)
        self.buf_t = []; self.buf_v = []          # buffer v_ruote per allineamento
        self.dbg = {}

    # --- ingressi asincroni -------------------------------------------------
    def on_cmd(self, t, v_t):
        self.v_t, self.t_cmd = np.asarray(v_t, float), t

    def on_estimate(self, stamp, v_est):
        self.v_est, self.t_est_stamp = v_est, stamp
        self.vwh_at_stamp = self._vwh_interp(stamp)
        self.e_slip = self.vwh_at_stamp - v_est
        if self.buf_w:
            bt = np.asarray(self.buf_t); bw = np.asarray(self.buf_w)
            w_at = np.array([np.interp(stamp, bt, bw[:, i]) for i in range(4)])
            self.res_w = self.cp.r / SQ2 * (w_at - self.kin.H @ v_est)

    def _vwh_interp(self, ts):
        bt = np.asarray(self.buf_t)
        if len(bt) == 0:
            return np.zeros(3)
        bv = np.asarray(self.buf_v)
        return np.array([np.interp(ts, bt, bv[:, k]) for k in range(3)])

    # --- anello esterno -----------------------------------------------------
    def outer_step(self, t, omega_meas):
        cp, kin = self.cp, self.kin
        v_wh = kin.H_pinv @ omega_meas
        self.buf_t.append(t); self.buf_v.append(v_wh); self.buf_w.append(np.array(omega_meas, float))
        if len(self.buf_t) > 50:
            self.buf_t.pop(0); self.buf_v.pop(0); self.buf_w.pop(0)

        est_age = t - self.t_est_stamp
        est_ok = est_age < cp.est_timeout
        cmd_ok = (t - self.t_cmd) < cp.cmd_timeout
        v_target = self.v_t if cmd_ok else np.zeros(3)

        # theta (congelato se la stima e' vecchia)
        mon = self.wmon if self.mode.per_wheel else self.monitor
        if self.mode.per_wheel:
            self.monitor.update(self.e_slip)      # solo osservazione
            theta = self.wmon.update(self.res_w, frozen=not est_ok).copy()
            # a_max dalla capacita' con i limiti per ruota
            F = axis_capacity(kin, theta * self.tau_max0)
            a_max = np.minimum(np.array(cp.lam) * F / self.Mv, np.array(cp.a_cap))
        else:
            self.wmon.update(self.res_w)          # solo osservazione
            if self.mode.adaptive:
                theta = self.monitor.update(self.e_slip, frozen=not est_ok)
            else:
                self.monitor.update(self.e_slip)  # solo osservazione
                theta = 1.0
            # rate limiter con a_max legato a theta
            a_max = theta * self.a_nom
        s_in = 1.0 if self.mode.time_scaling else self.s
        lim_fn = limit_ref_dir if cp.limiter == "dir" else limit_ref
        self.v_ref, self.a_ref = lim_fn(self.v_ref, self.a_ref, s_in * v_target,
                                           cp.Ts, a_max, np.array(cp.j_max), settle=True)

        # v_est propagata con l'odometria delle ruote
        v_prop = self.v_est + (v_wh - self.vwh_at_stamp)

        # PI di corpo + feedforward
        f_ff = self.Mv * self.a_ref + self.Bv * self.v_ref
        if cp.coriolis_ff:
            vr = self.v_ref
            f_ff = f_ff + self.Mv * np.array([-vr[2] * vr[1], vr[2] * vr[0], 0.0])
        e = self.v_ref - v_prop
        outer = self.mode.outer_loop and est_ok
        f_unsat = f_ff + (self.Kp * e + self.I if outer else 0.0)

        tau_lim = theta * self.tau_max0
        tau, kappa = allocate(kin, f_unsat, tau_lim, self.mode.alloc)
        f_sat = kin.Ht @ tau                      # wrench effettivamente erogato
        if outer:
            self.I += cp.Ts * (self.Ki * e + self.Kaw * (f_sat - f_unsat))

        # scalatura s
        if self.mode.use_s:
            if kappa < 0.999:
                self.s -= cp.Ts * cp.s_k_down * (1 - kappa)
            else:
                self.s += cp.Ts * (1 - self.s) / cp.s_tau_up
            self.s = float(np.clip(self.s, cp.s_min, 1.0))

        self.tau_alloc, self.kappa, self.theta = tau, kappa, theta
        self.omega_ref = kin.H @ self.v_ref
        self.dbg = dict(v_target=v_target, v_ref=self.v_ref.copy(), v_prop=v_prop,
                        theta=float(np.min(theta)), theta_w=np.broadcast_to(theta, (4,)).copy(),
                        kappa=kappa, s=self.s, m=self.monitor.m_f, m_w=self.wmon.m_f.copy(),
                        slipping=mon.slipping, e_slip=self.e_slip.copy(),
                        est_age=est_age, tau=tau.copy(), f_cmd=f_unsat, f_sat=f_sat)

    # --- anello di ruota + PWM ---------------------------------------------
    def wheel_step(self, omega_meas, cmd=None):
        """Lato Raspberry. cmd = (tau, omega_ref, theta) ricevuti dalla NUC."""
        cp = self.cp
        tau_a, w_ref, theta = cmd if cmd is not None else (self.tau_alloc, self.omega_ref, self.theta)
        tau = tau_a + cp.Kw * (w_ref - omega_meas)
        lim = theta * self.tau_max0
        tau = np.clip(tau, -lim, lim)
        tau_m = tau + np.asarray(cp.tau_bc_hat) * np.tanh(omega_meas / 0.5) + cp.b_bv_hat * omega_meas
        b = cp.bemf_frac * cp.a_pwm_hat / np.asarray(cp.w_noload_hat)
        w_comp = w_ref if cp.bemf_mode == "ref" else omega_meas
        return np.clip((tau_m + b * w_comp) / cp.a_pwm_hat, -cp.pwm_max, cp.pwm_max)


# ============================================================================
# Hardware e firmware attuale
# ============================================================================

class Butter2:
    """Butterworth passa-basso del 2o ordine (come Iir::Butterworth::LowPass<2>)."""
    def __init__(self, fs, fc, n=4):
        from scipy.signal import butter
        self.b, self.a = butter(2, fc, fs=fs)
        self.z = np.zeros((2, n))

    def __call__(self, x):
        b, a, z = self.b, self.a, self.z
        y = b[0] * x + z[0]
        z[0] = b[1] * x - a[1] * y + z[1]
        z[1] = b[2] * x - a[2] * y
        return y


class Encoders:
    """Velocita' da encoder in quadratura: conteggi interi ogni enc_interval."""
    def __init__(self, hw: HwParams):
        self.k = hw.enc_cpr / (2 * np.pi)
        self.T = hw.enc_interval
        self.t_next = self.T
        self.last = np.zeros(4)
        self.vel = np.zeros(4)

    def update(self, t, phi):
        if t + 1e-12 >= self.t_next:
            counts = np.floor(phi * self.k)
            self.vel = (counts - self.last) / (self.k * self.T)
            self.last = counts
            self.t_next += self.T


class FirmwareController:
    """Replica di azrael_base_driver (src/driver.cpp, include/pid.h).

    Per ruota: setpoint |omega_ref|, misura |omega| filtrata, u = ffw*sp + kp*e
    + ki*I in [0, 90] %, integrazione condizionale, direzione dal segno del
    riferimento, PWM troncato all'intero. Rampa di cmd_vel di MAX_ACCEL *
    CONTROL_LOOP_DT per iterazione.

    Tempo di ciclo reale: lo sleep e' calcolato come CONTROL_LOOP_DT meno il
    tempo dalla FINE del ciclo precedente (init_time = end_time), che include
    lo sleep precedente. Si alternano quindi un ciclo con sleep (~2 ms) e uno
    senza: due iterazioni quasi consecutive ogni ~2 ms (periodo medio ~1 ms).
    La rampa avanza di 2*MAX_ACCEL*DT ogni ~2 ms (accelerazione doppia) e il
    filtro progettato a 500 Hz gira a ~1 kHz (taglio effettivo ~60 Hz)."""
    kp, ki, ffw, max_out = 10.0, 5.0, 14.0, 90.0
    Ts_pid = 0.001              # PID(10, 5.0, 0., 0.001, ...)
    dt_loop = 0.002             # CONTROL_LOOP_DT
    a_lin, a_ang = 1.0, 2.0     # MAX_LIN_ACCEL, MAX_ANG_ACCEL

    def __init__(self, cp: CtrlParams, hw: HwParams, timing="real", oversleep=6e-5):
        self.H = driver_H(cp.r, cp.lxy)
        self.H_pinv = np.linalg.pinv(self.H)
        self.filt = Butter2(hw.filt_fs, hw.filt_fc)
        self.cmd = np.zeros(3); self.buf = np.zeros(3)
        self.integral = np.zeros(4)
        self.vf = np.zeros(4)
        if timing == "real":
            self.period, self.n_iter = self.dt_loop + oversleep, 2
        else:
            self.period, self.n_iter = self.dt_loop, 1

    def on_cmd(self, t, v):
        self.buf = np.asarray(v, float)

    def step(self, enc_vel):
        d = np.array([self.a_lin, self.a_lin, self.a_ang]) * self.dt_loop
        self.cmd = self.cmd + np.clip(self.buf - self.cmd, -d, d)
        w_ref = self.H @ self.cmd
        self.vf = self.filt(enc_vel)
        sp = np.abs(w_ref)
        err = sp - np.abs(self.vf)
        u = self.ffw * sp + self.kp * err + self.ki * self.integral
        ok = (u <= self.max_out) & (u >= 0)
        self.integral = np.where(ok, self.integral + err * self.Ts_pid, self.integral)
        u = np.clip(u, 0, self.max_out)
        sign = np.where(w_ref < 0, -1.0, 1.0)
        return sign * np.trunc(u) / 100.0


# ============================================================================
# Impianto
# ============================================================================

class Plant:
    def __init__(self, pp: PlantParams, mu_map: MuMap):
        self.pp, self.mu_map = pp, mu_map
        self.p, self.d = wheel_geometry(pp.lx, pp.ly)
        assert np.allclose(geometric_H(pp.r, pp.lx, pp.ly), driver_H(pp.r, pp.lx + pp.ly)), \
            "geometria dell'impianto incoerente con H del driver"
        self.dperp = np.column_stack([-self.d[:, 1], self.d[:, 0]])
        self.N = np.full(4, pp.M * G / 4)
        self.pose = np.zeros(3)      # x, y, psi (mondo)
        self.v = np.zeros(3)         # vx, vy, wz (corpo)
        self.omega = np.zeros(4)
        self.phi = np.zeros(4)       # angolo ruote (encoder)
        self.tau_g = np.zeros(4)     # coppia a terra effettiva
        self.slip = np.zeros(4)
        self.mu = np.full(4, mu_map.mu_base)
        four = lambda x: np.broadcast_to(np.asarray(x, float), (4,)).copy()
        self.Jw, self.w0, self.tau_bc = four(pp.Jw), four(pp.w_noload), four(pp.tau_bc)
        self.tau_bs = None if pp.tau_bs is None else four(pp.tau_bs)
        self.pwm_buf = None          # ritardo puro (coda di campioni)

    def ground_force(self):
        """Attrito al suolo del modello v5 ('rulli'): forza generalizzata (Fy, Mz) che si oppone al moto."""
        mr, mrc, ms, msc, eps = self.pp.ground_v5
        load = self.pp.M * G
        vy, wz = self.v[1], self.v[2]
        sl = vy + wz * self.p[:, 0]                         # velocita' laterale dei contatti
        f = load / 4 * (mr * sl + mrc * np.tanh(sl / eps))
        return f.sum(), f @ self.p[:, 0] + load * (ms * wz + msc * np.tanh(wz / eps))

    def step(self, pwm, dt):
        if self.pp.pwm_delay > 0:
            n = max(int(round(self.pp.pwm_delay / dt)), 1)
            if self.pwm_buf is None:
                self.pwm_buf = [np.zeros(4)] * n
            self.pwm_buf.append(np.asarray(pwm, float))
            pwm = self.pwm_buf.pop(0)
        pp, p = self.pp, self.p
        c, s = np.cos(self.pose[2]), np.sin(self.pose[2])
        R = np.array([[c, -s], [s, c]])
        self.mu = self.mu_map(self.pose[:2] + p @ R.T)

        vx, vy, wz = self.v
        vc = np.column_stack([vx - wz * p[:, 1], vy + wz * p[:, 0]])
        s_par = np.sum(vc * self.d, axis=1) - self.omega * pp.r / SQ2
        v_perp = np.sum(vc * self.dperp, axis=1)
        a_s = np.abs(s_par)
        mu_eff = self.mu * (pp.mu_kin_ratio + (1 - pp.mu_kin_ratio) * np.exp(-(a_s / pp.v_str) ** 2))
        F = -mu_eff * self.N * np.tanh(s_par / pp.v_s)
        Fp = -pp.c_roller * v_perp
        Fw = F[:, None] * self.d + Fp[:, None] * self.dperp     # 4x2 forze sul corpo
        Fx, Fy = Fw.sum(axis=0)
        Mz = np.sum(p[:, 0] * Fw[:, 1] - p[:, 1] * Fw[:, 0])
        B = pp.B_body

        tau_m = pp.a_pwm * pwm - (pp.a_pwm / self.w0) * self.omega
        if self.tau_bs is None:
            tau_b = self.tau_bc * np.tanh(self.omega / 0.5) + pp.b_bv * self.omega
        else:                     # picco statico (Karnopp regolarizzato) + Coulomb
            peak = self.tau_bc + (self.tau_bs - self.tau_bc) * np.exp(-(self.omega / pp.w_s) ** 2)
            tau_b = peak * np.tanh(self.omega / 0.02) + pp.b_bv * self.omega
        domega = (tau_m - tau_b - pp.r * F / SQ2) / self.Jw
        Fyg, Mzg = self.ground_force() if pp.ground_v5 is not None else (0.0, 0.0)
        dv = np.array([(Fx - B[0] * vx) / pp.M + wz * vy,
                       (Fy - B[1] * vy - Fyg) / pp.M - wz * vx,
                       (Mz - B[2] * wz - Mzg) / pp.J])
        # Eulero semi-implicito
        self.omega = self.omega + dt * domega
        self.phi = self.phi + dt * self.omega
        self.tau_g = pp.r * F / SQ2
        self.v = self.v + dt * dv
        vxw = c * self.v[0] - s * self.v[1]
        vyw = s * self.v[0] + c * self.v[1]
        self.pose = self.pose + dt * np.array([vxw, vyw, self.v[2]])
        self.slip = s_par
        self.acc = dv


# ============================================================================
# Scenario e simulazione
# ============================================================================

def default_command(t):
    """cmd_vel nel corpo [vx, vy, wz].
    0-8 s: manovre avanti/indietro, laterali e rotazione sulla zona scivolosa;
    8-13 s: uscita sul pavimento buono; 13-21 s: stesse manovre sul buono
    (con buco di stima a 15.3-15.9 s); poi stop.
    Velocita' entro i limiti dei motori (~0.6 m/s a PWM 0.9 a vuoto)."""
    seq = [(1.5, (0.4, 0.0, 0.0)), (1.5, (-0.4, 0.0, 0.0)),
           (1.5, (0.0, 0.3, 0.0)), (1.5, (0.0, -0.3, 0.0)),
           (1.0, (0.1, 0.0, 0.4)), (1.0, (0.1, 0.0, -0.4))]
    if t < 8.0:
        phase = t
    elif t < 13.0:
        return (0.4, 0.0, 0.0)
    elif t < 21.0:
        phase = t - 13.0
    else:
        return (0.0, 0.0, 0.0)
    for dur, v in seq:
        if phase < dur:
            return v
        phase -= dur
    return (0.0, 0.0, 0.0)


@dataclass
class Scenario:
    T: float = 23.0
    dt: float = 2e-4
    cmd: callable = default_command
    cmd_rate: float = 20.0
    cmd_gaps: list = field(default_factory=list)   # finestre senza cmd_vel
    seed: int = 0
    # anello esterno di posizionamento (gira al rate di cmd_vel):
    # cmd_vel = v_nom + K_pos * errore di posa (nel corpo), correzione saturata.
    # Il riferimento e' reso fattibile (come farebbe il planner) filtrando il
    # comando nominale con un rate limiter con i limiti nominali (a_cap, j_max).
    pos_loop: bool = True
    K_pos: tuple = (1.0, 1.0, 1.0)         # [1/s]
    corr_max: tuple = (0.4, 0.4, 1.0)      # [m/s, m/s, rad/s]
    pose_noise: tuple = (0.005, 0.005, 0.005)   # localizzazione [m, m, rad]
    prof_j_max: tuple = (2.0, 2.0, 4.0)         # jerk del profilo del planner


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def body_to_world(psi, v):
    c, s = np.cos(psi), np.sin(psi)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])


def make_profile(cmd, T, a_max, j_max, dsig=0.002):
    """Profilo del planner nel parametro di percorso sigma: comando nominale
    filtrato da un rate limiter (a_max, j_max) e integrato in una posa.
    Calcolato una volta su una griglia fine, cosi' la geometria del percorso
    e' la stessa per tutte le configurazioni, con o senza scalatura temporale."""
    n = int(np.ceil(T / dsig)) + 2
    sig = np.arange(n) * dsig
    v = np.zeros((n, 3)); pose = np.zeros((n, 3))
    vp, ap_ = np.zeros(3), np.zeros(3)
    for i in range(1, n):
        vp, ap_ = limit_ref(vp, ap_, np.asarray(cmd(sig[i - 1]), float), dsig, a_max, j_max)
        v[i] = vp
        pose[i] = pose[i - 1] + dsig * body_to_world(pose[i - 1, 2], vp)
    return sig, v, pose


def _interp_rows(x, xp, fp):
    return np.array([np.interp(x, xp, fp[:, k]) for k in range(fp.shape[1])])


def simulate(mode: Mode, pp=None, cp=None, ep=None, mu_map=None, sc=None, hw=None, link=None):
    pp = pp or PlantParams(); cp = cp or CtrlParams()
    ep = ep or EstimatorParams(); mu_map = mu_map or MuMap(); sc = sc or Scenario()
    hw = hw or HwParams(); link = link or LinkParams()
    if mode.cp_overrides:
        cp = dataclasses.replace(cp, **mode.cp_overrides)
    rng = np.random.default_rng(sc.seed)
    plant = Plant(pp, mu_map)
    ctrl = Controller(cp, mode)            # usato anche per a_nom del profilo
    fw = FirmwareController(cp, hw, mode.fw_timing) if mode.kind == "firmware" else None
    enc = Encoders(hw)
    filt = Butter2(hw.filt_fs, hw.filt_fc)

    n_steps = int(round(sc.T / sc.dt))
    k_wheel = int(round(cp.Ts_wheel / sc.dt))
    k_outer = int(round(cp.Ts / sc.dt))
    k_cmd = int(round(1.0 / (sc.cmd_rate * sc.dt)))
    k_est = int(round(1.0 / (ep.rate * sc.dt)))
    noise = np.array(ep.noise)
    in_gap = lambda t, gaps: any(a <= t < b for a, b in gaps)

    pending = []    # (t_arrivo, stamp, v)
    keys = ["t", "v_nom", "p_ref", "sigma", "v_target", "v_tgt_s", "v_ref", "v_true", "v_prop",
            "theta", "theta_w", "m_w", "kappa", "s", "m", "slipping", "est_age", "tau", "tau_g", "slip",
            "pose", "mu", "acc"]
    log = {k: [] for k in keys}
    pwm_cmd = np.zeros(4); pwm = np.zeros(4)
    t_pwm = 0.0
    t_fw = 0.0
    omega_f = np.zeros(4)
    p_ref = np.zeros(3)                       # posa di riferimento (mondo)
    dt_cmd = k_cmd * sc.dt
    K_pos, corr_max = np.array(sc.K_pos), np.array(sc.corr_max)
    pose_noise = np.array(sc.pose_noise)
    prof_sig, prof_v, prof_pose = make_profile(sc.cmd, sc.T, ctrl.a_nom, np.array(sc.prof_j_max))
    v_nom = np.zeros(3)
    sigma = 0.0
    sink = fw if fw is not None else ctrl
    up_q, down_q = [], []                      # code UDP (t_arrivo, dati)
    t_tel = 0.0
    omega_nuc = np.zeros(4)                    # omega disponibili sulla NUC
    pi_cmd = (np.zeros(4), np.zeros(4), 1.0)   # ultimo comando ricevuto dal Raspberry

    for k in range(n_steps):
        t = k * sc.dt
        # --- sensori
        if hw.enabled:
            enc.update(t, plant.phi)
            enc_vel = enc.vel
        else:
            enc_vel = plant.omega.copy()
        # --- generatore di riferimento + anello di posizione (lato host)
        if k % k_cmd == 0:
            s_out = ctrl.s if (fw is None and mode.time_scaling) else 1.0
            p_ref = _interp_rows(sigma, prof_sig, prof_pose)
            v_nom = s_out * _interp_rows(sigma, prof_sig, prof_v)
            if not in_gap(t, sc.cmd_gaps):
                if sc.pos_loop:
                    pose_m = plant.pose + pose_noise * rng.standard_normal(3)
                    e = p_ref - pose_m
                    e[2] = wrap(e[2])
                    c, sn = np.cos(pose_m[2]), np.sin(pose_m[2])
                    e_b = np.array([c * e[0] + sn * e[1], -sn * e[0] + c * e[1], e[2]])
                    sink.on_cmd(t, v_nom + np.clip(K_pos * e_b, -corr_max, corr_max))
                else:
                    sink.on_cmd(t, v_nom)
            p_ref_now = p_ref.copy()
            sigma += s_out * dt_cmd
        # --- controllore
        if fw is not None:
            if t + 1e-12 >= t_fw:
                for _ in range(fw.n_iter):
                    pwm_cmd = fw.step(enc_vel)
                t_fw += fw.period
            omega_f = fw.vf
        else:
            if k % k_est == 0 and not in_gap(t, ep.dropouts):
                pending.append((t + ep.delay, t, plant.v + noise * rng.standard_normal(3)))
            while pending and pending[0][0] <= t:
                _, stamp, v = pending.pop(0)
                ctrl.on_estimate(stamp, v)
            if k % k_wheel == 0:
                omega_f = filt(enc_vel) if hw.enabled else enc_vel
            if link.split:
                if t + 1e-12 >= t_tel:
                    up_q.append((t + link.lat_up, omega_f.copy()))
                    t_tel += link.telem_period
                while up_q and up_q[0][0] <= t + 1e-12:
                    omega_nuc = up_q.pop(0)[1]
            else:
                omega_nuc = omega_f
            if k % k_outer == 0:
                ctrl.outer_step(t, omega_nuc.copy())
                payload = (ctrl.tau_alloc.copy(), ctrl.omega_ref.copy(), ctrl.theta)
                if link.split:
                    down_q.append((t + link.lat_down, payload))
                else:
                    pi_cmd = payload
            while down_q and down_q[0][0] <= t + 1e-12:
                pi_cmd = down_q.pop(0)[1]
            if k % k_wheel == 0:
                pwm_cmd = ctrl.wheel_step(omega_f.copy(), pi_cmd)
        # --- log
        if k % k_outer == 0:
            log["t"].append(t); log["v_nom"].append(v_nom.copy()); log["p_ref"].append(p_ref_now)
            log["sigma"].append(sigma)
            if fw is None:
                d = ctrl.dbg
                for key in ["v_target", "v_ref", "v_prop", "theta", "theta_w", "m_w", "kappa", "s", "m",
                            "slipping", "est_age", "tau"]:
                    log[key].append(d[key])
                s_in = d["s"] if (mode.use_s and not mode.time_scaling) else 1.0
                log["v_tgt_s"].append(s_in * d["v_target"])
            else:
                log["v_target"].append(fw.buf.copy()); log["v_ref"].append(fw.cmd.copy())
                log["v_tgt_s"].append(fw.buf.copy())
                log["v_prop"].append(fw.H_pinv @ fw.vf)
                for key, val in [("theta", np.nan), ("kappa", np.nan), ("s", np.nan),
                                 ("m", np.nan), ("slipping", False), ("est_age", np.nan)]:
                    log[key].append(val)
                log["tau"].append(np.full(4, np.nan))
                log["theta_w"].append(np.full(4, np.nan)); log["m_w"].append(np.full(4, np.nan))
            log["v_true"].append(plant.v.copy()); log["slip"].append(plant.slip.copy())
            log["tau_g"].append(plant.tau_g.copy())
            log["pose"].append(plant.pose.copy()); log["mu"].append(plant.mu.copy())
            log["acc"].append(getattr(plant, "acc", np.zeros(3)).copy())
        # --- attuatore: softPwm campiona il duty all'inizio di ogni periodo
        if hw.enabled:
            if t + 1e-12 >= t_pwm:
                pwm = np.trunc(pwm_cmd / hw.pwm_res) * hw.pwm_res
                t_pwm += hw.pwm_period
        else:
            pwm = pwm_cmd
        plant.step(pwm, sc.dt)

    out = {k: np.asarray(v) for k, v in log.items()}
    out["mode"] = mode
    out["ctrl"] = ctrl
    out["mu_base"] = mu_map.mu_base
    return out


def ideal_pose(t, v_body):
    """Integra una velocita' di corpo nel mondo (per la deviazione di traiettoria)."""
    pose = np.zeros((len(t), 3))
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        x, y, psi = pose[i - 1]
        vx, vy, wz = v_body[i - 1]
        pose[i] = [x + dt * (np.cos(psi) * vx - np.sin(psi) * vy),
                   y + dt * (np.sin(psi) * vx + np.cos(psi) * vy),
                   psi + dt * wz]
    return pose


def path_errors(pose, p_ref, win=400, dt=0.01, c_time=0.1):
    """Errore geometrico rispetto al percorso di riferimento (indipendente dal
    tempo): distanza dal punto piu' vicino del percorso e errore di
    orientamento in quel punto. La ricerca e' limitata a +-win campioni
    attorno all'indice corrente; dove il percorso si incrocia o si
    sovrappone (avanti/indietro, rotazioni) una piccola penalita' sullo
    scarto temporale, c_time [m/s] (1 s ~ 10 cm), sceglie il tratto
    coerente nel tempo."""
    P = p_ref[:, :2]
    A = P[:-1]; D = P[1:] - P[:-1]
    L2 = np.maximum(np.sum(D ** 2, axis=1), 1e-12)
    n = len(pose)
    dist = np.zeros(n); head = np.zeros(n)
    for i in range(n):
        j0, j1 = max(0, i - win), min(len(A), i + win + 1)
        x = pose[i, :2]
        u = np.clip(np.sum((x - A[j0:j1]) * D[j0:j1], axis=1) / L2[j0:j1], 0.0, 1.0)
        q = A[j0:j1] + u[:, None] * D[j0:j1]
        dd = np.sum((x - q) ** 2, axis=1)
        cost = dd + (c_time * dt * (np.arange(j0, j1) - i)) ** 2
        j = int(np.argmin(cost))
        dist[i] = np.sqrt(dd[j])
        psi_r = p_ref[j0 + j, 2] + u[j] * wrap(p_ref[j0 + j + 1, 2] - p_ref[j0 + j, 2])
        head[i] = wrap(pose[i, 2] - psi_r)
    return dist, head


def metrics(r, cp=None, t_good=13.0):
    cp = cp or CtrlParams()
    W = np.array(cp.W)
    t = r["t"]
    e_ref = (r["v_true"] - r["v_ref"]) * W
    e_nom = (r["v_true"] - r["v_nom"]) * W
    e_ts = (r["v_true"] - r["v_tgt_s"]) * W     # rispetto a quanto l'anello interno deve inseguire
    ideal = r["p_ref"]
    dev = np.linalg.norm(r["pose"][:, :2] - ideal[:, :2], axis=1)
    gd, gh = path_errors(r["pose"], ideal)
    slip_abs = np.abs(r["slip"])
    on_patch = np.any(r["mu"] < r["mu_base"] - 1e-9, axis=1)
    good = (~on_patch) & (t >= t_good)
    rms = lambda x: float(np.sqrt(np.mean(x ** 2))) if x.size else np.nan
    mean = lambda x: float(np.mean(x)) if x.size else np.nan
    mx = lambda x: float(np.max(x)) if x.size else np.nan
    kappa = r["kappa"]
    return {
        "slip medio, scivoloso [m/s]": mean(slip_abs[on_patch]),
        "slip max, scivoloso [m/s]": mx(slip_abs[on_patch]),
        "slip medio, buono [m/s]": mean(slip_abs[good]),
        "rms err vel vs v_ref [m/s]": rms(np.linalg.norm(e_ref, axis=1)),
        "rms err vel vs nominale [m/s]": rms(np.linalg.norm(e_nom, axis=1)),
        "rms err vel vs nominale, buono [m/s]": rms(np.linalg.norm(e_nom[good], axis=1)),
        "rms err vel vs target scalato [m/s]": rms(np.linalg.norm(e_ts, axis=1)),
        "rms err vel vs target scalato, buono [m/s]": rms(np.linalg.norm(e_ts[good], axis=1)),
        "rms err vel vs target scalato, scivoloso [m/s]": rms(np.linalg.norm(e_ts[on_patch], axis=1)),
        "errore path RMS [m]": rms(gd),
        "errore path max [m]": float(np.max(gd)),
        "errore path RMS, scivoloso [m]": rms(gd[on_patch]),
        "errore path RMS, buono [m]": rms(gd[good]),
        "errore orient. path RMS [deg]": float(np.degrees(rms(gh))),
        "errore orient. path max [deg]": float(np.degrees(np.max(np.abs(gh)))),
        "dev. temporale posizione max [m]": float(np.max(dev)),
        "dev. posizione finale [m]": float(dev[-1]),
        "ritardo sul percorso [s]": float(t[-1] + (t[1] - t[0]) - r["sigma"][-1]),
        "frazione kappa<1": float(np.mean(kappa < 0.999)) if np.all(np.isfinite(kappa)) else np.nan,
        "allarme slittamento, buono [frazione]": mean(r["slipping"][good]),
        "acc. lin. max [m/s^2]": float(np.max(np.linalg.norm(r["acc"][:, :2], axis=1))),
    }


# ============================================================================
# Grafici
# ============================================================================

def plot(results, mu_map, outdir: Path, show=False):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    outdir.mkdir(parents=True, exist_ok=True)
    labels = ["vx [m/s]", "vy [m/s]", "wz [rad/s]"]

    fig, ax = plt.subplots(4, 2, figsize=(14, 13), sharex=True)
    r0 = results[0]
    for j in range(3):
        a = ax[j, 0]
        a.plot(r0["t"], r0["v_nom"][:, j], "k--", lw=1, label="profilo nominale")
        for r in results:
            l, = a.plot(r["t"], r["v_true"][:, j], lw=1.2, label=r["mode"].name)
            a.plot(r["t"], r["v_ref"][:, j], ":", color=l.get_color(), lw=1)
        a.set_ylabel(labels[j]); a.grid(alpha=0.3)
    ax[0, 0].legend(fontsize=7, loc="upper right")
    ax[0, 0].set_title("velocita' vera (continua) e v_ref (punteggiata)")

    a = ax[3, 0]
    for r in results:
        a.plot(r["t"], np.mean(np.abs(r["slip"]), axis=1), lw=1, label=r["mode"].name)
    a.set_ylabel("|slip| medio ruote [m/s]"); a.grid(alpha=0.3); a.set_xlabel("t [s]")

    for r in results:
        ax[0, 1].plot(r["t"], r["theta"], lw=1.2, label=r["mode"].name)
        ax[1, 1].plot(r["t"], r["kappa"], lw=1)
        ax[2, 1].plot(r["t"], r["m"], lw=1)
    ax[0, 1].set_ylabel("theta"); ax[0, 1].legend(fontsize=7)
    ax[1, 1].set_ylabel("kappa")
    cp = CtrlParams()
    ax[2, 1].axhline(cp.m_on, color="r", ls="--", lw=0.8)
    ax[2, 1].axhline(cp.m_off, color="g", ls="--", lw=0.8)
    ax[2, 1].set_ylabel("m filtrato [m/s]")
    a = ax[3, 1]
    for r in results:
        a.plot(r["t"], np.mean(r["mu"], axis=1), lw=1)
    a.plot(r0["t"], np.minimum(r0["est_age"], 1.0), "k", lw=1, label="eta' stima [s]")
    a.set_ylabel("mu medio sotto le ruote")
    a.set_xlabel("t [s]"); a.legend(fontsize=7)
    for a in ax[:, 1]:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(outdir / "confronto_tempo.png", dpi=120)

    fig2, a = plt.subplots(figsize=(8, 7))
    for x0, x1, y0, y1, m in mu_map.patches:
        a.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="lightblue", alpha=0.5,
                              label=f"mu={m}"))
    ideal = r0["p_ref"]
    a.plot(ideal[:, 0], ideal[:, 1], "k--", lw=1, label="riferimento di posa")
    for r in results:
        a.plot(r["pose"][:, 0], r["pose"][:, 1], lw=1.3, label=r["mode"].name)
    allxy = np.vstack([r["pose"][:, :2] for r in results] + [ideal[:, :2]])
    a.set_xlim(allxy[:, 0].min() - 0.3, allxy[:, 0].max() + 0.3)
    a.set_ylim(allxy[:, 1].min() - 0.3, allxy[:, 1].max() + 0.3)
    a.set_aspect("equal"); a.grid(alpha=0.3); a.legend(fontsize=8)
    a.set_xlabel("x [m]"); a.set_ylabel("y [m]"); a.set_title("traiettoria nel mondo")
    fig2.tight_layout()
    fig2.savefig(outdir / "traiettoria.png", dpi=120)

    fig3, ax3 = plt.subplots(len(results), 1, figsize=(10, 2.4 * len(results)), sharex=True,
                             squeeze=False)
    for a, r in zip(ax3[:, 0], results):
        a.plot(r["t"], r["tau_g"], lw=0.9)
        if np.all(np.isfinite(r["theta"])):
            lim = r["ctrl"].tau_max0
            for i in range(4):
                a.plot(r["t"], r["theta_w"][:, i] * lim, "--", color=f"C{i}", lw=0.8)
                a.plot(r["t"], -r["theta_w"][:, i] * lim, "--", color=f"C{i}", lw=0.8)
        a.set_ylabel("tau a terra [Nm]"); a.set_title(r["mode"].name, fontsize=9); a.grid(alpha=0.3)
    ax3[0, 0].legend(list(WHEELS) + ["±theta·tau_max0"], fontsize=7, ncol=5)
    ax3[-1, 0].set_xlabel("t [s]")
    fig3.tight_layout()
    fig3.savefig(outdir / "coppie.png", dpi=120)

    fig4, ax4 = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    for r in results:
        gd, gh = path_errors(r["pose"], r["p_ref"])
        ax4[0].plot(r["t"], 100 * gd, lw=1, label=r["mode"].name)
        ax4[1].plot(r["t"], np.degrees(gh), lw=1)
    on = np.any(r0["mu"] < r0["mu_base"] - 1e-9, axis=1)
    for a in ax4:
        a.fill_between(r0["t"], 0, 1, where=on, transform=a.get_xaxis_transform(),
                       color="lightblue", alpha=0.4, lw=0)
        a.grid(alpha=0.3)
    ax4[0].set_ylabel("distanza dal percorso [cm]"); ax4[0].legend(fontsize=7)
    ax4[1].set_ylabel("errore di orientamento [deg]"); ax4[1].set_xlabel("t [s]")
    ax4[0].set_title("errori geometrici sul percorso (azzurro: zona scivolosa, 1a config.)")
    fig4.tight_layout()
    fig4.savefig(outdir / "errore_path.png", dpi=120)

    if show:
        plt.show()


# ============================================================================

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--modes", default="fw,clip,full,full_s,full_ts",
                    help="configurazioni separate da virgola (vedi --list)")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--T", type=float, default=23.0, help="durata [s]")
    ap.add_argument("--out", default="mecanum_sim_out", help="cartella dei grafici")
    ap.add_argument("--wheel-mu", default=None,
                    help="una sola ruota con aderenza ridotta per tutta la prova, es. FL:0.1 (toglie la zona scivolosa)")
    ap.add_argument("--mu-patch", type=float, default=None,
                    help="mu della zona scivolosa (default 0.10; 0.6 = niente zona)")
    ap.add_argument("--no-pos-loop", action="store_true",
                    help="senza anello di posizione: cmd_vel nominale diretto")
    ap.add_argument("--no-hw", action="store_true",
                    help="sensori/attuatori ideali (niente encoder quantizzati, softPwm, filtro)")
    ap.add_argument("--no-split", action="store_true",
                    help="tutto su un calcolatore (niente latenza NUC <-> Raspberry)")
    ap.add_argument("--plant", choices=("ipotizzato", "v5"), default="ipotizzato",
                    help="impianto e modello del controllore: valori ipotizzati del 4/12 o modello v5 identificato")
    ap.add_argument("--wc", default=None, help="banda del PI di corpo [rad/s], uno o tre valori (es. 3 o 3,3,4)")
    ap.add_argument("--kw", type=float, default=None, help="guadagno P di ruota [N m/(rad/s)]")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    if args.list:
        for k, m in MODES.items():
            print(f"{k:8s} {m.name}")
        return

    over = {}
    if args.wc:
        w = [float(x) for x in args.wc.split(",")]
        over["wc"] = tuple(w * 3 if len(w) == 1 else w)
    if args.kw is not None:
        over["Kw"] = args.kw
    pp = plant_v5() if args.plant == "v5" else PlantParams()
    cp = ctrl_v5(**over) if args.plant == "v5" else CtrlParams(**over)
    ctrl0 = Controller(cp, MODES["full"])
    print("H =\n", np.round(ctrl0.kin.H, 3))
    print("nullo di H^T  n =", np.round(ctrl0.kin.n, 3))
    print(f"tau_max0 = {ctrl0.tau_max0:.3f} Nm, F_asse = {np.round(ctrl0.F_axis, 2)}, "
          f"a_max nominali = {np.round(ctrl0.a_nom, 2)}\n")

    mu_map = MuMap()
    if args.wheel_mu:
        i, f = args.wheel_mu.split(":")
        ws = [1.0] * 4; ws[WHEELS.index(i) if i in WHEELS else int(i)] = float(f)
        mu_map.wheel_scale = tuple(ws); mu_map.patches = []
    if args.mu_patch is not None:
        mu_map.patches = [pt[:4] + (args.mu_patch,) for pt in mu_map.patches]
    sc = Scenario(T=args.T, pos_loop=not args.no_pos_loop)
    hw = HwParams(enabled=not args.no_hw)
    link = LinkParams(split=not args.no_split)
    results = []
    keys = [k.strip() for k in args.modes.split(",")]
    for key in keys:
        mode = MODES[key]
        print(f"simulazione: {key:8s} {mode.name} ...", flush=True)
        results.append(simulate(mode, pp=pp, cp=cp, mu_map=mu_map, sc=sc, hw=hw, link=link))

    mets = [metrics(r, cp) for r in results]
    names = keys
    w = max(len(k) for k in mets[0])
    cw = 10
    print("\n" + " " * w + "".join(f"{n:>{cw}}" for n in names))
    for k in mets[0]:
        print(f"{k:<{w}}" + "".join(f"{m[k]:>{cw}.3f}" for m in mets))

    if not args.no_plot:
        out = Path(args.out)
        plot(results, mu_map, out, show=args.show)
        print(f"\ngrafici in {out.resolve()}/")


if __name__ == "__main__":
    main()
