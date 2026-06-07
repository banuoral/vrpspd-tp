"""
main.py  —  VRPSPD-TP Ana Deney Yürütücüsü
===========================================
Müşteri Öncelikli, Maksimum Rota Süresi Kısıtlı
Eşzamanlı Teslimat ve Toplama İçeren Araç Rotalama Problemi

Yazar  : Banu ORAL (N25223484)
Ders   : EMU676, Hacettepe Üniversitesi, 2025-2026 Bahar
GitHub : https://github.com/banuoral/vrpspd-tp

Kullanım örnekleri:
  python main.py --mode full                          # n=5,10,15,20,50,100,150,200 (8 boyut, 5 tekrar)
  python main.py --mode full --sizes 5 10 15 20 50   # seçili boyutlar
  python main.py --mode single --n 5 --seed 0        # tekil instance detayı
  python main.py --mode sensitivity --n 50           # α duyarlılık analizi
  python main.py --mode gurobi_only --sizes 5 10 15 20  # yalnızca Gurobi (n≤20)
"""

import argparse
import json
import logging
import math
import os
import sys
import time
from pathlib import Path

# Modül yolu
sys.path.insert(0, str(Path(__file__).parent))

from src.model import (
    generate_instance, ils, solve_gurobi,
    eval_solution, eval_route, format_solution, greedy_init
)
from config.settings import (
    ILS_N_REPS, ILS_MAX_ITER, ILS_NO_IMP_LIM,
    VEHICLE_CAPACITY, T_MAX, ALPHA,
    GUROBI_TIME_LIMIT, GUROBI_MIP_GAP,
    RESULTS_DIR, LOG_DIR, ALL_SIZES, SMALL_SIZES, LIGHT_THRESHOLD
)

# ── Loglama ───────────────────────────────────────────────────────────────────
os.makedirs(LOG_DIR, exist_ok=True)
os.makedirs(RESULTS_DIR, exist_ok=True)

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
    handlers=[
        logging.StreamHandler(sys.stdout),
        logging.FileHandler(
            os.path.join(LOG_DIR, "experiment.log"),
            mode="w", encoding="utf-8"
        ),
    ]
)
log = logging.getLogger("main")


# ── Yardımcı fonksiyonlar ─────────────────────────────────────────────────────

def stats(vals):
    """Temel istatistikler: ortalama, std, min, max."""
    n = len(vals)
    if n == 0:
        return {"mean": 0, "std": 0, "min": 0, "max": 0, "n": 0}
    m = sum(vals) / n
    s = math.sqrt(sum((v - m) ** 2 for v in vals) / n)
    return {"mean": m, "std": s, "min": min(vals), "max": max(vals), "n": n}


def confidence_interval_95(mean, std, n):
    """%95 güven aralığı: ortalama ± 1.96·std/√n."""
    margin = 1.96 * std / math.sqrt(n) if n > 1 else 0.0
    return mean - margin, mean + margin


def gap_pct(ils_z, bks):
    """GAP(%) = 100·(ILS - BKS)/BKS."""
    if bks is None or bks < 1e-9:
        return None
    return 100.0 * (ils_z - bks) / bks


def save_json(data, filename):
    path = os.path.join(RESULTS_DIR, filename)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    log.info(f"Kaydedildi → {path}")


def print_header():
    print(f"\n{'='*90}")
    print(f"{'n':>5} | {'Tohum':>5} | {'Z₀':>10} | {'Z*':>10} | "
          f"{'İyi%':>6} | {'CPU(s)':>8} | {'GAP%':>7}")
    print(f"{'-'*90}")


def print_row(n, seed, z0, z_ils, bks_v, cpu):
    impr = 100 * (z0 - z_ils) / z0 if z0 > 0 else 0.0
    g = gap_pct(z_ils, bks_v)
    g_str = f"{g:.2f}%" if g is not None else "   —  "
    print(f"{n:>5} | {seed:>5} | {z0:>10.3f} | {z_ils:>10.3f} | "
          f"{impr:>5.1f}% | {cpu:>8.4f} | {g_str:>7}")


# ── Deney 1: Tam Deney (Tablo 8 — tüm boyutlar) ──────────────────────────────

def run_full(sizes=None):
    """
    Kapsamlı hesapsal çalışma.

    Her boyut için ILS_N_REPS (=5) bağımsız tekrar.
    n ≤ 20: Gurobi GAP hesaplaması da yapılır.
    n ≥ LIGHT_THRESHOLD: hafif yerel arama kullanılır.

    Çıktı: results/full_results.json
    """
    if sizes is None:
        sizes = ALL_SIZES  # 8 boyut: [5, 10, 15, 20, 50, 100, 150, 200]

    all_results = {}
    print(f"\nTam Deney — Boyutlar: {sizes} | Her biri {ILS_N_REPS} tekrar")
    print(f"ILS: max_iter={ILS_MAX_ITER}, no_imp_lim={ILS_NO_IMP_LIM}, α={ALPHA}\n")

    for n in sizes:
        log.info(f"{'='*60}\nn={n} başlıyor\n{'='*60}")
        light = (n >= LIGHT_THRESHOLD)
        recs = []
        print_header()

        for seed in range(ILS_N_REPS):
            inst = generate_instance(n, VEHICLE_CAPACITY, T_MAX, ALPHA, seed=seed)
            ir = greedy_init(inst)
            _, z0 = eval_solution(ir, inst)

            t0 = time.time()
            routes, obj, hist = ils(
                inst,
                max_iter=ILS_MAX_ITER,
                no_imp_lim=ILS_NO_IMP_LIM,
                seed=seed,
                light=light
            )
            cpu = time.time() - t0

            feas, _ = eval_solution(routes, inst)
            improvement = 100 * (z0 - obj) / z0 if z0 > 0 else 0.0

            recs.append({
                "seed": seed,
                "z0": round(z0, 3),
                "z_ils": round(obj, 3),
                "cpu": round(cpu, 4),
                "iters": len(hist),
                "feasible": feas,
                "improvement_pct": round(improvement, 2),
                "history": hist[:20]  # ilk 20 iterasyon kaydedilir
            })
            log.info(f"n={n} seed={seed}: Z*={obj:.3f} İyi={improvement:.1f}% CPU={cpu:.4f}s")

        bks_v = min(r["z_ils"] for r in recs)
        for r in recs:
            g = gap_pct(r["z_ils"], bks_v)
            r["bks"] = round(bks_v, 3)
            r["gap_pct"] = round(g, 4) if g is not None else 0.0
            print_row(n, r["seed"] + 1, r["z0"], r["z_ils"], bks_v, r["cpu"])

        # İstatistiksel analiz (Tablo 9)
        s_obj = stats([r["z_ils"] for r in recs])
        s_cpu = stats([r["cpu"] for r in recs])
        s_impr = stats([r["improvement_pct"] for r in recs])
        cov = (s_obj["std"] / s_obj["mean"] * 100) if s_obj["mean"] > 0 else 0.0
        ci_lo, ci_hi = confidence_interval_95(s_obj["mean"], s_obj["std"], ILS_N_REPS)

        print(f"\n  n={n}: Z*={s_obj['mean']:.3f} ± {s_obj['std']:.3f}  "
              f"CoV={cov:.2f}%  "
              f"%95 GA=[{ci_lo:.2f}, {ci_hi:.2f}]  "
              f"CPU={s_cpu['mean']:.4f}s  İyi={s_impr['mean']:.1f}%\n")

        # Gurobi doğrulaması (yalnızca küçük örnekler, n ≤ 20)
        gurobi_result = None
        if n in SMALL_SIZES:
            log.info(f"n={n} için Gurobi çalışıyor (seed=0)...")
            inst0 = generate_instance(n, VEHICLE_CAPACITY, T_MAX, ALPHA, seed=0)
            g_obj, _, g_gap, g_status = solve_gurobi(
                inst0, time_limit=GUROBI_TIME_LIMIT,
                mip_gap=GUROBI_MIP_GAP, verbose=False
            )
            if g_obj is not None:
                ils_gap = gap_pct(recs[0]["z_ils"], g_obj)
                gurobi_result = {
                    "obj": round(g_obj, 3),
                    "mip_gap_pct": round(g_gap, 4),
                    "status": g_status,
                    "ils_gap_pct": round(ils_gap, 2) if ils_gap else None
                }
                print(f"  Gurobi: Z={g_obj:.3f}  MIPGap={g_gap:.4f}%  "
                      f"{g_status}  ILS-GAP={ils_gap:.2f}%")
            else:
                gurobi_result = {"status": g_status}

        all_results[str(n)] = {
            "n": n,
            "light_mode": light,
            "recs": recs,
            "bks": round(bks_v, 3),
            "stats_obj": s_obj,
            "stats_cpu": s_cpu,
            "stats_impr": s_impr,
            "cov_pct": round(cov, 2),
            "ci_95": [round(ci_lo, 3), round(ci_hi, 3)],
            "gurobi": gurobi_result
        }

    save_json(all_results, "full_results.json")
    _print_summary_table(all_results)
    return all_results


def _print_summary_table(results):
    """Rapor Tablo 8 formatında özet."""
    print(f"\n{'='*80}")
    print("ÖZET — Kapsamlı Hesapsal Sonuçlar (Tablo 8)")
    print(f"{'n':>5} | {'Ort. Z*':>10} | {'Std':>7} | {'En İyi':>10} | "
          f"{'CPU(s)':>8} | {'CoV%':>5} | {'GAP%':>6}")
    print(f"{'-'*80}")
    for ns, v in results.items():
        s = v["stats_obj"]
        cov = v.get("cov_pct", 0.0)
        bks = v["bks"]
        cpu_mean = v["stats_cpu"]["mean"]
        g_gap = (v["gurobi"]["ils_gap_pct"]
                 if v.get("gurobi") and v["gurobi"].get("ils_gap_pct") is not None
                 else "—")
        print(f"{ns:>5} | {s['mean']:>10.2f} | {s['std']:>7.2f} | "
              f"{bks:>10.2f} | {cpu_mean:>8.2f} | {cov:>5.2f} | {str(g_gap):>6}")
    print(f"{'='*80}\n")


# ── Deney 2: α Duyarlılık Analizi (Tablo 10) ─────────────────────────────────

def run_sensitivity(n=50, alphas=None):
    """
    α parametresi duyarlılık analizi — rapor Bölüm 4.6.

    α=0: saf mesafe minimizasyonu (standart VRPSPD-T)
    α→∞: tam öncelik odaklı

    Çıktı: results/sensitivity_alpha.json
    """
    if alphas is None:
        alphas = [0.0, 0.2, 0.5, 1.0, 2.0, 5.0]  # Tablo 10 değerleri

    results = []
    log.info(f"α duyarlılık analizi: n={n}, α={alphas}")
    print(f"\nα Duyarlılık Analizi — n={n} (3 tekrar/α)")
    print(f"\n{'α':>6} | {'Ort. Z*':>10} | {'Seyahat Maliyeti':>17} | {'Öncelik Cezası':>15}")
    print("-" * 58)

    for alpha in alphas:
        objs = []
        dist_parts = []
        prio_parts = []

        for rep in range(3):
            inst = generate_instance(n, VEHICLE_CAPACITY, T_MAX, alpha, seed=rep)
            light = (n >= LIGHT_THRESHOLD)
            routes, obj, _ = ils(
                inst, max_iter=ILS_MAX_ITER, no_imp_lim=ILS_NO_IMP_LIM,
                seed=rep, light=light
            )
            objs.append(obj)
            total_dist = total_prio = 0.0
            for r in routes:
                _, d, p, _ = eval_route(r, inst)
                total_dist += d
                total_prio += p
            dist_parts.append(total_dist)
            prio_parts.append(total_prio * alpha)

        m_obj = sum(objs) / 3
        m_d = sum(dist_parts) / 3
        m_p = sum(prio_parts) / 3

        print(f"{alpha:>6.1f} | {m_obj:>10.3f} | {m_d:>17.3f} | {m_p:>15.3f}")
        results.append({
            "alpha": alpha,
            "mean_Z": round(m_obj, 3),
            "mean_dist": round(m_d, 3),
            "mean_prio_penalty": round(m_p, 3)
        })

    save_json(results, f"sensitivity_alpha_n{n}.json")
    return results


# ── Deney 3: Tekil Instance Detayı ───────────────────────────────────────────

def run_single(n=5, seed=0):
    """
    Tek instance için detaylı ILS + Gurobi karşılaştırması.
    Rapordaki Instance 1 (n=5) ve Instance 4 (n=20) detaylarını üretir.
    """
    inst = generate_instance(n, VEHICLE_CAPACITY, T_MAX, ALPHA, seed=seed)
    light = (n >= LIGHT_THRESHOLD)
    log.info(f"Tekil instance: n={n} seed={seed}")

    ir = greedy_init(inst)
    _, z0 = eval_solution(ir, inst)

    t0 = time.time()
    routes, obj, hist = ils(
        inst, max_iter=ILS_MAX_ITER, no_imp_lim=ILS_NO_IMP_LIM,
        seed=seed, verbose=True, light=light
    )
    cpu = time.time() - t0
    feas, _ = eval_solution(routes, inst)
    improvement = 100 * (z0 - obj) / z0 if z0 > 0 else 0.0

    print(f"\n{'='*60}")
    print(format_solution(routes, inst))
    print(f"\nZ₀={z0:.4f}  Z*={obj:.4f}  CPU={cpu:.4f}s")
    print(f"İyileşme Oranı: {improvement:.1f}%  Toplam İterasyon: {len(hist)}")
    print(f"Uygun: {feas}")

    gurobi_data = None
    if n <= 20:
        print("\nGurobi çalışıyor (kesin çözüm referansı)...")
        g_obj, _, g_gap, g_status = solve_gurobi(
            inst, time_limit=GUROBI_TIME_LIMIT, verbose=False
        )
        if g_obj is not None:
            ils_gap = gap_pct(obj, g_obj)
            print(f"Gurobi: Z={g_obj:.4f}  MIPGap={g_gap:.4f}%  {g_status}")
            print(f"ILS GAP = {ils_gap:.2f}%")
            gurobi_data = {
                "obj": round(g_obj, 4),
                "mip_gap_pct": round(g_gap, 4),
                "status": g_status,
                "ils_gap_pct": round(ils_gap, 2)
            }

    rec = {
        "n": n, "seed": seed,
        "z0": round(z0, 4),
        "z_ils": round(obj, 4),
        "improvement_pct": round(improvement, 2),
        "cpu": round(cpu, 4),
        "iters": len(hist),
        "feasible": feas,
        "history": hist,
        "gurobi": gurobi_data
    }
    save_json(rec, f"single_n{n:03d}_s{seed:02d}.json")


# ── Deney 4: Yalnızca Gurobi ─────────────────────────────────────────────────

def run_gurobi_only(sizes=None):
    """
    Yalnızca Gurobi MILP çözümü — n ≤ 20 için referans.
    Her boyut sınıfının tüm tekrarlarını çözer.
    """
    if sizes is None:
        sizes = SMALL_SIZES
    for n in sizes:
        if n > 20:
            log.warning(f"n={n} > 20: Gurobi çok uzun sürebilir, atlanıyor.")
            continue
        print(f"\nn={n} Gurobi çözümleri ({ILS_N_REPS} tohum):")
        for seed in range(ILS_N_REPS):
            inst = generate_instance(n, VEHICLE_CAPACITY, T_MAX, ALPHA, seed=seed)
            t0 = time.time()
            obj, _, g_gap, status = solve_gurobi(
                inst, GUROBI_TIME_LIMIT, verbose=False
            )
            cpu = time.time() - t0
            obj_str = f"{obj:.3f}" if obj is not None else "None"
            print(f"  seed={seed}: Z={obj_str}  "
                  f"MIPGap={g_gap:.4f}%  {status}  CPU={cpu:.2f}s")


# ── CLI ───────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="VRPSPD-TP ILS + Gurobi Çözücü — EMU676 Final Projesi"
    )
    parser.add_argument(
        "--mode", default="full",
        choices=["full", "single", "sensitivity", "gurobi_only"],
        help=(
            "full: Tüm boyutlar (8 sınıf, 5 tekrar) | "
            "single: Tek instance detayı | "
            "sensitivity: α duyarlılık analizi | "
            "gurobi_only: Yalnızca Gurobi (n≤20)"
        )
    )
    parser.add_argument("--n", type=int, default=5,
                        help="Problem boyutu (--mode single/sensitivity için)")
    parser.add_argument("--seed", type=int, default=0,
                        help="Rastgele tohum (--mode single için)")
    parser.add_argument("--sizes", type=int, nargs="+", default=None,
                        help="Boyut listesi, ör: --sizes 5 10 20 50")
    args = parser.parse_args()

    log.info(f"VRPSPD-TP Başladı | Mod: {args.mode} | "
             f"Q={VEHICLE_CAPACITY} T_max={T_MAX} α={ALPHA} "
             f"max_iter={ILS_MAX_ITER} no_imp={ILS_NO_IMP_LIM}")

    if args.mode == "full":
        run_full(args.sizes)
    elif args.mode == "single":
        run_single(args.n, args.seed)
    elif args.mode == "sensitivity":
        run_sensitivity(args.n)
    elif args.mode == "gurobi_only":
        run_gurobi_only(args.sizes)

    log.info("Tamamlandı.")


if __name__ == "__main__":
    main()
