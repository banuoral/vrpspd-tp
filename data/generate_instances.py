"""
data/generate_instances.py
===========================
VRPSPD-TP test instance üreticisi.

Rapor Bölüm 4.1 parametrik dağılımlara göre tüm boyutlar için
5 bağımsız instance (seed 0-4) üretir ve instances.json olarak kaydeder.

Kullanım:
  python data/generate_instances.py               # tüm 8 boyut
  python data/generate_instances.py --sizes 5 10 20  # seçili boyutlar
  python data/generate_instances.py --small_only   # yalnızca n≤20
"""

import argparse
import json
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))
from src.model import generate_instance
from config.settings import ALL_SIZES, SMALL_SIZES, VEHICLE_CAPACITY, T_MAX, ALPHA, ILS_N_REPS


def instance_to_dict(inst) -> dict:
    """Instance nesnesini JSON-serileştirilebilir dict'e dönüştür."""
    return {
        "id": inst.id,
        "n": inst.n,
        "Q": inst.Q,
        "T_max": inst.T_max,
        "alpha": inst.alpha,
        "depot": {"x": inst.depot[0], "y": inst.depot[1]},
        "customers": [
            {
                "id": c.id,
                "x": round(c.x, 2),
                "y": round(c.y, 2),
                "delivery": round(c.delivery, 2),
                "pickup": round(c.pickup, 2),
                "service": round(c.service, 2),
                "weight": int(c.weight)
            }
            for c in inst.customers
        ]
    }


def generate_all_instances(sizes=None, n_reps=5, output_path="data/instances.json"):
    """
    Tüm boyut sınıfları için instance üret ve JSON'a kaydet.

    Rapor Tablo 4: n=5 için tam müşteri verisi açık olarak sunulur.
    Diğer boyutlar için yalnızca seed=0 instance'ı dosyaya kaydedilir
    (büyük boyutlar generate_instance() ile anında üretilir).
    """
    if sizes is None:
        sizes = SMALL_SIZES  # Varsayılan: yalnızca küçük örnekler (n≤20)

    instances = []
    print(f"Instance üretiliyor: n={sizes}, {n_reps} tohum per boyut")

    for n in sizes:
        for seed in range(n_reps):
            inst = generate_instance(n, VEHICLE_CAPACITY, T_MAX, ALPHA, seed=seed)
            instances.append(instance_to_dict(inst))
            print(f"  n={n:3d} seed={seed}: {inst.id} üretildi")

    os.makedirs(os.path.dirname(output_path) or ".", exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as f:
        json.dump({"instances": instances}, f, indent=2, ensure_ascii=False)

    print(f"\nToplam {len(instances)} instance kaydedildi → {output_path}")
    return instances


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="VRPSPD-TP Instance Üreticisi")
    parser.add_argument("--sizes", type=int, nargs="+", default=None)
    parser.add_argument("--small_only", action="store_true",
                        help="Yalnızca n≤20 örnekleri üret")
    parser.add_argument("--all", action="store_true",
                        help="Tüm 8 boyut (n=5..200) üret")
    parser.add_argument("--output", default="data/instances.json")
    args = parser.parse_args()

    if args.all:
        sizes = ALL_SIZES
    elif args.small_only:
        sizes = SMALL_SIZES
    elif args.sizes:
        sizes = args.sizes
    else:
        sizes = SMALL_SIZES  # varsayılan

    generate_all_instances(sizes=sizes, n_reps=ILS_N_REPS, output_path=args.output)
