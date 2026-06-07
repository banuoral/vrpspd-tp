"""
src/model.py  —  VRPSPD-TP Çözüm Motoru
=========================================
Müşteri Öncelikli, Maksimum Rota Süresi Kısıtlı
Eşzamanlı Teslimat ve Toplama İçeren Araç Rotalama Problemi

Yazar  : Banu ORAL (N25223484)
Ders   : EMU676 Taşımacılık ve Dağıtımda Optimizasyon Modelleri ve Algoritmaları
Dönem  : Hacettepe Üniversitesi, 2025-2026 Bahar

Referanslar:
  - Dethloff (2001): VRPSPD temel MILP formülasyonu
  - Keshvari Fard & Akbari (2013): VRPSPD-T (Tmax kısıtı) + benchmark dağılımları
  - Subramanian et al. (2010): ILS + Double-Bridge referans yaklaşımı
"""

import math
import random
import json
import logging
from dataclasses import dataclass, field
from typing import List, Tuple, Optional, Dict

logger = logging.getLogger("vrpspd_tp")
EPS = 1e-9


# ═══════════════════════════════════════════════════════════════════════════════
# Veri Yapıları
# ═══════════════════════════════════════════════════════════════════════════════

@dataclass
class Customer:
    """Tek müşteri: id, konum, talepler, hizmet süresi, öncelik ağırlığı (wj)."""
    id: int
    x: float
    y: float
    delivery: float   # dj: teslimat talebi
    pickup: float     # pj: toplama talebi
    service: float    # sj: hizmet süresi
    weight: float     # wj: öncelik ağırlığı ∈ {1, 2, 3}


@dataclass
class Instance:
    """
    VRPSPD-TP örneği.

    Parametreler (rapor Bölüm 2.2.2):
      Q      : araç kapasitesi
      T_max  : maksimum rota süresi
      alpha  : α — mesafe / öncelik cezası denge katsayısı
    """
    id: str
    n: int
    Q: float
    T_max: float
    alpha: float
    depot: Tuple[float, float]  # (35.5, 35.5) — ızgara merkezi
    customers: List[Customer]

    def dist(self, i: int, j: int) -> float:
        """Öklid mesafesi: düğüm 0 = depo, 1..n = müşteriler."""
        xi, yi = self.depot if i == 0 else (self.customers[i-1].x, self.customers[i-1].y)
        xj, yj = self.depot if j == 0 else (self.customers[j-1].x, self.customers[j-1].y)
        return math.hypot(xi - xj, yi - yj)

    def svc(self, node: int) -> float:
        """Hizmet süresi: depo için 0, müşteri için sj."""
        return 0.0 if node == 0 else self.customers[node-1].service


@dataclass
class Route:
    """Tek araç rotası (depo hariç sıralı müşteri listesi)."""
    nodes: List[int] = field(default_factory=list)

    def copy(self) -> "Route":
        return Route(nodes=self.nodes[:])

    def __len__(self) -> int:
        return len(self.nodes)

    def __bool__(self) -> bool:
        return bool(self.nodes)


# ═══════════════════════════════════════════════════════════════════════════════
# Değerlendirme Fonksiyonları
# ═══════════════════════════════════════════════════════════════════════════════

def eval_route(route: Route, inst: Instance):
    """
    Tek rotayı değerlendir.

    Dönüş: (uygun, seyahat_mesafesi, ağırlıklı_öncelik_toplam, varış_zamanları)

    Kontroller (rapor Kısıt 2.7 ve 2.8):
      • Anlık yük ∈ [0, Q]: teslimat azalır, toplama artar (VRPSPD dinamik yük)
      • Toplam süre (seyahat + hizmet) ≤ T_max
    """
    if not route.nodes:
        return True, 0.0, 0.0, {}

    seq = [0] + route.nodes + [0]
    t = dist = prio = 0.0
    arrivals: Dict[int, float] = {}

    # Araç depodan tam yüklü çıkar: tüm teslimatların toplamı
    load = sum(inst.customers[n-1].delivery for n in route.nodes)
    if load > inst.Q + EPS:
        return False, 0.0, 0.0, {}

    for s in range(1, len(seq)):
        i, j = seq[s-1], seq[s]
        arc = inst.dist(i, j)
        t += arc
        dist += arc

        if j == 0:  # depoya dönüş
            if t > inst.T_max + EPS:
                return False, 0.0, 0.0, {}
            break

        c = inst.customers[j-1]
        arrivals[j] = t  # aj: j müşterisine varış zamanı (rapor Kısıt 2.9)
        load = load - c.delivery + c.pickup  # dinamik yük güncellemesi

        if load < -EPS or load > inst.Q + EPS:
            return False, 0.0, 0.0, {}

        t += c.service  # hizmet süresi eklenir
        if t > inst.T_max + EPS:
            return False, 0.0, 0.0, {}

        prio += c.weight * arrivals[j]  # wj * aj (Kısıt 2.1 ikinci bileşen)

    return True, dist, prio, arrivals


def eval_solution(routes: List[Route], inst: Instance):
    """
    Tüm çözümü değerlendir.

    Amaç Fonksiyonu (rapor Denklem 2.1):
      Z = Σ Cij·xijk  +  α · Σ wj·aj

    Dönüş: (uygun:bool, Z:float)
    """
    total_dist = total_prio = 0.0
    for r in routes:
        feas, d, p, _ = eval_route(r, inst)
        if not feas:
            return False, float('inf')
        total_dist += d
        total_prio += p
    return True, total_dist + inst.alpha * total_prio


# ═══════════════════════════════════════════════════════════════════════════════
# Başlangıç Çözümü (Aşama 1)
# ═══════════════════════════════════════════════════════════════════════════════

def greedy_init(inst: Instance) -> List[Route]:
    """
    Açgözlü en-yakın-komşu başlangıç çözümü (rapor Bölüm 3.3.1).

    Sıralama: yüksek öncelikli müşteriler önce işlenir (wj azalan).
    Her atamada Q ve T_max kontrolü yapılır; ihlal durumunda yeni rota açılır.
    Karmaşıklık: O(n²).
    """
    unrouted = sorted(range(1, inst.n + 1),
                      key=lambda j: -inst.customers[j-1].weight)
    routes = []

    while unrouted:
        nodes: List[int] = []
        cur = 0
        t = 0.0

        while True:
            best_j, best_d = None, float('inf')
            for j in unrouted:
                c = inst.customers[j-1]
                arc = inst.dist(cur, j)
                # T_max fizibilite ön kontrolü
                if t + arc + c.service + inst.dist(j, 0) > inst.T_max + EPS:
                    continue
                # Kapasite ön kontrolü: ilk yük tüm teslimatlar
                trial = nodes + [j]
                load = sum(inst.customers[nn-1].delivery for nn in trial)
                if load > inst.Q + EPS:
                    continue
                # Dinamik yük doğrulaması
                ok = True
                for nn in trial:
                    pc = inst.customers[nn-1]
                    load = load - pc.delivery + pc.pickup
                    if load < -EPS or load > inst.Q + EPS:
                        ok = False
                        break
                if not ok:
                    continue
                if arc < best_d:
                    best_d = arc
                    best_j = j

            if best_j is None:
                break
            c = inst.customers[best_j-1]
            t += inst.dist(cur, best_j) + c.service
            nodes.append(best_j)
            unrouted.remove(best_j)
            cur = best_j

        if nodes:
            routes.append(Route(nodes=nodes))
        elif unrouted:
            # Zorunlu atama: kısıtları karşılayamasa bile tek müşteri rotası
            j = unrouted.pop(0)
            routes.append(Route(nodes=[j]))

    return routes


# ═══════════════════════════════════════════════════════════════════════════════
# Yerel Arama Operatörleri (Aşama 2)
# ═══════════════════════════════════════════════════════════════════════════════

def or_opt(routes: List[Route], inst: Instance, k: int = 1) -> List[Route]:
    """
    Or-opt(k) operatörü — ince ayar (fine-tuning) (rapor Bölüm 3.3.2).

    k ardışık müşteriden oluşan zincir kaynak rotadan çıkarılıp
    herhangi bir rotanın herhangi konumuna yeniden eklenir.
    Kabul kriteri: ilk iyileştirme (first improvement).
    Karmaşıklık: O(n³) en kötü durum.
    """
    routes = [r.copy() for r in routes]
    _, curr = eval_solution(routes, inst)
    improved = True

    while improved:
        improved = False
        for ri in range(len(routes)):
            if len(routes[ri]) < k:
                continue
            for i in range(len(routes[ri]) - k + 1):
                chain = routes[ri].nodes[i:i+k]
                rest = routes[ri].nodes[:i] + routes[ri].nodes[i+k:]

                for rj in range(len(routes)):
                    base = rest if rj == ri else routes[rj].nodes
                    for pos in range(len(base) + 1):
                        new_nodes = base[:pos] + chain + base[pos:]
                        trial = [r.copy() for r in routes]
                        if rj == ri:
                            trial[ri] = Route(nodes=new_nodes)
                        else:
                            trial[ri] = Route(nodes=rest)
                            trial[rj] = Route(nodes=new_nodes)

                        # Fizibilite kontrolü
                        f1, _, _, _ = eval_route(trial[ri], inst)
                        if not f1:
                            continue
                        if rj != ri:
                            f2, _, _, _ = eval_route(trial[rj], inst)
                            if not f2:
                                continue

                        tc = [r for r in trial if r.nodes]
                        feas, nobj = eval_solution(tc, inst)
                        if feas and nobj < curr - EPS:
                            routes = tc
                            curr = nobj
                            improved = True
                            break
                    if improved:
                        break
                if improved:
                    break
            if improved:
                break

    return routes


def two_opt_star(routes: List[Route], inst: Instance) -> List[Route]:
    """
    2-opt* inter-rota operatörü (rapor Bölüm 3.3.2).

    İki farklı rotanın sonlarını çapraz birleştirir; büyük müşteri
    bloklarının toplu aktarımına olanak tanır.
    T_max sıkı olduğunda araç yüklerinin yeniden dengelenmesinde kritik rol.
    Karmaşıklık: O(n²)/geçiş.
    """
    routes = [r.copy() for r in routes]
    _, curr = eval_solution(routes, inst)
    improved = True

    while improved:
        improved = False
        for ri in range(len(routes)):
            for rj in range(ri + 1, len(routes)):
                r1, r2 = routes[ri], routes[rj]
                for i in range(len(r1) + 1):
                    for j in range(len(r2) + 1):
                        n1 = Route(nodes=r1.nodes[:i] + r2.nodes[j:])
                        n2 = Route(nodes=r2.nodes[:j] + r1.nodes[i:])
                        if not n1.nodes and not n2.nodes:
                            continue
                        f1, _, _, _ = eval_route(n1, inst)
                        f2, _, _, _ = eval_route(n2, inst)
                        if not f1 or not f2:
                            continue
                        trial = routes[:]
                        trial[ri], trial[rj] = n1, n2
                        trial = [r for r in trial if r.nodes]
                        feas, nobj = eval_solution(trial, inst)
                        if feas and nobj < curr - EPS:
                            routes = trial
                            curr = nobj
                            improved = True
                            break
                    if improved:
                        break
                if improved:
                    break
            if improved:
                break

    return routes


def local_search(routes: List[Route], inst: Instance) -> List[Route]:
    """
    Tam yerel arama: Or-opt(k=1,2,3) + 2-opt* döngüsü.
    Küçük örnekler için (n < LIGHT_THRESHOLD).
    """
    prev = float('inf')
    while True:
        for k in (1, 2, 3):
            routes = or_opt(routes, inst, k=k)
        routes = two_opt_star(routes, inst)
        _, obj = eval_solution(routes, inst)
        if abs(obj - prev) < EPS:
            break
        prev = obj
    return routes


def local_search_light(routes: List[Route], inst: Instance) -> List[Route]:
    """
    Hafif yerel arama: Or-opt(k=1) + 2-opt* tek geçiş.
    Büyük örnekler için (n ≥ LIGHT_THRESHOLD) hesaplama verimliliği adına.
    """
    routes = or_opt(routes, inst, k=1)
    routes = two_opt_star(routes, inst)
    return routes


# ═══════════════════════════════════════════════════════════════════════════════
# Rahatsızlaştırma: Double-Bridge (Aşama 3)
# ═══════════════════════════════════════════════════════════════════════════════

def double_bridge(routes: List[Route], inst: Instance) -> List[Route]:
    """
    Double-Bridge 4-opt pertürbasyonu (rapor Bölüm 3.3.3).

    Subramanian et al. (2010)'dan alınan yöntem.
    S1 + S3 + S2 + S4 yeniden bağlantısı hiçbir 2-opt/3-opt hareketi ile
    geri alınamayan yapısal bir değişim yaratır.

    Perturbe edilen dizi Q ve T_max koşullarına göre açgözlü ileri geçişle
    uygun rotalara yeniden bölünür.
    """
    all_nodes = [n for r in routes for n in r.nodes]
    N = len(all_nodes)
    if N < 4:
        return routes

    cuts = sorted(random.sample(range(1, N), min(3, N - 1)))
    while len(cuts) < 3:
        cuts.insert(0, 1)

    a, b, c = cuts[0], cuts[1], cuts[2]
    segments = (all_nodes[:a], all_nodes[a:b], all_nodes[b:c], all_nodes[c:])
    perturbed = segments[0] + segments[2] + segments[1] + segments[3]

    new_routes: List[Route] = []
    i = 0
    while i < len(perturbed):
        nodes: List[int] = []
        cur = 0
        t = 0.0

        while i < len(perturbed):
            j = perturbed[i]
            c_node = inst.customers[j-1]
            arc = inst.dist(cur, j)

            # T_max fizibilite
            if t + arc + c_node.service + inst.dist(j, 0) > inst.T_max + EPS:
                break
            # Kapasite fizibilite
            trial = nodes + [j]
            load = sum(inst.customers[nn-1].delivery for nn in trial)
            if load > inst.Q + EPS:
                break
            ok = True
            for nn in trial:
                pc = inst.customers[nn-1]
                load = load - pc.delivery + pc.pickup
                if load < -EPS or load > inst.Q + EPS:
                    ok = False
                    break
            if not ok:
                break

            nodes.append(j)
            t += arc + c_node.service
            cur = j
            i += 1

        if nodes:
            new_routes.append(Route(nodes=nodes))
        elif i < len(perturbed):
            # Zorunlu tek müşteri rotası
            new_routes.append(Route(nodes=[perturbed[i]]))
            i += 1

    return new_routes if new_routes else routes


# ═══════════════════════════════════════════════════════════════════════════════
# ILS Ana Döngüsü (Aşama 4)
# ═══════════════════════════════════════════════════════════════════════════════

def ils(inst: Instance,
        max_iter: int = 300,
        no_imp_lim: int = 60,
        seed: int = 42,
        verbose: bool = False,
        light: bool = False) -> Tuple[List[Route], float, List[float]]:
    """
    Yinelemeli Yerel Arama (ILS) — rapor Bölüm 3.2 ve Algoritma 1.

    Parametreler (Tablo 2):
      max_iter   : 300  — tüm test boyutlarında yakınsama için yeterli
      no_imp_lim :  60  — çeşitlendirme ve hesaplama süresi dengesi
      light      : True → n ≥ 50 için hafif yerel arama (or-opt k=1 + 2-opt*)

    Kabul kriteri: en-iyi kabul (best acceptance) — çözüm kalitesinin korunması.
    Pertürbasyon: Double-Bridge (Aşama 3).

    Dönüş: (en_iyi_rotalar, en_iyi_Z, yakınsama_geçmişi)
    """
    random.seed(seed)
    ls_fn = local_search_light if light else local_search

    # Aşama 1: Başlangıç çözümü
    routes = greedy_init(inst)
    # Aşama 2: İlk yerel arama
    routes = ls_fn(routes, inst)
    _, best_obj = eval_solution(routes, inst)
    best_routes = [r.copy() for r in routes]
    history = [best_obj]
    no_imp = 0

    if verbose:
        print(f"  [Başlangıç] Z₀={best_obj:.4f}")

    for it in range(max_iter):
        if no_imp >= no_imp_lim:
            break

        # Aşama 3: Double-Bridge pertürbasyonu
        perturbed = double_bridge(best_routes, inst)
        # Aşama 2: Yerel arama
        perturbed = ls_fn(perturbed, inst)
        feas, nobj = eval_solution(perturbed, inst)

        # Aşama 4: En-iyi kabul kriteri
        if feas and nobj < best_obj - EPS:
            best_obj = nobj
            best_routes = [r.copy() for r in perturbed]
            no_imp = 0
            if verbose:
                print(f"  [İter {it+1:4d}] Z*={best_obj:.4f} (iyileşme)")
        else:
            no_imp += 1

        history.append(best_obj)

    if verbose:
        print(f"  Toplam iterasyon: {len(history)-1} | Z*={best_obj:.4f}")

    return best_routes, best_obj, history


# ═══════════════════════════════════════════════════════════════════════════════
# Gurobi MILP Modeli (n ≤ 20 kesin referans)
# ═══════════════════════════════════════════════════════════════════════════════

def solve_gurobi(inst: Instance,
                 time_limit: int = 300,
                 mip_gap: float = 1e-4,
                 verbose: bool = False):
    """
    10 kısıtlı MILP modeli — rapor Bölüm 2.3 tam formülasyonu.

    Karar değişkenleri (rapor Bölüm 2.2.3):
      x_ijk ∈ {0,1} : araç k i'den j'ye giderse 1
      y_ij  ≥ 0     : toplama akışı
      z_ij  ≥ 0     : teslimat akışı (kalan)
      a_j   ≥ 0     : j müşterisine varış zamanı

    Kısıtlar (2.2)-(2.10) tam uygulaması.
    Dönüş: (obj, routes, gap_pct, status)
    """
    try:
        import gurobipy as gp
        from gurobipy import GRB
    except ImportError:
        logger.warning("gurobipy bulunamadı. Gurobi çözümü atlanıyor.")
        return None, None, None, "gurobipy_not_installed"

    n = inst.n
    K = max(2, n)  # araç sayısı üst sınırı
    V = list(range(n + 1))    # 0=depo, 1..n=müşteriler
    J = list(range(1, n + 1))
    Kv = list(range(K))
    BIG = inst.T_max * 2  # Big-M = 2·T_max (Tablo 2)

    m = gp.Model("VRPSPD_TP")
    m.Params.TimeLimit = time_limit
    m.Params.MIPGap = mip_gap
    m.Params.OutputFlag = int(verbose)

    # Karar değişkenleri
    x = m.addVars(V, V, Kv, vtype=GRB.BINARY, name="x")
    y = m.addVars(V, V, lb=0.0, name="y")   # toplama akışı
    z = m.addVars(V, V, lb=0.0, name="z")   # teslimat akışı
    a = m.addVars(J, lb=0.0, name="a")       # varış zamanları

    # Amaç fonksiyonu — Denklem (2.1)
    m.setObjective(
        gp.quicksum(inst.dist(i, j) * x[i, j, k]
                    for i in V for j in V for k in Kv if i != j) +
        inst.alpha * gp.quicksum(
            inst.customers[j-1].weight * a[j] for j in J),
        GRB.MINIMIZE
    )

    # Kısıt (2.2): Her müşteri tam olarak bir araç tarafından bir kez ziyaret edilir
    for j in J:
        m.addConstr(
            gp.quicksum(x[i, j, k] for i in V for k in Kv if i != j) == 1,
            name=f"visit_{j}"
        )

    # Kısıt (2.3): Akış dengesi — her düğümde aynı araç giriş=çıkış
    for j in V:
        for k in Kv:
            m.addConstr(
                gp.quicksum(x[i, j, k] for i in V if i != j) ==
                gp.quicksum(x[j, l, k] for l in V if l != j),
                name=f"flow_{j}_{k}"
            )

    # Kısıt (2.4): Her araç depodan en fazla bir kez hareket eder
    for k in Kv:
        m.addConstr(
            gp.quicksum(x[0, j, k] for j in J) <= 1,
            name=f"depart_{k}"
        )

    # Kısıt (2.5): Toplama akış dengesi
    for j in J:
        m.addConstr(
            gp.quicksum(y[j, l] for l in V if l != j) -
            gp.quicksum(y[i, j] for i in V if i != j) ==
            inst.customers[j-1].pickup,
            name=f"pickup_{j}"
        )

    # Kısıt (2.6): Teslimat akış dengesi
    for j in J:
        m.addConstr(
            gp.quicksum(z[i, j] for i in V if i != j) -
            gp.quicksum(z[j, l] for l in V if l != j) ==
            inst.customers[j-1].delivery,
            name=f"delivery_{j}"
        )

    # Kısıt (2.7): Kapasite kısıtı — yij + zij ≤ Q · Σxijk
    for i in V:
        for j in V:
            if i != j:
                m.addConstr(
                    y[i, j] + z[i, j] <=
                    inst.Q * gp.quicksum(x[i, j, k] for k in Kv),
                    name=f"cap_{i}_{j}"
                )

    # Kısıt (2.8): Maksimum rota süresi T_max
    for k in Kv:
        m.addConstr(
            gp.quicksum(x[i, j, k] * (inst.svc(i) + inst.dist(i, j))
                        for i in V for j in V if i != j) <= inst.T_max,
            name=f"tmax_{k}"
        )

    # Kısıt (2.9): Varış zamanı güncelleme (Big-M)
    for i in V:
        for j in J:
            if i == j:
                continue
            ai_expr = a[i] if i in J else gp.LinExpr(0.0)
            m.addConstr(
                a[j] >= ai_expr + inst.svc(i) + inst.dist(i, j) -
                BIG * (1 - gp.quicksum(x[i, j, k] for k in Kv)),
                name=f"arrival_{i}_{j}"
            )

    m.optimize()

    status_map = {
        GRB.OPTIMAL: "OPTIMAL",
        GRB.TIME_LIMIT: "TIME_LIMIT",
        GRB.INFEASIBLE: "INFEASIBLE"
    }
    status = status_map.get(m.Status, f"STATUS_{m.Status}")

    if m.Status in (GRB.OPTIMAL, GRB.TIME_LIMIT) and m.SolCount > 0:
        obj = m.ObjVal
        gap_pct = m.MIPGap * 100
        res: List[Route] = []
        for k in Kv:
            seq: List[int] = []
            cur = 0
            seen: set = set()
            for _ in range(n + 1):
                nxt = next(
                    (j for j in V if j != cur and j not in seen
                     and x[cur, j, k].X > 0.5),
                    None
                )
                if nxt is None or nxt == 0:
                    break
                seq.append(nxt)
                seen.add(nxt)
                cur = nxt
            if seq:
                res.append(Route(nodes=seq))
        return obj, res, gap_pct, status

    return None, None, None, status


# ═══════════════════════════════════════════════════════════════════════════════
# Instance Üretme ve Yükleme
# ═══════════════════════════════════════════════════════════════════════════════

def generate_instance(n: int,
                      Q: float = 100.0,
                      T_max: float = 330.0,
                      alpha: float = 0.5,
                      seed: int = 0) -> Instance:
    """
    Sentetik instance üretici — rapor Bölüm 4.1 parametrik dağılımlar.

    Keshvari Fard & Akbari (2013) benchmark dağılımları:
      Koordinatlar (x, y) : Uniform[0, 71]
      Teslimat talebi dj  : Uniform[0, 41]
      Toplama talebi pj   : Uniform[0, 41]
      Hizmet süresi sj    : Uniform[1, 12]
      Öncelik ağırlığı wj : {1, 2, 3} — bu çalışmanın özgün parametresi
      Depo                : (35.5, 35.5) — ızgara merkezi
    """
    rng = random.Random(seed)
    customers = [
        Customer(
            id=i,
            x=rng.uniform(0, 71),
            y=rng.uniform(0, 71),
            delivery=rng.uniform(0, 41),
            pickup=rng.uniform(0, 41),
            service=rng.uniform(1, 12),
            weight=float(rng.choice([1, 2, 3]))
        )
        for i in range(1, n + 1)
    ]
    return Instance(
        id=f"n{n:03d}_s{seed:02d}",
        n=n,
        Q=Q,
        T_max=T_max,
        alpha=alpha,
        depot=(35.5, 35.5),
        customers=customers
    )


def load_instances(path: str) -> List[Instance]:
    """
    instances.json dosyasından instance yükle.
    Hem liste hem de {'instances': [...]} formatını destekler.
    """
    with open(path, encoding='utf-8') as f:
        raw = json.load(f)
    items = raw if isinstance(raw, list) else raw.get('instances', [raw])
    result = []
    for d in items:
        depot = (d['depot']['x'], d['depot']['y'])
        custs = [
            Customer(
                id=c['id'], x=c['x'], y=c['y'],
                delivery=c['delivery'], pickup=c['pickup'],
                service=c['service'], weight=float(c['weight'])
            )
            for c in d['customers']
        ]
        result.append(Instance(
            id=d.get('id', 'loaded'),
            n=d['n'], Q=d['Q'], T_max=d['T_max'], alpha=d['alpha'],
            depot=depot, customers=custs
        ))
    return result


# ═══════════════════════════════════════════════════════════════════════════════
# Çıktı Formatlama
# ═══════════════════════════════════════════════════════════════════════════════

def format_solution(routes: List[Route], inst: Instance) -> str:
    """İnsan okunabilir çözüm özeti."""
    feas, obj = eval_solution(routes, inst)
    lines = [
        f"Z = {obj:.4f}  |  Uygun: {feas}  |  "
        f"Rota sayısı: {len([r for r in routes if r])}"
    ]
    for idx, r in enumerate([r for r in routes if r], 1):
        f_r, d, p, arrivals = eval_route(r, inst)
        seq = " → ".join(["D"] + [str(nn) for nn in r.nodes] + ["D"])
        lines.append(
            f"  R{idx}: [{seq}]  mesafe={d:.2f}  ağırlıklı_öncelik={p:.2f}  "
            f"uygun={f_r}"
        )
    return "\n".join(lines)
