# config/settings.py — VRPSPD-TP Merkezi Parametreler
# Rapordaki Tablo 2 ile tam uyumlu değerler
# Yazar: Banu ORAL (N25223484) | EMU676, 2025-2026 Bahar

# ── ILS Parametreleri (Tablo 2) ─────────────────────────────────────────────
ILS_N_REPS         = 5      # Her boyut için bağımsız tekrar sayısı (seed 0-4)
ILS_MAX_ITER       = 300    # Maksimum iterasyon sayısı
ILS_NO_IMP_LIM     = 60     # Ardışık iyileşme yoksa durma limiti

# ── Problem Parametreleri (Tablo 2) ─────────────────────────────────────────
VEHICLE_CAPACITY   = 100.0  # Q: araç kapasitesi
T_MAX              = 330.0  # Tmax: maksimum rota süresi (Keshvari Fard & Akbari, 2013)
ALPHA              = 0.5    # α: mesafe–öncelik denge katsayısı
BIG_M_FACTOR       = 2.0    # Big-M = BIG_M_FACTOR × T_max (model stabilitesi)

# ── Gurobi Parametreleri ─────────────────────────────────────────────────────
GUROBI_TIME_LIMIT  = 300    # saniye (yalnızca n≤20)
GUROBI_MIP_GAP     = 1e-4   # MIP optimality gap

# ── Deney Boyutları ──────────────────────────────────────────────────────────
# Küçük  (n≤20) : ILS + Gurobi doğrulama
# Orta   (n=50, 100): Yalnızca ILS
# Büyük  (n=150, 200): Yalnızca ILS (light mod)
SMALL_SIZES  = [5, 10, 15, 20]
MEDIUM_SIZES = [50, 100]
LARGE_SIZES  = [150, 200]
ALL_SIZES    = SMALL_SIZES + MEDIUM_SIZES + LARGE_SIZES   # 8 boyut sınıfı

# Light yerel arama eşiği (n≥ bu değer → or-opt(k=1)+2-opt* tek geçiş)
LIGHT_THRESHOLD = 50

# ── Çıktı Klasörleri ─────────────────────────────────────────────────────────
RESULTS_DIR  = "results/"
LOG_DIR      = "results/logs/"
DATA_DIR     = "data/"
INSTANCES_FILE = "data/instances.json"
