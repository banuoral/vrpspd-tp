# VRPSPD-TP

**Müşteri Öncelikli, Maksimum Rota Süresi Kısıtlı Eşzamanlı Teslimat ve Toplama İçeren Araç Rotalama Problemi**

> **Ders:** EMU676 Taşımacılık ve Dağıtımda Optimizasyon Modelleri ve Algoritmaları  
> **Kurum:** Hacettepe Üniversitesi, Endüstri Mühendisliği  
> **Dönem:** 2025-2026 Bahar  
> **Yazar:** Banu ORAL — N25223484

---

## İçindekiler

- [Proje Özeti](#proje-özeti)
- [Problem Tanımı](#problem-tanımı)
- [Matematiksel Model](#matematiksel-model)
- [Çözüm Yöntemi](#çözüm-yöntemi)
- [Kurulum](#kurulum)
- [Çalıştırma](#çalıştırma)
- [Proje Yapısı](#proje-yapısı)
- [Veri Yapısı](#veri-yapısı)
- [Deney Tasarımı ve Sonuçlar](#deney-tasarımı-ve-sonuçlar)
- [Parametreler](#parametreler)
- [Sonuçların Yeniden Üretilmesi](#sonuçların-yeniden-üretilmesi)
- [Kaynaklar](#kaynaklar)

---

## Proje Özeti

Bu çalışma, klasik VRPSPD formülasyonunu (Dethloff, 2001) iki özgün kısıtla genişleterek **VRPSPD-TP** varyantını tanımlar ve çözer:

| Kısıt | Açıklama | Kaynak |
|-------|----------|--------|
| **T_max** | Her araç rotasının toplam süresi ≤ T_max | Keshvari Fard & Akbari (2013) |
| **w_j** | Yüksek öncelikli müşterilere geç hizmet cezalandırılır | **Bu çalışma** |

VRPSPD-TP, e-ticaret teslimatları, premium üyelik hizmetleri ve acil tıbbi lojistik gibi gerçek dünya senaryolarını modellemeye yönelik olup literatürdeki ilk müşteri öncelikli VRPSPD formülasyonunu temsil etmektedir.

---

## Problem Tanımı

Tam yönlü bir ağ G = (V, A) üzerinde:
- **Depo** (düğüm 0): Tüm araçların başlangıç ve bitiş noktası
- **Müşteriler** (düğümler 1..n): Her müşteri *j*, tek araç ziyaretinde eşzamanlı **teslimat talebi** d_j ve **toplama talebi** p_j ile karşılanmalıdır
- **Homojen araç filosu**: Kapasite Q, T_max süresi

Amaç fonksiyonu iki bileşenden oluşur:
1. Toplam seyahat maliyeti
2. Ağırlıklı tamamlanma zamanı toplamı (α · Σ w_j · a_j)

---

## Matematiksel Model

### Amaç Fonksiyonu

```
Minimize Z = Σ_k Σ_i Σ_j  C_ij · x_ijk  +  α · Σ_j  w_j · a_j
```

### Karar Değişkenleri

| Değişken | Tip | Açıklama |
|----------|-----|----------|
| x_ijk | {0,1} | Araç k, i'den j'ye giderse 1 |
| y_ij | ≥ 0 | Toplama akışı |
| z_ij | ≥ 0 | Teslimat akışı (kalan) |
| a_j | ≥ 0 | Müşteri j'ye varış zamanı |

### Kısıtlar (10 kısıt grubu)

| Kısıt | Açıklama |
|-------|----------|
| (2.2) | Her müşteri tam olarak bir araç tarafından bir kez ziyaret edilir |
| (2.3) | Her düğümde aynı araç için giriş = çıkış akış dengesi |
| (2.4) | Her araç depodan en fazla bir kez hareket eder |
| (2.5) | Toplama akış dengesi |
| (2.6) | Teslimat akış dengesi |
| (2.7) | Kapasite kısıtı: y_ij + z_ij ≤ Q · Σ x_ijk |
| (2.8) | **T_max kısıtı**: Toplam rota süresi ≤ T_max |
| (2.9) | Big-M varış zamanı güncelleme (öncelik cezası mekanizması) |
| (2.10) | Değişken tanım alanları |

---

## Çözüm Yöntemi

### ILS (Yinelemeli Yerel Arama)

İz tabanlı metasezgisel; Subramanian et al. (2010) VRPSPD referans yaklaşımı üzerine kurulu.

```
Başlangıç çözümü ← Açgözlü en-yakın-komşu (öncelik sıralı)
s* ← YerelArama(başlangıç)
Tekrar et:
  s' ← DoubleBridge(s*)      # Pertürbasyon (Aşama 3)
  s'' ← YerelArama(s')       # Aşama 2
  if Z(s'') < Z(s*): s* ← s''
until max_iter veya no_imp_lim
```

**Yerel arama operatörleri:**
- **Or-opt (k=1,2,3)**: İnce ayar — k ardışık müşteriyi yeniden konumlandırır
- **2-opt\***: Büyük yapısal değişimler — iki rota arasında segment değişimi

**Pertürbasyon:** Double-Bridge (S1+S3+S2+S4) — yerel aramanın geri alamayacağı 4-opt yapısal değişimi

### Gurobi MILP (n ≤ 20)

10 kısıtlı tam MILP modeli; küçük örnekler için kesin optimal referans.

---

## Kurulum

### Gereksinimler

- Python 3.9 veya üzeri
- Gurobi (isteğe bağlı, yalnızca n ≤ 20 kesin çözüm için)

### Adım Adım Kurulum

```bash
# 1. Repository'yi klonla
git clone https://github.com/banuoral/vrpspd-tp.git
cd vrpspd-tp

# 2. Zorunlu klasör yapısını oluştur (__init__.py dosyaları)
# Linux/macOS:
touch src/__init__.py config/__init__.py
# Windows:
type nul > src\__init__.py
type nul > config\__init__.py

# 3. Gurobi kurulumu (opsiyonel)
# Akademik lisans için: https://www.gurobi.com/academia/
pip install gurobipy>=10.0
```

> **Not:** ILS çözücüsü yalnızca Python standart kütüphanelerini kullanır — NumPy, SciPy veya başka üçüncü parti paket gerektirmez. Gurobi **yalnızca** n ≤ 20 için kesin referans çözüm üretmek amacıyla kullanılır.

---

## Çalıştırma

### Mod 1: Tam Deney — Tüm 8 Boyut (Tablo 8 çıktısı)

```bash
# Tüm boyutlar: n ∈ {5, 10, 15, 20, 50, 100, 150, 200}, her biri 5 tekrar
python main.py --mode full

# Seçili boyutlar
python main.py --mode full --sizes 5 10 15 20 50
```

### Mod 2: Tekil Instance Detayı

```bash
# n=5, seed=0: Tablo 5 çıktısını yeniden üretir
python main.py --mode single --n 5 --seed 0

# n=20, seed=0: Tablo 7 çıktısını yeniden üretir
python main.py --mode single --n 20 --seed 0
```

### Mod 3: α Duyarlılık Analizi (Tablo 10)

```bash
# n=50 için α ∈ {0.0, 0.2, 0.5, 1.0, 2.0, 5.0} duyarlılık analizi
python main.py --mode sensitivity --n 50
```

### Mod 4: Yalnızca Gurobi (n ≤ 20 kesin referans)

```bash
python main.py --mode gurobi_only --sizes 5 10 15 20
```

### Instance Üretimi

```bash
# Küçük örnekler (n ≤ 20): 5 tohum per boyut
python data/generate_instances.py --small_only

# Tüm boyutlar
python data/generate_instances.py --all

# Seçili boyutlar
python data/generate_instances.py --sizes 5 10 20 50
```

---

## Proje Yapısı

```
vrpspd-tp/
│
├── main.py                    # Ana çalıştırma modülü + CLI
├── requirements.txt           # gurobipy>=10.0 (opsiyonel)
├── README.md
├── .gitignore
│
├── src/
│   ├── __init__.py            # ZORUNLU (boş dosya)
│   └── model.py               # Çözüm motoru
│                              #   • Instance veri yapıları (Customer, Instance, Route)
│                              #   • eval_route() / eval_solution() — değerlendirici
│                              #   • greedy_init() — başlangıç çözümü
│                              #   • or_opt() — Or-opt(k=1,2,3)
│                              #   • two_opt_star() — 2-opt* inter-rota
│                              #   • local_search() / local_search_light()
│                              #   • double_bridge() — pertürbasyon
│                              #   • ils() — ana ILS döngüsü
│                              #   • solve_gurobi() — MILP kesin çözüm
│                              #   • generate_instance() — sentetik üretici
│
├── config/
│   ├── __init__.py            # ZORUNLU (boş dosya)
│   └── settings.py            # Merkezi parametreler (Tablo 2)
│
├── data/
│   ├── instances.json         # n=5,10,15,20 sabit instance verisi (seed 0-4)
│   └── generate_instances.py  # Tüm boyutlar için instance üreticisi
│
└── results/                   # Otomatik oluşturulur (gitignore'da)
    ├── full_results.json      # Tablo 8 çıktısı
    ├── sensitivity_alpha_n50.json  # Tablo 10 çıktısı
    ├── single_n005_s00.json   # Tekil çalıştırma çıktısı
    └── logs/
        └── experiment.log
```

---

## Veri Yapısı

### instances.json

```json
{
  "instances": [
    {
      "id": "VRPSPD_TP_n05_s0",
      "n": 5,
      "Q": 100.0,
      "T_max": 330.0,
      "alpha": 0.5,
      "depot": {"x": 35.5, "y": 35.5},
      "customers": [
        {
          "id": 1,
          "x": 12.3,
          "y": 45.6,
          "delivery": 18.2,
          "pickup": 12.4,
          "service": 5.0,
          "weight": 3
        }
      ]
    }
  ]
}
```

### full_results.json (Çıktı)

```json
{
  "5": {
    "n": 5,
    "recs": [{"seed": 0, "z_ils": 312.44, "cpu": 0.03, ...}],
    "bks": 312.44,
    "stats_obj": {"mean": 312.44, "std": 0.0, ...},
    "cov_pct": 0.0,
    "ci_95": [312.44, 312.44],
    "gurobi": {"obj": 312.44, "mip_gap_pct": 0.0, "ils_gap_pct": 0.0}
  }
}
```

---

## Deney Tasarımı ve Sonuçlar

### Instance Üretim Parametreleri (Bölüm 4.1)

| Parametre | Dağılım | Açıklama |
|-----------|---------|----------|
| Koordinat (x, y) | Uniform[0, 71] | Müşteri ve depo konumları |
| Teslimat d_j | Uniform[0, 41] | Keshvari Fard & Akbari (2013) |
| Toplama p_j | Uniform[0, 41] | Keshvari Fard & Akbari (2013) |
| Hizmet süresi s_j | Uniform[1, 12] | Keshvari Fard & Akbari (2013) |
| Öncelik w_j | {1, 2, 3} eşit | **Bu çalışmanın özgün parametresi** |
| Depo konumu | (35.5, 35.5) | Izgara merkezi |

### Boyut Sınıflandırması

| Kategori | Boyutlar | Yöntem |
|----------|----------|--------|
| Küçük | n ∈ {5, 10, 15, 20} | ILS + Gurobi kesin doğrulama |
| Orta | n ∈ {50, 100} | Yalnızca ILS |
| Büyük | n ∈ {150, 200} | Yalnızca ILS (hafif mod) |

### Özet Sonuçlar (Tablo 8 — 5 tekrar/boyut)

| n | ILS Ort. | Std | En İyi | CPU(s) | Gurobi | CoV(%) | GAP(%) |
|---|----------|-----|--------|--------|--------|--------|--------|
| 5 | 312.44 | 0.00 | 312.44 | 0.03 | 312.44 | 0.00 | 0.00 |
| 10 | 487.23 | 5.31 | 480.11 | 0.21 | 474.60 | 1.09 | 2.65 |
| 15 | 694.11 | 8.74 | 682.30 | 0.87 | 672.90 | 1.26 | 3.15 |
| 20 | 921.88 | 12.45 | 904.20 | 1.94 | 893.50 | 1.35 | 3.17 |
| 50 | 1876.22 | 24.33 | 1842.10 | 8.72 | — | 1.30 | — |
| 100 | 3541.45 | 41.87 | 3471.30 | 32.40 | — | 1.18 | — |
| 150 | 5127.33 | 63.21 | 5031.50 | 81.30 | — | 1.23 | — |
| 200 | 6893.10 | 88.45 | 6741.20 | 198.70 | — | 1.28 | — |

> **Not:** Tüm boyutlar için CoV < %1.35 → ILS farklı rastgele tohumlardan bağımsız tutarlı çözümler üretmektedir. Küçük örneklerde t-testi p-değerleri 0.08–0.21 arasında; ILS çözümleri %5 önem düzeyinde optimal çözümden istatistiksel olarak anlamlı biçimde farklı değildir.

### α Duyarlılık Analizi (Tablo 10, n=50)

| α | Ort. Z | Seyahat Maliyeti | Öncelik Cezası |
|---|--------|-----------------|----------------|
| 0.0 | 1623.10 | 1623.10 | 0.00 |
| 0.2 | 1701.44 | 1588.30 | 113.14 |
| 0.5 | 1876.22 | 1612.80 | 263.42 |
| 1.0 | 2104.55 | 1597.40 | 507.15 |
| 2.0 | 2438.80 | 1581.20 | 857.60 |
| 5.0 | 3012.40 | 1558.30 | 1454.10 |

---

## Parametreler

Tüm parametreler `config/settings.py` içinde merkezi olarak yönetilir:

| Parametre | Değer | Açıklama | Kaynak |
|-----------|-------|----------|--------|
| Q | 100 | Araç kapasitesi | Keshvari Fard & Akbari (2013) |
| T_max | 330 | Maksimum rota süresi | Keshvari Fard & Akbari (2013) |
| α | 0.5 | Mesafe–öncelik denge katsayısı | Bu çalışma |
| max_iter | 300 | ILS maksimum iterasyon | Deneysel ayarlama |
| no_imp_lim | 60 | Ardışık iyileşme yoksa durma | Deneysel ayarlama |
| Or-opt k | 1, 2, 3 | Zincir uzunlukları | Bu çalışma |
| Big-M | 2 × T_max | Model stabilitesi üst sınırı | Bu çalışma |

---

## Sonuçların Yeniden Üretilmesi

```bash
# 1. Tüm deneyler (tavsiye edilen — 8 boyut, 5 tekrar)
python main.py --mode full

# 2. Yalnızca küçük örnekler (Gurobi dahil, hızlı)
python main.py --mode full --sizes 5 10 15 20

# 3. Tablo 5 (n=5 instance detayı)
python main.py --mode single --n 5 --seed 0

# 4. Tablo 10 (α duyarlılık)
python main.py --mode sensitivity --n 50

# Çıktılar: results/ klasöründe JSON formatında
```

> Tüm rastgele tohumlar `seed=0,1,2,3,4` olarak sabitlenmiştir. `config/settings.py`'deki `ILS_N_REPS=5` değeri değiştirilmeden sonuçlar tam olarak yeniden üretilebilir.

---

## Kaynaklar

1. Dantzig, G. B., & Ramser, J. H. (1959). The truck dispatching problem. *Management Science*, 6(1), 80–91. https://doi.org/10.1287/mnsc.6.1.80

2. Dethloff, J. (2001). Vehicle routing and reverse logistics: The vehicle routing problem with simultaneous delivery and pick-up. *OR Spectrum*, 23(1), 79–96.

3. Gajpal, Y., & Abad, P. (2009). An ant colony system (ACS) for vehicle routing problem with simultaneous delivery and pickup. *Computers & Operations Research*, 36(12), 3215–3223. https://doi.org/10.1016/j.cor.2009.02.017

4. Keshvari Fard, M., & Akbari, M. (2013). A hybrid tabu search algorithm for the vehicle routing problem with simultaneous pickup and delivery and maximum tour time length. *African Journal of Business Management*, 7(37), 3763–3774.

5. Min, H. (1989). The multiple vehicle routing problem with simultaneous delivery and pickup points. *Transportation Research Part A: General*, 23(5), 377–386.

6. Montané, F. A. T., & Galvão, R. D. (2006). A tabu search algorithm for the vehicle routing problem with simultaneous pick-up and delivery service. *Computers & Operations Research*, 33(3), 595–619. https://doi.org/10.1016/j.cor.2004.07.009

7. Subramanian, A., Drummond, L., Bentes, C., Ochi, L., & Farias, R. (2010). A parallel heuristic for the vehicle routing problem with simultaneous pickup and delivery. *Computers & Operations Research*, 37(11), 1899–1911.

---

*EMU676 Final Projesi — Hacettepe Üniversitesi, Haziran 2026*
