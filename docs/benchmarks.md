# Vectors — Benchmark Kayıtları

Bu dosya, performans bütçelerinin ölçüldüğü donanım/araç zinciri bilgisini ve
profil tabanlı optimizasyonların önce/sonra sonuçlarını kaydeder. Bağlayıcı
bütçeler `AGENTS.md` §7 ve `docs/ROADMAP.md` §2'dedir.

## Ölçüm ortamı

| Alan | Değer |
|---|---|
| Tarih | 2026-12-24 (2D), 2026-12-29 (3D) |
| Platform | Windows x64 |
| İşlemci | 13th Gen Intel(R) Core(TM) i5-13500H |
| Derleyici | GCC 16.1.0 (MinGW-w64, MSYS2) |
| CMake / Ninja | CMake 4.3.2 / Ninja 1.13.2 |
| Preset | `release` (`CMAKE_BUILD_TYPE=Release`, `CXX_EXTENSIONS=OFF`) |
| Bayraklar | CMake Release varsayılanları (`-O3 -DNDEBUG`); `-ffast-math` ve benzeri hızlı matematik bayrakları **kapalı**; iş parçacığı sayısı 1 |
| Ölçüm yöntemi | Tek iş parçacığı, ısınma adımları hariç ortalama; `std::chrono::steady_clock`; yalnız CPU süresi |
| Benchmark hedefi | `vectors_bench` (`benchmarks/main.cpp`, `Vectors::example_common`); 3D bütçe kapıları `vectors_phase08_check` (`examples/phase08_dynamics_3d`) ve `vectors_phase09_check` (`examples/phase09_release_3d`) |
| Assertions | `NDEBUG` (Release) |

Benchmark çalıştırma:

```powershell
cmake --preset release
cmake --build --preset release --target vectors_bench
.\build\release\bin\vectors_bench.exe
.\build\release\bin\vectors_bench.exe --list
.\build\release\bin\vectors_bench.exe --scenario dense_1000_bodies
.\build\release\bin\vectors_bench.exe --scenario dense_500_bodies_3d
```

`--scenario <ad>` yalnızca seçilen senaryoyu çalıştırır; bilinmeyen senaryo
çıkış kodu `2`, çalışma hatası `1`, başarı `0` döndürür.

## Senaryolar

| Senaryo | Ne ölçer? | Ölçülen aralık |
|---|---|---|
| `dense_1000_bodies` | 50×20 kutu ızgarası (1000 dinamik + 3 statik), temas yoğun adım | Isınma 60, ölçüm 120 adım; hedef ≤ 4.0 ms/adım |
| `resting_1000_bodies` | 100×10 ızgara uyuduktan sonra erken çıkış adımı; aynı sahnenin aktif hali ile oran | Uyku ölçümü 300 adım, aktif referans 60 adım; hedef ≤ %20 |
| `stack_50_boxes` | 50 kutuluk dikey yığın (3 statik destek) | Isınma 60, ölçüm 120 adım |
| `broadphase_1000_pairs` | 1000 proxy'li geniş faz `ComputePairs` + her adım proxy yeniden kurulumu | 200 sorgu, 200 kurulum; 3792 çift |
| `narrowphase_box_box_200k` | Kutu–kutu `Collide` maliyeti | 200.000 çağrı, checksum 171432 |
| `ccd_bullets_phase05` | 3 continuous mermi, ince statik bölme | Isınma 20, ölçüm 120 adım |
| `dense_500_bodies_3d` | `10×10×5` kutu ızgarası (500 dinamik 3D kutu + zemin), temas yoğun adım | Isınma 30, ölçüm 60 adım; hedef ≤ 8.0 ms/adım |
| `resting_200_bodies_3d` | `10×10×2` 3D ızgara uyuduktan sonra erken çıkış adımı; aynı sahnenin aktif hali ile oran | Uyku ölçümü 300 adım, aktif referans 20 adım; hedef ≤ %20 |
| `ccd_bullets_3d` | 3 continuous 3D mermi (`120 m/s`), `1 cm` kalınlığında iki statik duvar | Isınma 20, ölçüm 120 adım |

Fiziksel çıktının korunduğu, `WorldStateHash` ile doğrulanır: dense sahne
hash'i `0x233102cbe0e81d40` ve 50 kutu hash'i `0xce9ecd8a58fcba37` tüm
optimizasyon aşamalarında sabit kalmıştır.

## Önce/sonra sonuçları

Aynı makine, derleyici ve preset ile ölçülen ilk (optimizasyon öncesi) ve son
(optimizasyon sonrası) değerler:

| Senaryo | Önce | Sonra | İyileşme | Hash / checksum |
|---|---:|---:|---:|---|
| `dense_1000_bodies` | 1.6060 ms/adım | 1.3948 ms/adım | −%13.2 | `0x233102cbe0e81d40` (sabit) |
| `resting_1000_bodies` (uyuyan) | 0.00113 ms/adım | 0.00119 ms/adım | ölçüm gürültüsü | — |
| `resting_1000_bodies` (aktif) | ~1.00–1.23 ms/adım | 1.0177 ms/adım | — | — |
| `resting_1000_bodies` oranı | ~%0.11 | %0.12 | ≤ %20 bütçesi içinde | — |
| `stack_50_boxes` | 0.0353 ms/adım | 0.0324 ms/adım | −%8.2 | `0xce9ecd8a58fcba37` (sabit) |
| `broadphase_1000_pairs` (sorgu) | 0.22922 ms/sorgu | 0.20023 ms/sorgu | −%12.6 | 3792 çift |
| `broadphase_1000_pairs` (rebuild) | 0.12029 ms/adım | 0.01011 ms/adım | −%91.6 | — |
| `narrowphase_box_box_200k` | 0.00013 ms/çağrı | 0.00011 ms/çağrı | −%15.4 | 171432 |
| `ccd_bullets_phase05` | ~0.00027–0.00030 ms/adım | 0.00030 ms/adım | ölçüm gürültüsü | finite |

Uyuyan sahne adımı erken çıkış yoluyla çalıştığı için mikro saniye
mertebesindedir; iki küçük değer arasındaki fark ölçüm gürültüsüdür, bağlayıcı
olan `solvedContactConstraints == 0`, `awakeBodies == 0` sayaçları ve ≤ %20
oranıdır. Uyku ölçümünde sayaçların erken çıkış adımına ait olması için
uyandırma/yeni uyku adımından sonra bir adım daha atılır (`solved 0`).

## Yapılan optimizasyonlar

Her aşamada tüm fizik testleri aynı toleranslarla yeşil kalmış ve yukarıdaki
hash'ler değişmemiştir.

1. **Geniş faz (Sweep-and-Prune):**
   - `Broadphase` içine sıralı proxy kimliği (`sortedIds_`) eklendi; `AddProxy`
     `lower_bound` ile ekler, `RemoveProxy` siler, `ContainsProxy` ikili arama
     yapar. Böylece `ComputePairs` çıktısı deterministik sırada kalırken proxy
     ekleme/silme ve sorgu maliyeti düştü.
   - `ComputePairs` sıralamada `std::sort` kullanır; proxy yeniden kurulumu
     (her adımda `Clear` + `AddProxy`) `0.12029 → 0.00893 ms/adım`.
2. **Dar faz ve AABB:**
   - `src/collision/collision_internal.hpp` içinde `detail::ComputeWorldAabbTrusted`
     ve `detail::CollideTrusted` eklendi. `World::Step` içindeki geniş/dar faz
     hot path'i, dünyaya kabul edilmiş geçerli şekiller için tekrar doğrulama
     yapmadan bu güvenilir (trusted) sürümleri kullanır; public `Collide` ve
     `ComputeWorldAabb` doğrulamayı korur.
   - `narrowphase.cpp` içinde `PolygonView` ve önceden hesaplanmış kenar
     normalleri kullanıldı (`MakeBoxWorldPolygon`, `MakePolygonStorage`,
     `MakePolygonVertices`); poligon–poligon çarpışması dönüşüm başına yeniden
     normal hesaplamaz.
3. **Bellek rezervasyonu:**
   - `World::Impl::ReserveForCount` küçük dünyalarda (`<= 64`) O(n²) çift
     kapasitesini, büyük dünyalarda `count * 32` çift/çözüm/temas slotunu
     kullanır; `events` ve warm-start `cache` 2× genişletilir. Böylece 1000
     cisimli sahnede ~500k yerine ~32k slot rezerve edilir; ısınma sonrası
     `Step` sıfır heap tahsisi yapar.
4. **Snapshot ve debug API:**
   - Snapshot codec'i little-endian, sürümlü ve FNV-1a checksum'lıdır; yükleme
     geçici `Impl` üzerinde doğrular ve hata halinde dünyayı değiştirmez.
   - `World::DrawDebug` slot sırasıyla deterministik çalışır ve callback
     dışında tahsis yapmaz.

## Bütçe doğrulaması (Release)

| Bütçe | Hedef | Ölçülen | Durum |
|---|---|---|---|
| 2D final (`perf_1000_bodies_2d`) | ≤ 4.0 ms/adım | 1.3948 ms/adım (`vectors_bench`), 1.4635 ms/adım (`vectors_phase06_check`) | Karşılandı |
| Uyuyan sahne oranı (`perf_resting_1000_low_power`) | ≤ %20, `solvedContactConstraints == 0`, `awakeBodies == 0` | %0.12 (`vectors_bench`), %0.12 (`vectors_phase06_check`), sayaçlar 0 | Karşılandı |
| Isınma sonrası tahsis (2D) | 0 heap tahsisi | 300 adımda 0 (`steady_state_step_zero_allocations`) | Karşılandı |
| 3D final (Faz 8, `perf_500_bodies_3d`) | ≤ 8.0 ms/adım | 6.0147 ms/adım (`vectors_phase08_check`; 501 cisim, 2000 temas/çözülen) | Karşılandı |
| 3D uyuyan sahne oranı (`perf_resting_3d_low_power`) | ≤ %20, `solvedContactConstraints == 0`, `awakeBodies == 0` | %0.01 (0.00022 ms/adım uyuyan vs 2.2321 ms/adım aktif), sayaçlar 0 | Karşılandı |
| 3D final (Faz 9, `perf_500_bodies_3d_final`) | ≤ 8.0 ms/adım | 6.3173 ms/adım (`vectors_phase09_check`; 501 cisim, 2000 temas/çözülen), 6.2843 ms/adım (`vectors_bench dense_500_bodies_3d`) | Karşılandı |
| 3D uyuyan sahne oranı (`perf_resting_3d_low_power_final`) | ≤ %20, `solvedContactConstraints == 0`, `awakeBodies == 0` | %0.01 (0.00022 ms/adım uyuyan vs 2.3844 ms/adım aktif `vectors_phase09_check`; 2.2804 ms/adım `vectors_bench`), sayaçlar 0 | Karşılandı |
| Isınma sonrası tahsis (3D) | 0 heap tahsisi | 300 aktif adımda 0 (`steady_state_step_zero_allocations_3d`, 22 temas/22 çözülen) | Karşılandı |

## Faz 8 — 3D dinamik ölçümleri (Release)

3D bütçeleri `vectors_phase08_check` içinde `VECTORS_PHASE08_ENABLE_TIMING` yalnızca Release
derlemesinde açıkken zorunludur; `dev` ve `sanitize` derlemelerinde fonksiyonel kontroller
çalışır, yalnızca süre/oran eşikleri `[SKIP]` işaretlenir. Ölçümler tek iş parçacığında
`std::chrono::steady_clock` ile alınır; ısınma adımları ortalamaya dahil edilmez.

- **`perf_500_bodies_3d`:** `BuildDenseBoxGrid3D` varsayılanlarıyla `10×10×5 = 500` dinamik
  kutu + 1 statik zemin (`spacing = 0.95 m`, `halfExtent = 0.45 m`, `firstCenterY = 1.0 m`,
  kutu sürtünmesi `0.5`, zemin sürtünmesi `0.6`, restitution `0`). Sahne yaklaşık 20. adımda
  zemine temas eder, 5 katmanlı yoğun temas penceresinde `2000` temas noktası/çözülen kısıt
  üretir ve yaklaşık 105. adımda uykuya oturur. Bu nedenle ölçüm penceresi deterministik aktif
  aralığın içinde tutulur: **30 ısınma + 60 ölçüm adımı** (`dt = 1/60 s`).
  - Varsayılan tohum `6840227782638526189`: **6.0147 ms/adım** ≤ 8.0 ms/adım (501 cisim,
    2000 temas, 2000 çözülen). `--seed 12345` çalıştırmasında 6.0959 ms/adım; tekrarlanan
    koşularda ortalama 6.0–6.4 ms/adım bandında kalır (OS kaynaklı tekil sıçramalar ortalamayı
    sınırın üzerine taşımadı).
- **`perf_resting_3d_low_power`:** `10×10×2 = 200` dinamik kutu + 1 statik zemin
  (`spacing = 0.92 m`, `firstCenterY = 0.46 m`). Sahne 121 adımda tamamen uyur; bir adım daha
  atılarak erken çıkış doğrulanır. 300 uyuyan adım ortalaması **0.00022 ms/adım**, aynı sahnenin
  aktif hali (5 ısınma + 20 ölçüm adımı) **2.2321 ms/adım**; oran **%0.01 ≤ %20**. Uyuyan adımda
  `solvedContactConstraints == 0`, `awakeBodies == 0`, `solverIterations == 0` tüm presetlerde
  doğrulanır.
- **İterasyon bütçesi:** 3D'de `kVelocityIterations3D = 40` kullanılır. 20 iterasyonda 10
  kutuluk referans yığın 15 saniyede kararlı uyumaz (0.867 m sürüklenme); 40 iterasyonda
  `stack_10_boxes_3d_stable_15s` 0.0377 m sürüklenme ve 0.0241 m penetrasyonla uyur ve 500
  cisim bütçesi yukarıdaki gibi karşılanır. Gerekçe ve ölçüm `docs/adr/0007-3d-dynamics-joints-and-sandbox.md`
  içindedir; 2D `kVelocityIterations = 20` değiştirilmemiştir.

## Faz 9 — 3D CCD, sağlamlaştırma ve final ölçümleri (Release)

3D final bütçeleri `vectors_phase09_check` içinde `VECTORS_PHASE09_ENABLE_TIMING`
yalnızca Release derlemesinde açıkken zorunludur; `dev` ve `sanitize`
derlemelerinde fonksiyonel kontroller çalışır, yalnızca süre/oran eşikleri
`[SKIP]` işaretlenir. Ölçümler tek iş parçacığında `std::chrono::steady_clock`
ile alınır; ısınma adımları ortalamaya dahil edilmez.

- **`dense_500_bodies_3d` / `perf_500_bodies_3d_final`:** Varsayılan tohum
  `6840227782638526189` ile `vectors_bench` **6.2843 ms/adım** (501 cisim, 2000
  temas, 2000 çözülen, 500 geniş faz çifti, 40 iterasyon, son hash
  `0x9f3ee0bd59656e13`); `vectors_phase09_check` **6.3173 ms/adım** ≤ 8.0
  ms/adım (tekrarlanan koşuda 7.4120 ms/adım; bant 6.0–7.5 ms, bütçe altında).
- **`resting_200_bodies_3d` / `perf_resting_3d_low_power_final`:** Sahne 121
  adımda tamamen uyur. `vectors_bench` 300 uyuyan adım **0.00022 ms/adım** vs
  aktif **2.2804 ms/adım** (`%0.01`); `vectors_phase09_check` 300 uyuyan adım
  **0.00022 ms/adım** vs aktif **2.3844 ms/adım** (`%0.01`). Her iki sahada
  uyuyan adımda `solvedContactConstraints == 0`, `awakeBodies == 0` ve
  `solverIterations == 0` doğrulanır.
- **`ccd_bullets_3d`:** 3 continuous mermi + 2 ince duvar, 120 ölçüm adımı
  **0.00625 ms/adım** (son adımda 0 temas, tüm cisimler sonlu).
- **3D sıfır tahsis:** `steady_state_step_zero_allocations_3d` 200 hareketli
  dinamik kutu + 5 statik engelli arenada 5 ısınma adımından sonra 300 aktif
  adımda `0` heap tahsisi ölçtü (son adımda 22 temas / 22 çözülen).
- **Sağlamlaştırma (varsayılan tohum):** `fuzz_3d_100_random_scenes_no_nan`
  100 sahne × 120 adım sonlu kaldı (maks `|konum| = 21.427 m`, maks hız
  `23.701 m/s`, maks açısal hız `27.625 rad/s`); `fuzz_3d_determinism_replay`
  iki kopyada aynı son hash'i `0x6ef8c9a8b3330671` üretti;
  `stack_10_boxes_3d_stable_30s` 10/10 kutuyu uyuttu (maks penetrasyon
  `0.02407 m`, sürüklenme `0.03770 m`, en düşük merkez `0.4484 m`).

## Notlar ve riskler

- Ölçümler duvar saatiyle alınır; aynı makinede bile ±%5–10 dalgalanma
  görülebilir. Bağlayıcı kapılar `vectors_phase06_check`,
  `vectors_phase08_check` ve `vectors_phase09_check` Release çalıştırmaları,
  sıfır tahsis sayaçları (2D ve 3D) ve `WorldStats` iş sayaçlarıdır.
- 3D ölçümleri hem `vectors_phase08_check`/`vectors_phase09_check` check
  exe'lerinden hem de `vectors_bench` (`dense_500_bodies_3d`,
  `resting_200_bodies_3d`, `ccd_bullets_3d`) senaryolarından alınmıştır.
- Gerçek güç/enerji ölçümü (ör. RAPL) bu ortamda alınmamıştır; düşük güç
  göstergesi CPU adım süresi, uyuyan sahnede sıfır çözücü işi ve sıfır
  tahsistir (2D ve 3D sıfır tahsis kapıları doğrulandı).
- `ReserveForCount` büyük dünyalarda `count * 32` slot ayırır; tüm cisimlerin
  aynı noktada üst üste olduğu patolojik sahnede ilk adımda bir kez büyüme
  olabilir. Normal temas yoğun sahneler ve check/bench senaryoları bu sınırın
  altındadır.
