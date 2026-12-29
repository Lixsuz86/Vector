# Faz 6 — 2D performans, düşük güç ve üretim hazırlığı check exe'si

`vectors_phase06_check`, 2D motorun ısınmış adımda sıfır heap tahsisi yaptığını, 1000 cisimlik geniş fazın brute-force oracle ile birebir aynı çiftleri ürettiğini, 50 kutuluk yığının 10 saniye kararlı kaldığını, snapshot/replay'in deterministik olduğunu ve Release performans/uyku bütçelerini headless olarak doğrular. Yalnızca `vectors` public API'si ve `vectors_example_common` kullanılır.

## Amaç

- Isınmış 100 cisimli temas yoğun dünyada ölçülen 300 `World::Step` çağrısında heap tahsisi sayısının 0 olduğunu kanıtlamak (tüm derlemelerde zorunlu).
- 1000 shuffled proxy'li geniş fazın çiftlerini ve sırasını brute-force oracle ile karşılaştırmak; proxy silme sonrası ve tekrarlı `ComputePairs` determinizmini doğrulamak.
- 50 kutuluk yığının 600 adımda (10 s) sonlu ve adlandırılmış penetrasyon/sürüklenme/zemin toleransları içinde kaldığını göstermek.
- Rastgele sahnenin snapshot'ını başka bir dünyaya yükleyip bitmap düzeyinde round-trip ve 300 adım sonunda aynı `WorldStateHash` değerini elde etmek; bozuk/kesik snapshot'ların dünyayı değiştirmeden reddedildiğini doğrulamak.
- `[perf]` 1000 dinamik cisimli temas yoğun sahnede ortalama adım süresinin Release'de ≤ 4.0 ms olduğunu ölçmek.
- `[perf]` 1000 cisim uyuduktan sonra erken çıkış adımının aktif halin ≤ %20'si olduğunu ve `solvedContactConstraints == 0`, `awakeBodies == 0` sayaçlarını doğrulamak.

## Derleme ve çalıştırma

Depo kökünden:

```powershell
cmake --preset dev
cmake --build --preset dev --target vectors_phase06_check
.\build\dev\bin\vectors_phase06_check.exe

# Yalnızca check adlarını ve perf etiketlerini listele
.\build\dev\bin\vectors_phase06_check.exe --list

# Farklı bir determinizm tohumuyla çalıştır
.\build\dev\bin\vectors_phase06_check.exe --seed 12345
```

Release ile (süre bütçeleri burada zorunludur):

```powershell
cmake --preset release
cmake --build --preset release --target vectors_phase06_check
.\build\release\bin\vectors_phase06_check.exe
```

CTest ile: `ctest --preset dev -L phase06 --output-on-failure`.

Çıkış kodu `0` = FAIL yok, `1` = en az bir FAIL, `2` = geçersiz komut satırı. Bilinmeyen argüman veya eksik/geçersiz `--seed` değeri `2` döndürür.

Debug/sanitize derlemesinde fonksiyonel kontrollerin tamamı çalışır; yalnızca `perf_1000_bodies_2d` ve `perf_resting_1000_low_power` check'lerinin süre eşiği `[SKIP]` olur (uyku sayaçları Debug'da da zorunludur). Release'de altı check'in tamamı çalışır ve skip üretmez.

## Kapsam

| Check | Ne doğrular? |
|---|---|
| `steady_state_step_zero_allocations` | 10×10 kutu ızgarası (100 dinamik + 3 statik) 60 adım ısıtılır; sonra global `operator new` sayacı açıkken 300 adım atılır ve sayaç 0 kalır. Adımlar başarılı ve tüm cisimler sonludur. |
| `broadphase_matches_oracle_1000` | `--seed` tabanlı 1000 rastgele AABB shuffled sırayla eklenir; `ComputePairs` sonucu O(n²) brute-force oracle ile aynı sayı, içerik ve sıradadır. Tekrarlı çağrı ve 7'şer atlayarak 143 proxy silme sonrası eşitlik korunur. |
| `stack_50_boxes_stable_10s` | 50 kutuluk yığın 600 adım (10 s) ilerletilir; her adımda temas penetrasyonu ölçülür. Tüm cisimler sonlu, maks penetrasyon ≤ `0.05 m`, yatay sürüklenme ≤ `0.25 m`, hiçbir kutu zeminden `0.05 m`'den fazla aşağı inmez. |
| `snapshot_replay_deterministic` | Eklemli, sensörlü, çok şekilli sahne 90 adım ısıtılır, snapshot alınır, orijinal 300 adım ilerletilir. Snapshot dolu bir dünyaya yüklenir; `SaveSnapshot` baytları bit düzeyinde aynıdır, 300 adım sonunda hash eşittir. Bozuk bayt `InvalidData`, kesik bayt `TruncatedData` ile reddedilir ve dünya değişmez. |
| `perf_1000_bodies_2d` (`[perf]`) | 50×20 ızgara (1000 dinamik + 3 statik) 60 adım ısıtıldıktan sonra 120 adım ölçülür; ortalama ≤ 4.0 ms/adım. Debug/sanitize'da yalnız süre `[SKIP]`; adım başarısı, sonluluk ve çözülen temas sayacı her derlemede doğrulanır. |
| `perf_resting_1000_low_power` (`[perf]`) | 100×10 ızgara (1000 dinamik + 3 statik) uyuyana kadar ilerletilir (en fazla 1800 adım), ardından erken çıkış adımı atılır. `solvedContactConstraints == 0`, `awakeBodies == 0`, `solverIterations == 0`, `sleepingBodies == 1000` doğrulanır. Release'de 300 uyuyan adım ölçülüp 60 aktif adım referansıyla oranlanır ve ≤ %20 istenir; Debug/sanitize'da yalnız süre/oran `[SKIP]`'tir. |

Zorunlu altı check `examples/phase06_performance_2d/main.cpp` içindedir. Sahne kurucuları `examples/common/performance_scenes.hpp` (`DenseGridOptions`, `BuildDenseBoxGrid2D`, `BuildStack50Boxes2D`), state hash `examples/common/state_hash.hpp` (FNV-1a 64-bit, pointer/padding bağımsız) dosyasındadır.

Sıfır tahsis ölçümü yalnızca ölçüm penceresi boyunca etkinleştirilen bir global `operator new`/`new[]` (nothrow, aligned ve sized delete dahil) sayacıyla yapılır; sayaç kurulum ve doğrulama kodunu etkilemez.

## Beklenen çıktı

Varsayılan tohumla Release (`dev` ile fonksiyonel sonuçlar aynıdır, süre check'leri `[SKIP]`):

```text
Vectors - Phase 06 check (2D performance and production readiness)
Seed: <varsayılan tohum>
[RUN ] steady_state_step_zero_allocations
[PASS] steady_state_step_zero_allocations — 300 steady-state steps, 0 heap allocations, ...
[RUN ] broadphase_matches_oracle_1000
[PASS] broadphase_matches_oracle_1000 — <n> post-removal pairs matched brute-force oracle over 1000 shuffled proxies
[RUN ] stack_50_boxes_stable_10s
[PASS] stack_50_boxes_stable_10s — 50 boxes stable for 10 s (max penetration ..., drift ..., max speed ..., min center y ...)
[RUN ] snapshot_replay_deterministic
[PASS] snapshot_replay_deterministic — snapshot <n> bytes round-tripped bit-exact; 300 replay steps hash 0x...
[RUN ] perf_1000_bodies_2d
[PASS] perf_1000_bodies_2d — 120 measured steps: <t> ms/step <= 4.0 ms/step (1003 bodies, ... contacts, ... solved)
[RUN ] perf_resting_1000_low_power
[PASS] perf_resting_1000_low_power — sleeping <t> ms/step vs active <t> ms/step (<r>%), solved contacts 0, awake bodies 0 after <n> settle steps
Summary: 6 passed, 0 failed, 0 skipped
```

Somut sayılar `docs/benchmarks.md` ve `docs/ROADMAP.md` Faz 6 kanıt alanında kaydedilir.

## Tolerans politikası ve sözleşmeler

Tüm tolerans ve sınırlar `examples/phase06_performance_2d/main.cpp` içinde adlandırılmış sabitlerdir:

| Sabit | Değer | Gerekçe |
|---|---|---|
| `kCheckDt` | `1/60 s` | Sabit zaman adımı; tüm senaryolar aynı adımla ilerler. |
| `kPerfDenseBudgetMs` | `4.0 ms/adım` | Roadmap 2D final bütçesi (Release zorunlu). |
| `kSleepingRatioBudget` | `%20` | Roadmap uyuyan sahne bütçesi: uyuyan adım ≤ aktif halin %20'si. |
| `kZeroAllocWarmupSteps` / `kZeroAllocMeasuredSteps` | `60` / `300` | Rezervasyonların oturması ve roadmap'teki 300 adımlık ölçüm penceresi. |
| `kBroadphaseBodyCount` | `1000` | Roadmap'teki 1000 cisimlik oracle kapsamı. |
| `kStackSteps` | `600` | `1/60 s` adımla 10 saniyelik yığın kararlılığı. |
| `kStackPenetrationTolerance` | `0.05 m` | Yerleşme darbeleri sırasında temas başına izin verilen en büyük geçici penetrasyon. |
| `kStackDriftTolerance` | `0.25 m` | 50 kutuluk yığının 10 s'deki en büyük yatay kayması. |
| `kStackFloorPenetrationTolerance` | `0.05 m` | Hiçbir kutunun zeminden bu paydan fazla aşağı kaymaması. |
| `kSnapshotWarmupSteps` / `kSnapshotReplaySteps` | `90` / `300` | Isınmış eklemli state ve 300 adımlık deterministik replay penceresi. |
| `kSettleLimitSteps` | `1800` | 1000 cisimlik yatay ızgaranın uyuması için 30 s üst sınırı. |

Snapshot formatı sürümlü (`kSnapshotFormatVersion = 1`), little-endian ve FNV-1a checksum'lıdır; ayrıntı `docs/API_2D.md` ve ADR-009'dadır. Posizyon düzeltmesi split impulse (ADR-003), çözücü 20 hız iterasyonu (ADR-005) kullanır.

## İlgili sandbox sahnesi

`vectors_sandbox.exe --scene phase06_2d_gallery` (veya `--scene gallery`, tuş `8`) tüm 2D özellikleri tek dioramada birleştirir: yığın, rampa, restitution sırası, sarkaç, zincir, motorlu sürgü, sensör pedi ve CCD şeridi. Debug çizimi artık public `World::DrawDebug` callback'i üzerinden yapılır (`B` AABB, `P` geniş faz çiftleri, `C` temas noktaları/normalleri). `--smoke` sekiz sahnenin tamamını OpenGL 3.3 Core bağlamında doğrular; sandbox görsel demodur, resmi kanıt bu check exe'si ve CTest paketidir.
