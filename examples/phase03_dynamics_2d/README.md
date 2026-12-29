# Faz 3 — 2D dinamik MVP check exe'si

`vectors_phase03_check`, 2D katı cisim dünyasının (`World`) dinamik davranışını, malzeme kurallarını, temas çözücüsünü ve performans bütçesini headless olarak doğrular. Yalnızca `vectors` public API'si ve `vectors_example_common` kullanılır.

## Amaç

- Serbest düşüş, eğik atış ve sabit hızlı kinematic taşımayı analitik çözümlerle karşılaştırmak.
- Esnek çarpışmada momentum ve kinetik enerji korunumunu, restitution katsayısının ayrılma hızına etkisini ve restitution hız eşiğini doğrulamak.
- Coulomb sürtünmesiyle durma mesafesini analitik `v0^2 / (2 * mu * g)` tahminiyle karşılaştırmak.
- 10 kutuluk yığının 10 saniye boyunca penetrasyon, sürüklenme ve hız sınırları içinde kararlı kaldığını ve hiçbir cisimde NaN/sonsuz değer oluşmadığını göstermek.
- Aynı tohumlu sahnenin iki kez çalıştırıldığında bit düzeyinde aynı durum hash'ini ürettiğini doğrulamak.
- 200 dinamik cisimlik temas yoğun sahnede Release'de ortalama adım süresinin <= 8.0 ms bütçesine uyduğunu ölçmek; Debug/sanitize'da yalnızca süre kısmı `[SKIP]` olur, fonksiyonel kontroller yine çalışır.
- Gövde/malzeme doğrulaması, kuvvet/tork/impuls ilişkileri ve handle geçersizleşmesini denetlemek.

## Derleme ve çalıştırma

Depo kökünden:

```powershell
cmake --preset dev
cmake --build --preset dev --target vectors_phase03_check
.\build\dev\bin\vectors_phase03_check.exe

# Yalnızca check adlarını ve [perf] etiketini listele
.\build\dev\bin\vectors_phase03_check.exe --list

# Farklı bir determinizm tohumuyla çalıştır
.\build\dev\bin\vectors_phase03_check.exe --seed 12345
```

Release ile (performans bütçesi zorunlu):

```powershell
cmake --preset release
cmake --build --preset release --target vectors_phase03_check
.\build\release\bin\vectors_phase03_check.exe
```

CTest ile: `ctest --preset dev -L phase03 --output-on-failure`.

Çıkış kodu `0` = FAIL yok, `1` = en az bir FAIL, `2` = geçersiz komut satırı. Bilinmeyen argüman veya eksik `--seed` değeri `2` döndürür.

## Kapsam

| Check | Ne doğrular? |
|---|---|
| `free_fall_analytic` | `g = -9.81 m/s^2` altında 1 s serbest düşüşte yarı-örtük Euler konumu, analitik konum ve hızla tolerans içinde; istatistikler güncel. |
| `projectile_motion_analytic` | `v0 = (6, 8) m/s` eğik atışında tepe noktası ve menzil analitik parabolla uyumlu, son konum sonlu. |
| `kinematic_transport_analytic` | Sabit doğrusal/açısal hızlı kinematic cismin konumu ve açısı analitik; kuvvet reddedilir, yerçekimi etkilemez. |
| `elastic_collision_momentum_and_energy` | `e = 1` kafa kafaya çarpışmada momentum ve kinetik enerji korunur, hızlar ters döner. |
| `restitution_coefficient_behavior` | `e = 0, 0.5, 0.85` için ayrılma hızı `-e * yaklaşma hızı`; `1.0 m/s` altındaki yaklaşmada restitution sıfırlanır, momentum korunur. |
| `friction_stopping_distance` | Yatay zeminde `mu = 0.5`, `v0 = 2 m/s` kayan kutu için durma mesafesi analitik tahminle uyumlu ve hız sıfırlanır. |
| `stack_10_boxes_stable_10s` | 10 kutu 600 adım (10 s) sonunda penetrasyon, yatay sürüklenme, hız ve yığın yüksekliği tolerans içinde; temas/sayaçlar tutarlı. |
| `deterministic_repeatability` | CLI tohumuyla kurulan 12 dinamik cisimlik sahnenin iki bağımsız kopyası aynı adım dizisinden sonra aynı durum hash'ini üretir. |
| `perf_200_bodies_2d` | `[perf]` 3 statik + 200 dinamik kutu (10x20 ızgara), 60 ısınma + 120 ölçüm adımı; Release'de ortalama <= 8.0 ms/adım, temas sayısı ve sonluluk kontrolü. Debug/sanitize'da yalnızca süre `[SKIP]`. |
| `body_material_validation_and_forces` | Malzeme karışımı, geçersiz gövde/malzeme girdilerinin açık reddi, kütle/eylemsizlik, kuvvet/tork temizliği, impuls-at-point ve handle geçersizleşmesi. |

Zorunlu 9 check'e ek olarak `body_material_validation_and_forces` eklenmiştir.

## Beklenen çıktı

Varsayılan tohumla Release:

```text
Vectors - Phase 03 check (2D dynamics MVP)
Seed: 6840227782638526189
[RUN ] free_fall_analytic
[PASS] free_fall_analytic — free fall matches analytic trajectory within O(g*dt*t) error
[RUN ] projectile_motion_analytic
[PASS] projectile_motion_analytic — projectile apex and range agree with analytic parabola
[RUN ] kinematic_transport_analytic
[PASS] kinematic_transport_analytic — constant-velocity kinematic body matches analytic transport
[RUN ] elastic_collision_momentum_and_energy
[PASS] elastic_collision_momentum_and_energy — head-on elastic collision conserves momentum and energy
[RUN ] restitution_coefficient_behavior
[PASS] restitution_coefficient_behavior — restitution matches e times approach speed and conserves momentum
[RUN ] friction_stopping_distance
[PASS] friction_stopping_distance — Coulomb friction stopping distance matches v0^2/(2*mu*g)
[RUN ] stack_10_boxes_stable_10s
[PASS] stack_10_boxes_stable_10s — 10-box stack stays stable for 10 s with bounded penetration/drift
[RUN ] deterministic_repeatability
[PASS] deterministic_repeatability — two identical seeded runs produced identical state hash
[RUN ] perf_200_bodies_2d
[PASS] perf_200_bodies_2d — 200 dynamic bodies average 0.428017 ms/step <= 8.0 ms with 400 contacts
[RUN ] body_material_validation_and_forces
[PASS] body_material_validation_and_forces — validation rejects invalid bodies; forces, impulses and handles behave
Summary: 10 passed, 0 failed, 0 skipped
```

Ölçülen ortalama donanıma ve çalıştırmaya göre değişir; bütçe `8.0 ms/adım`'dır. Debug/sanitize derlemesinde `perf_200_bodies_2d` satırı `[SKIP] perf_200_bodies_2d — timing budget 8.0 ms is enforced only in Release builds` olur ve özet `9 passed, 0 failed, 1 skipped` çıkar. `--list` her satırda bir check adı yazar; `perf_200_bodies_2d` satırının sonunda sekme ile `[perf]` etiketi bulunur.

## Tolerans politikası ve sözleşmeler

Tüm toleranslar `examples/phase03_dynamics_2d/main.cpp` içinde adlandırılmış sabitlerdir:

| Sabit | Değer | Gerekçe |
|---|---|---|
| `kFreeFallTolerance` | 0.04 m | Yarı-örtük Euler konum hatası `O(g * dt * t)`; `dt = 1/240 s`, `t = 1 s` için ~0.041 m. |
| `kProjectileTolerance` | 0.05 m | Aynı Euler hatası tepe/menzil ve 2 s sonundaki x konumu için; 480 adımda birikimli sapma. |
| `kKinematicTolerance` | 1e-4 m (ve rad) | Kinematic taşıma kapalı formda doğrusaldır; yalnızca float birikimli yuvarlama. |
| `kVelocityTolerance` | 0.02 m/s | Serbest düşüş hızı ve restitution ayrılma hızı; impuls çözümü ve hız eşiği sınırındaki küçük artıklar. |
| `kMomentumTolerance` | 2e-3 kg·m/s | Eşit-zıt impuls çifti momentumu korur; etkin kütle ve sıralı impulsun float yuvarlaması. |
| `kEnergyTolerance` | 5e-3 J | `e = 1` esnek çarpışmada kinetik enerji; iterasyon ve float yuvarlaması. |
| `kCollisionChangeThreshold` | 1e-3 m/s | Temas adımını, temas öncesi sabit hızdan belirgin sapma olarak algılamak için. |
| `kFrictionStopSpeed` | 0.02 m/s | Kutu durmuş sayılmadan önce kalan düşük hız eşiği; durma anı ayrık adımlarla belirlenir. |
| `kFrictionDistanceTolerance` | 0.02 m | Ayrık Coulomb sürtünmesi ve `kLinearSlop` kaynaklı durma mesafesi farkı. |
| `kStackPenetrationTolerance` | 0.02 m | Split impulse `kLinearSlop` (0.002 m) ve sonlu iterasyon artığı üzerinde güvenli üst sınır. |
| `kStackDriftTolerance` | 0.05 m | Yatay sürüklenme; simetrik temaslarda sayısal asimetri ve sıcak başlangıç artığı. |
| `kStackVelocityTolerance` | 0.05 m/s | Dinlenen yığında kalan mikro hız; split impulse gerçek hızları değiştirmez. |
| `kStackHeightTolerance` | 0.05 m | 10 kutuluk yığının toplam penetrasyon birikimi üst sınırı. |
| `kValidationTolerance` | 1e-4 | Birim ölçeğinde kütle/kuvvet/impuls doğrulamaları; float işlem yuvarlaması. |
| `kPerfBudgetMs` | 8.0 ms | Roadmap'teki bağlayıcı 2D MVP bütçesi; yalnızca Release'de uygulanır. |

Ek sözleşmeler:

- Çözücü sabitleri `include/vectors/world/world.hpp` içindedir ve `docs/adr/0003-2d-contact-solver-and-position-correction.md` ile belgelenmiştir.
- Serbest düşüş/atış analitik karşılaştırmaları ve korunum yasaları adlandırılmış toleranslarla yapılır; kayan nokta `==` ile karşılaştırılmaz.
- Her sahnede sonlu olmayan (NaN/sonsuz) değer kontrol edilir.

## İlgili sandbox sahneleri

Görsel inceleme için `vectors_sandbox` (`sandbox/README.md`):

- `phase03_stack` — `stack_10_boxes_stable_10s` check'inin görsel karşılığı; 10 kutuluk yığın.
- `phase03_ramp` — eğimli rampa üzerinde kutu/daire karışımı; sürtünme davranışı.
- `phase03_restitution` — farklı restitution değerlerine sahip dairelerle sekme davranışı.

Sandbox yalnızca `vectors` public API'sini kullanır; check exe'sinin yerini tutmaz. `vectors_sandbox.exe --smoke` OpenGL 3.3 Core bağlamında üç sahnenin de çizilebildiğini doğrular.

## İlgili dosyalar

- `include/vectors/dynamics/{material,body}.hpp`, `include/vectors/world/world.hpp`
- `src/dynamics/{material,body}.cpp`, `src/world/world.cpp`
- `tests/unit/dynamics/`, `tests/scenarios/dynamics_scenario_test.cpp`
- `docs/adr/0003-2d-contact-solver-and-position-correction.md`, `docs/adr/0004-sandbox-render-stack.md`
- `sandbox/`
