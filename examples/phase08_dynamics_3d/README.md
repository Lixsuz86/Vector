# Faz 8 — 3D dinamik, eklemler ve 3D sandbox check exe'si

`vectors_phase08_check`, 3D sabit adımlı dinamik dünyayı (`World3`), 3D temas çözücüsünü, 3D eklemleri, sorguları, ada/uyku davranışını, determinizmi ve performans bütçelerini headless olarak doğrular. Yalnızca `vectors` public API'si ve `vectors_example_common` kullanılır; iç başlıklara erişilmez. 2D API'si ve testleri korunur; 3D CCD (Faz 9) bu fazın kapsamı dışındadır.

## Amaç

- 3D serbest düşüş ve eğik atışı analitik çözümle; 3D temas normali boyunca restitution'ı, momentum korunumunu ve teğetsel hız sürekliliğini doğrulamak.
- Eğik düzlemde kutu sürtünmesini analitik yavaşlama ve durma mesafesiyle karşılaştırmak.
- 10 kutuluk 3D yığını 15 saniye kararlı tutmak; penetrasyon, yatay sürüklenme, zemin altına batmama ve uyku durumunu ölçmek.
- `BallSocket`, `Hinge`, `Slider`, `Distance` ve `Fixed` eklemlerini sarkaç, limit, motor, yük ve zincir senaryolarıyla doğrulamak.
- Aynı tohumlu 3D sahnenin iki ayrı `World3` kopyasında bit düzeyinde aynı son durum hash'ini üretmesini doğrulamak.
- 500 dinamik cisimli temas yoğun 3D sahnede ortalama adım süresini Release'de `<= 8.0 ms/adım`, uyuyan 3D sahnede adım süresini aynı sahnenin aktif halinin `<= %20`'si olarak sınırlamak; uyuyan sahnede `solvedContactConstraints == 0` ve `awakeBodies == 0` sayaçlarını tüm presetlerde doğrulamak.

## Derleme ve çalıştırma

Depo kökünden:

```powershell
cmake --preset dev
cmake --build --preset dev --target vectors_phase08_check
.\build\dev\bin\vectors_phase08_check.exe

# Yalnızca check adlarını ve [perf] etiketlerini listele
.\build\dev\bin\vectors_phase08_check.exe --list

# Farklı bir determinizm tohumuyla çalıştır
.\build\dev\bin\vectors_phase08_check.exe --seed 12345
```

Release ile (zamanlama bütçeleri zorunlu):

```powershell
cmake --preset release
cmake --build --preset release --target vectors_phase08_check
.\build\release\bin\vectors_phase08_check.exe
```

CTest ile: `ctest --preset dev -L phase08 --output-on-failure` (test adı `phase08.check`, etiketi `phase08`, zaman aşımı 60 s).

Çıkış kodu `0` = FAIL yok, `1` = en az bir FAIL, `2` = geçersiz komut satırı (bilinmeyen argüman veya eksik/geçersiz `--seed` değeri dahil). Varsayılan tohum `6840227782638526189`'dur.

`dev` ve sanitize derlemelerinde performans check'leri fonksiyonel şartları çalıştırır, yalnızca süre eşiğini `[SKIP]` olarak işaretler:

- `perf_500_bodies_3d`: ısınma ve ölçüm adımları çalışır, 8.0 ms eşiği Release'e özeldir.
- `perf_resting_3d_low_power`: sahne uykuya oturtulur, `solvedContactConstraints == 0` ve `awakeBodies == 0` doğrulanır; uyku/aktif süre oranı eşiği Release'e özeldir.

## Kapsam

| Check | Ne doğrular? |
|---|---|
| `free_fall_and_projectile_3d_analytic` | Sıfır damping ile iki serbest cisim 180 adım (`dt = 1/240 s`): düşen cismin hızı `-9.81*t` ve yarı-implicit Euler ayrık konumu; eğik atışın x/y/z konumu ve hız bileşenleri; yanal hızlar `<= 1.0e-3 m/s`. |
| `restitution_and_momentum_3d_oblique` | Sıfır yerçekiminde eşit/aktif kütleli iki kürenin eğik 3D çarpışması: restitution `0.8` ile normal ayrılma hızı, toplam momentum hatası `<= 0.02` ve teğetsel göreli hız hatası `<= 0.03`. |
| `friction_incline_3d` | `15°` eğimde `mu = 0.45`, başlangıç hızı `2 m/s`: `t = 0.5 s` hızı ve durma mesafesi analitik Coulomb yavaşlamasıyla karşılaştırılır; kutu rampada kalır ve durur. |
| `stack_10_boxes_3d_stable_15s` | 10 kutuluk dikey yığın 900 adım (`15 s`): maksimum penetrasyon `<= 0.08 m`, yatay sürüklenme `<= 0.25 m`, en düşük merkez `y >= 0.40 m`; yığın uyur (`sleepingBodies == 10`, `awakeBodies == 0`) ve uyuyan adımda çözülen temas `0`'dır. |
| `ball_socket_pendulum_3d` | `1 m` uzunlukta 3D küresel sarkaç `4 s` (`dt = 1/240 s`): bağlantı uzunluğu hatası `<= 0.03 m`, normalize enerji sürüklenmesi `<= 0.08`. |
| `hinge_limit_and_motor_3d` | Menteşe dikey eksende dönmeyi kilitler; motor hedef açısal hıza `0.05 rad/s` içinde yakınsar; açı limiti aşılmaz (`<= 0.08 rad` tolerans) ve limitte durur. |
| `slider_limit_and_motor_3d` | Kaydırıcı dikey eksenleri kilitler; motor hedef doğrusal hıza `0.05 m/s` içinde yakınsar; çeviri limiti aşılmaz (`<= 0.08 m` tolerans) ve limitte durur; dik hızlar `<= 0.03 m/s`. |
| `jointed_chain_or_ragdoll_3d_stable` | Statik çapaya 7 adet küresel eklemli halka 10 saniye simüle edilir: tüm eklemler sağlam, tüm cisimler sonlu, maksimum bağlantı noktası hatası `<= 0.15 m`. |
| `distance_and_fixed_joints_3d_stable` | Yük altında (`100 N` aşağı kuvvet + yanal hız) mesafe eklemi uzunluğu `<= 0.05 m` hatayla korur; `Fixed` eklem `<= 0.04 m` bağlantı ve `<= 0.10 rad` dönüş hatasıyla kilitler. |
| `determinism_3d_repeatability` | Sabit tohumlu sahne (yığın, rastgele küreler, sarkaç, distance zinciri, hinge ve slider motor/limit, sensör) iki dünyada 180 adım koşulur; `WorldStateHash` (cisim, eklem, temas ve olay durumu) birebir aynıdır. |
| `perf_500_bodies_3d` `[perf]` | 501 cisim (500 dinamik kutu + zemin), 5 katmanlı yoğun ızgara: 30 ısınma + 60 ölçüm adımı; Release'de ortalama `<= 8.0 ms/adım`, sahne sonlu ve çözülen temas `> 0`. Debug/sanitize'da süre eşiği `[SKIP]`. |
| `perf_resting_3d_low_power` `[perf]` | 201 cisim (200 dinamik kutu + zemin) uykuya oturur; uyuyan adımda `solvedContactConstraints == 0`, `awakeBodies == 0`, `solverIterations == 0` tüm presetlerde doğrulanır. Release'de 300 uyuyan adımın ortalaması, aktif referansın (5 ısınma + 20 ölçüm adımı) ortalamasının `<= %20`'sidir. |

## Beklenen çıktı

`release` çıktısından örnek (güncel ölçüm; sayısal alanlar platform/derleyiciye göre küçük farklılık gösterebilir):

```text
Vectors - Phase 08 check (3D dynamics, joints and queries)
Seed: 6840227782638526189
[RUN ] free_fall_and_projectile_3d_analytic
[PASS] free_fall_and_projectile_3d_analytic — 180 steps: max velocity error 0.000007 m/s, max position error 0.000011 m at t=0.750 s
[RUN ] restitution_and_momentum_3d_oblique
[PASS] restitution_and_momentum_3d_oblique — normal approach -2.9894 m/s -> separation 2.3915 m/s (expected 2.3915), momentum error 0.000000, tangent error 0.000000
[RUN ] friction_incline_3d
[PASS] friction_incline_3d — mu 0.45, analytic decel 1.7251 m/s^2; speed@0.5s 1.1375 vs 1.1375, stop distance 1.1428 vs 1.1594 m
[RUN ] stack_10_boxes_3d_stable_15s
[PASS] stack_10_boxes_3d_stable_15s — 10 boxes stable for 15 s (max penetration 0.02407 m, drift 0.03770 m, min center y 0.4484 m, max speed 0.00000 m/s, sleeping 10/10)
[RUN ] ball_socket_pendulum_3d
[PASS] ball_socket_pendulum_3d — 4 s pendulum: max anchor error 0.000831 m, max normalized energy drift 0.007499
...
[RUN ] perf_500_bodies_3d
[PASS] perf_500_bodies_3d — 60 measured steps: 6.0147 ms/step <= 8.0 ms/step (501 bodies, 2000 contacts, 2000 solved)
[RUN ] perf_resting_3d_low_power
[PASS] perf_resting_3d_low_power — sleeping 0.00022 ms/step vs active 2.2321 ms/step (0.01%), solved contacts 0, awake bodies 0 after 121 settle steps
Summary: 12 passed, 0 failed, 0 skipped
```

`dev` ve sanitize'da aynı komut `Summary: 10 passed, 0 failed, 2 skipped` verir (iki `[perf]` check'inin yalnızca süre eşiği atlanır).

## Tolerans politikası ve sabitler

Tüm toleranslar `examples/phase08_dynamics_3d/main.cpp` içinde adlandırılmış sabitlerdir:

| Sabit | Değer | Gerekçe |
|---|---|---|
| `kCheckDt` / `kAnalysisDt` | `1/60 s` / `1/240 s` | Oyun adımı ve analitik doğrulama için küçük sabit adım. |
| `kVelocityTolerance` | `1.0e-2 m/s` | Serbest düşüş hızı analitik karşılaştırması. |
| `kLateralVelocityTolerance` | `1.0e-3 m/s` | Yanal hız sıfır kalma kontrolü. |
| `kPositionTolerance` | `2.0e-2 m` | Ayrık entegrasyon konum karşılaştırması. |
| `kMomentumTolerance` | `2.0e-2 kg·m/s` | Çarpışma sonrası toplam momentum korunumu. |
| `kRestitutionTolerance` | `4.0e-2 m/s` | Eğik çarpışmada normal ayrılma hızı. |
| `kTangentTolerance` | `3.0e-2 m/s` | Sürtünmesiz teğetsel göreli hız sürekliliği. |
| `kStackPenetrationTolerance` | `0.08 m` | Yoğun 3D yığında kabul edilen maksimum geçici penetrasyon. |
| `kStackDriftTolerance` | `0.25 m` | 15 s sonunda yatay sürüklenme sınırı. |
| `kStackMinimumCenterY` | `0.40 m` | Kutuların zemine batmadığının kanıtı. |
| `kPendulumLengthTolerance` | `0.03 m` | Küresel sarkaç bağlantı uzunluğu sapması. |
| `kPendulumEnergyTolerance` | `0.08` | Normalize mekanik enerji sürüklenmesi (Baumgarte ve ayrıklaştırma payı). |
| `kHingeLimitTolerance` | `0.08 rad` | Menteşe açı limiti aşımı. |
| `kHingeSpeedTolerance` | `0.05 rad/s` | Menteşe motoru açısal hız hatası. |
| `kSliderPerpendicularTolerance` | `0.03 m/s` | Kaydırıcının dik yön hızları. |
| `kChainAnchorTolerance` | `0.15 m` | 7 halkalı zincirde maksimum eklem bağlantı hatası. |
| `kDistanceLengthTolerance` | `0.05 m` | Yük altındaki mesafe eklemi uzunluk hatası. |
| `kFixedAnchorTolerance` | `0.04 m` | Yük altındaki sabit eklem bağlantı hatası. |
| `kFixedAngleTolerance` | `0.10 rad` | Yük altındaki sabit eklem dönüş hatası. |
| `kPerf500BudgetMs` | `8.0 ms/adım` | AGENTS.md §7 3D final bütçesi; yalnızca Release'de zorunlu. |
| `kSleepingRatioBudget` | `0.20` | Uyuyan 3D sahne adımı aktif halin en fazla `%20`'si. |
| `kSettleLimitSteps` | `30 * 60` | Uykuya oturma için üst sınır (30 s); aşımı FAIL'dir. |

Çekirdek çözücü sabitleri (`include/vectors/world/world_common.hpp`): `kVelocityIterations3D = 40`, `kPositionIterations = 8`, `kRestitutionVelocityThreshold = 1.0 m/s`, `kLinearSlop = 0.002 m`, `kBaumgarte = 0.2`, `kMaxCorrectionVelocity = 3.0 m/s`; uyku için `kLinearSleepTolerance = 0.02 m/s`, `kAngularSleepTolerance = 0.05 rad/s`, `kTimeToSleep = 0.5 s`; eklemler için `kJointBaumgarte = 0.2` ve `10.0` düzeltme hızı limitleri.

## Çözücü ve eklem özeti

- **Temas çözücüsü:** Sıralı impuls, sıcak başlangıç (önceki adımın normal ve iki teğet impulsunun yerel nokta eşleşmesiyle taşınması), iki dik teğet yönlü Coulomb sürtünmesi (her teğet impulsu bağımsız olarak `mu * normalImpulse` ile sınırlanır — piramit yaklaşımı) ve restitution hız eşiği.
- **Konum düzeltmesi:** Temaslar için ayrı sözde-hız iterasyonlarıyla split impulse uygulanır (`kPositionIterations = 8`); gerçek hızlar değiştirilmez.
- **İterasyon sayısı:** 3D'de kutu–kutu teması 4 noktaya kadar ve her nokta iki teğet eksenine sahiptir; 40 hız iterasyonu 10 kutuluk yığının 15 s içinde kararlı uyuması ve 500 cisim bütçesini karşılaması için seçilmiştir (20 iterasyonda yığın sürüklenmesi ve uyanık kalma check'i geçmez). Gerekçe `docs/adr/0007-3d-dynamics-joints-and-sandbox.md` içindedir.
- **Eklemler:** `BallSocket`, `Distance`, `Hinge`, `Slider`, `Fixed`; 3x3 nokta/dönüş blok çözümleri, menteşe için 2x2 dik dönüş bloğu, hız seviyesinde Baumgarte stabilizasyonu, limit/motor impuls biriktirme ve tüm eklemlerde sıcak başlangıç. `collideConnected = false` eklem uçları arasındaki temasları engeller.
- **Sorgular:** `RayCast` (küre, kutu, kapsül, konveks hull; düzlem/aralık yolları) ve `QueryAabb` bölge sorgusu.
- **Uyku:** Ada bağlantıları temas ve eklemler üzerinden kurulur; tüm dinamik üyeler yavaşsa ada ortak zamanlayıcıyla uyur. Tüm dinamik cisimler uyurken ve kinematic cisim yokken `Step` geniş/dar faz ve çözücü işi yapmadan erken döner.

Ayrıntılı mimari kararlar `docs/adr/0007-3d-dynamics-joints-and-sandbox.md` ve temas çözücüsünün ortak ilkeleri `docs/adr/0003-2d-contact-solver-and-position-correction.md` içindedir.

## İlgili sandbox sahneleri

Faz 8'in görsel sahneleri ayrı `vectors_sandbox_3d` exe'sindedir (OpenGL 3.3 Core; render kütüphaneleri yalnızca sandbox katmanındadır, ADR-004 ve ADR-007):

```powershell
cmake --build --preset dev --target vectors_sandbox_3d
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_stack
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_pyramid
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_ramp
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_ragdoll
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_hinge_motor
```

3D sahnelerde `F1`–`F5` sahneler arasında geçirir; `R` sıfırlar, `Space` duraklatır, `B` AABB'leri, `C` temas noktalarını/normallerini açar/kapatır. `--smoke` headless modda beş 3D sahneyi adımlar, çizer ve sonluluk/OpenGL hata kontrolü yapar. Sandbox görsel inceleme aracıdır; resmi kanıt bu check exe'si, `tests/unit/dynamics/world3_test.cpp` birim testleri ve CTest paketidir.
