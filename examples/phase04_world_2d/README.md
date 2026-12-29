# Faz 4 — 2D dünya özellikleri check exe'si

`vectors_phase04_check`, 2D dünyanın eklemlerini (`Distance`, `Revolute`, `Prismatic`, `Weld`), çarpışma filtrelemesini, sensör/olay akışını, ada tabanlı uyku/uyandırmayı, ışın ve bölge sorgularını ve uyuyan sahnenin düşük güç bütçesini headless olarak doğrular. Yalnızca `vectors` public API'si ve `vectors_example_common` kullanılır.

## Amaç

- `Revolute` sarkacın bağlantı uzunluğunu ve mekanik enerjisini koruduğunu göstermek.
- `Revolute` ve `Prismatic` eklemlerde limitlerin hareketi durdurduğunu ve motorların hedef hıza yakınsadığını doğrulamak.
- 10 halkalı `Distance` zincirinin kopmadan, sonlu ve sınırlı hızlarla kaldığını göstermek.
- `Weld` ekleminin sürekli yük ve tork altında bağlayıcı konum/açı sürüklenmesini tolerans içinde tuttuğunu doğrulamak.
- Kategori/maske/grup filtreleme matrisinin beklenen çiftleri engellediğini/izin verdiğini kanıtlamak.
- Sensörlerin fiziksel yanıt üretmeden deterministik sırada bir kez `Begin`/`End` olayı yaydığını kontrol etmek.
- Ada tabanlı uyku ve uyandırma kurallarının (dış impuls, yeni temas, eklem değişimi) çalıştığını doğrulamak.
- Işın sorgusunun en yakın isabeti/normali/mesafeyi, AABB/bölge sorgusunun beklenen gövde kimliklerini döndürdüğünü doğrulamak.
- 200 dinamik cisimlik uyuyan sahnede `solvedContactConstraints == 0` ve `awakeBodies == 0` sayaçlarını her derlemede, adım süresi oranının aktif halin <= %20'si bütçesini Release'de doğrulamak.

## Derleme ve çalıştırma

Depo kökünden:

```powershell
cmake --preset dev
cmake --build --preset dev --target vectors_phase04_check
.\build\dev\bin\vectors_phase04_check.exe

# Yalnızca check adlarını ve [perf] etiketini listele
.\build\dev\bin\vectors_phase04_check.exe --list

# Farklı bir determinizm tohumuyla çalıştır
.\build\dev\bin\vectors_phase04_check.exe --seed 12345
```

Release ile (uyku süre bütçesi zorunlu):

```powershell
cmake --preset release
cmake --build --preset release --target vectors_phase04_check
.\build\release\bin\vectors_phase04_check.exe
```

CTest ile: `ctest --preset dev -L phase04 --output-on-failure`.

Çıkış kodu `0` = FAIL yok, `1` = en az bir FAIL, `2` = geçersiz komut satırı. Bilinmeyen argüman veya eksik `--seed` değeri `2` döndürür.

## Kapsam

| Check | Ne doğrular? |
|---|---|
| `revolute_pendulum_energy_and_length` | Statik çapaya `Revolute` ile bağlı sarkacın 2 saniye boyunca çubuk uzunluğu tolerans içinde kalır, mekanik enerji sürüklenmesi toleransı aşmaz, serbest bırakma sonrası hareket başlar ve NaN oluşmaz. |
| `revolute_limit_and_motor` | `[-0.5, 0.5] rad` limitli kol üst sınıfta durur ve aşma sınırlı kalır; motor `3 rad/s` hedefine yakınsar. |
| `prismatic_limit_and_motor` | `[-0.5, 1.0] m` limitli sürgü üst sınıfta durur, dikey sapma ve açı sıfır kalır; döndürülmüş gövde ekseninde motor `2 m/s` hedefine yakınsar. |
| `distance_joint_chain_stability` | 10 halkalı `Distance` zinciri 4 saniye boyunca kopmaz, halka uzunluğu tolerans içinde kalır, hız ve konum sonlu sınırlarda kalır. |
| `weld_joint_drift_under_load` | Statik çapaya kaynaklı kiriş 300 adım boyunca sürekli kuvvet ve tork altında bağlayıcı konum/açı sürüklenmesini tolerans içinde tutar. |
| `collision_filter_matrix` | Kategori/maske/grup kombinasyonlarında `ShouldCollide` ve gerçek `World` temas/olay sonuçları beklenen çiftleri engeller veya izin verir. |
| `sensor_begin_end_events_once` | Sensör bölgesine giren/çıkan cisim için `Begin`/`End` olayları tam bir kez, deterministik sırada ve doğru `isSensor` bayrağıyla üretilir; sensör cismi sapmaz ve kısıt üretilmez. |
| `island_sleep_and_wake_rules` | Yığın doğal olarak uyur (`sleepingBodies`, sıfır çözücü işi); dış impuls, yeni hareketli temas ve eklem ekleme/kaldırma ilgili adayı uyandırır. |
| `raycast_and_region_queries` | Işın en yakın isabeti/normali/mesafesi döndürür, ıskada ve geçersiz girdide sonucu değiştirmez; iç/boundary başlangıç mesafe 0 ve ters normal verir; `QueryAabb` beklenen gövde kimliklerini slot sırasında döndürür. |
| `perf_sleeping_scene_low_power` | `[perf]` 200 dinamik kutu (10x20 ızgara) + 3 statik cisim; uyuduktan sonra tüm derlemelerde `solvedContactConstraints == 0`, `awakeBodies == 0`, `sleepingBodies == 200`, `solverIterations == 0`; Release'de 120 ölçüm adımı ortalama adım süresi aynı sahnenin aktif halinin <= %20'si. Debug/sanitize'da yalnızca süre kısmı `[SKIP]`, sayaç kontrolleri PASS. |

Zorunlu 10 check'in tamamı `examples/phase04_world_2d/main.cpp` içindedir.

## Beklenen çıktı

Release'de:

```text
Vectors - Phase 04 check (2D world features)
Seed: 6840227782638526189
[RUN ] revolute_pendulum_energy_and_length
[PASS] revolute_pendulum_energy_and_length — revolute pendulum preserves rod length and mechanical energy
[RUN ] revolute_limit_and_motor
[PASS] revolute_limit_and_motor — revolute limit stops motion at bound and motor converges to target speed
[RUN ] prismatic_limit_and_motor
[PASS] prismatic_limit_and_motor — prismatic limit stops translation and motor converges to target speed
[RUN ] distance_joint_chain_stability
[PASS] distance_joint_chain_stability — 10-link distance joint chain stays connected and bounded
[RUN ] weld_joint_drift_under_load
[PASS] weld_joint_drift_under_load — weld joint holds anchor position and relative angle under load
[RUN ] collision_filter_matrix
[PASS] collision_filter_matrix — category/mask/group filter matrix allows and blocks expected pairs
[RUN ] sensor_begin_end_events_once
[PASS] sensor_begin_end_events_once — sensor emits one deterministic begin and end without physical response
[RUN ] island_sleep_and_wake_rules
[PASS] island_sleep_and_wake_rules — islands sleep together and wake by impulse, contact or joint change
[RUN ] raycast_and_region_queries
[PASS] raycast_and_region_queries — ray casts return nearest hit, inside normal and region queries sort ids
[RUN ] perf_sleeping_scene_low_power
[PASS] perf_sleeping_scene_low_power — sleeping scene 0.000228 ms/step <= 20% of active 0.193598 ms/step with zero solved contacts
Summary: 10 passed, 0 failed, 0 skipped
```

Ölçülen adım süreleri donanıma ve çalıştırmaya göre değişir (`~0.0002–0.0005 ms/adım` uyuyan, `~0.19–0.21 ms/adım` aktif); bütçe orandır (`<= %20`). Debug/sanitize derlemesinde `perf_sleeping_scene_low_power` satırı `[SKIP] perf_sleeping_scene_low_power — sleeping/active timing ratio 20% is enforced only in Release builds` olur ve özet `9 passed, 0 failed, 1 skipped` çıkar. `--list` her satırda bir check adı yazar; `perf_sleeping_scene_low_power` satırının sonunda sekme ile `[perf]` etiketi bulunur.

## Tolerans politikası ve sözleşmeler

Tüm toleranslar `examples/phase04_world_2d/main.cpp` içinde adlandırılmış sabitlerdir:

| Sabit | Değer | Gerekçe |
|---|---|---|
| `kPendulumLengthTolerance` | 0.04 m | `Revolute` nokta kısıtı ve `kJointBaumgarte` hız düzeyi düzeltmesiyle çubuk uzunluğu artığı. |
| `kPendulumEnergyTolerance` | 0.05 J | Sıralı impuls ve hız düzeyi stabilizasyonunun yarı-örtük Euler entegrasyonundaki enerji artığı. |
| `kLimitAngleTolerance` | 0.08 rad | Limit projeksiyonu sonrası açı artığı; `kJointAngularCorrectionLimit` sınırıyla uyumlu. |
| `kLimitOvershootTolerance` | 0.12 rad | İlk temasta limitin aşılma üst sınırı; split impulse olmadan hız düzeltmesinin geçici sapması. |
| `kMotorSpeedTolerance` | 0.12 rad/s | Açısal hız motor 3 rad/s hedefine yakınsarken sürtünmesiz sınırlı sürede kalan fark. |
| `kLimitPositionTolerance` | 0.06 m | Prismatic limit projeksiyonu sonrası konum artığı. |
| `kLimitPositionOvershoot` | 0.10 m | Prismatic limitin ilk temasta aşılma üst sınırı. |
| `kChainLengthTolerance` | 0.10 m | 10 halkalı zincirde `Distance` kısıtının bileşik uzama artığı. |
| `kChainFiniteBound` | 20.0 m | 4 saniyelik zincir salınımında konumun kaldığı güvenli sonlu sınır. |
| `kWeldAnchorTolerance` | 0.08 m | `Weld` nokta bloğunun yük altında bağlayıcı ayrılma artığı. |
| `kWeldAngleTolerance` | 0.08 rad | `Weld` açı bloğunun sürekli tork altında bağıl açı artığı. |
| `kWeldPositionTolerance` | 0.10 m | Kiriş merkezinin başlangıç konumuna göre toplam sürüklenme sınırı. |
| `kSensorTrajectoryTolerance` | 0.03 m | Sensörün fiziksel yanıt üretmediğini, hareket eden cismin sabit hız konumundan sapmamasıyla kanıtlar. |
| `kSensorVelocityTolerance` | 0.02 m/s | Sensör geçişi sırasında hızın korunması. |
| `kRayDistanceTolerance` | 1e-3 m | Işın-küre/kutu/çokgen analitik mesafesi; float yuvarlama payı. |
| `kRayNormalTolerance` | 1e-3 | Işın isabet normali bileşenleri; normalize edilmiş float vektör payı. |
| `kRayPointTolerance` | 1e-3 m | Işın isabet noktası koordinatları; float yuvarlama payı. |
| `kSleepSpeedTolerance` | 1e-3 m/s | Uyuyan gövdenin hızının sıfırlandığını doğrulamak için kare hız sınırı. |
| `kSleepRatioBudget` | 0.20 | Roadmap'teki bağlayıcı uyuyan sahne süre oranı; yalnızca Release'de uygulanır. |
| `kSleepingPerfWarmupTime` | 30.0 s | Sıkışık 200 kutuluk yığın mikro titreme yüzünden uyku hız eşiğinin altına birkaç saniyede düşmeyebilir; deterministik settle penceresi üst sınırı. |
| `kActivePerfWarmupSteps` | 60 | Aktif referans sahnesinin ölçüm öncesi ısınma adımları. |

Ek sözleşmeler:

- Eklem çözücü sabitleri (`kJointBaumgarte = 0.2`, `kJointLinearCorrectionLimit = 10.0`, `kJointAngularCorrectionLimit = 10.0`), uyku eşikleri (`kLinearSleepTolerance = 0.02`, `kAngularSleepTolerance = 0.05`, `kTimeToSleep = 0.5`) ve `WorldStats` alan anlamları `include/vectors/world/world.hpp` içinde İngilizce Doxygen ile belgelenmiştir.
- Eklem türleri ve filtre kuralları `include/vectors/constraints/joints.hpp` ve `include/vectors/collision/collision_filter.hpp` içindedir.
- Temas olayları `(bodyA slot, bodyB slot)` sırasına göre deterministik sırada üretilir; sensör temasları kısıt/impuls üretmez.
- Kayan nokta değerleri `==` ile karşılaştırılmaz; her sahnede NaN/sonsuz değer kontrol edilir.
- Eklem/AABB/ışın doğrulama hataları açık hata döndürür; geçersiz girdi dünyayı değiştirmez.

## İlgili sandbox sahneleri

Görsel inceleme için `vectors_sandbox` (`sandbox/README.md`):

- `phase04_pendulum` — `Revolute` eklemle statik çapaya asılı sarkaç; eklem çapaları ve bağlantı çizgisi çizilir.
- `phase04_chain` — 6 halkalı `Distance` zinciri; bağlantı çizgileri ve çapa işaretleri görünür.
- `phase04_slider` — `Prismatic` limitli ve motorlu sürgü; eksenel hareket ve limit duruşu izlenir.

Sandbox yalnızca `vectors` public API'sini kullanır; check exe'sinin yerini tutmaz. `vectors_sandbox.exe --smoke` OpenGL 3.3 Core bağlamında altı sahnenin de çizilebildiğini ve sonlu kaldığını doğrular.

## İlgili dosyalar

- `include/vectors/constraints/joints.hpp`, `src/constraints/joints.cpp`
- `include/vectors/collision/collision_filter.hpp`, `src/collision/collision_filter.cpp`
- `include/vectors/dynamics/body.hpp`, `include/vectors/world/world.hpp`, `src/world/world.cpp`
- `tests/unit/dynamics/joint_test.cpp`, `tests/unit/dynamics/joint_solver_test.cpp`, `tests/unit/dynamics/world_events_sleep_test.cpp`, `tests/unit/dynamics/world_queries_test.cpp`, `tests/unit/collision/collision_filter_test.cpp`, `tests/scenarios/world_features_scenario_test.cpp`
- `sandbox/main.cpp`, `sandbox/README.md`
