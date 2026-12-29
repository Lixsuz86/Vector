# Faz 9 — 3D CCD, sağlamlaştırma ve v1.0 check exe'si

`vectors_phase09_check`, 3D sürekli çarpışma algılamayı (CCD, ADR-008), 3D
sağlamlaştırmayı, determinizmi, sıfır tahsisi ve final performans/güç
bütçelerini headless olarak doğrular. Yalnızca `vectors` public API'si ve
`vectors_example_common` kullanılır; iç başlıklara erişilmez. Çıktı, 2D
API'sinin ve `phase00..08` check'lerinin korunmasına ek olarak v1.0.0 yayın
kriterlerinin kanıtıdır.

## Amaç

- 3D'de `MotionQuality::Continuous` seçili hızlı cisimlerin statik, dinamik ve
  döndürülmüş ince engellere karşı tünellemeden çarpışmasını doğrulamak.
- Sabit tohumlu 100 rastgele 3D sahneyi 120 adım boyunca çalıştırıp NaN,
  sonsuz, patlama veya çökme olmadığını; aynı tohumlu sahnenin iki kopyada
  aynı `WorldStateHash` sonucunu verdiğini kanıtlamak.
- 10 kutuluk 3D yığını 30 saniye kararlı tutmak; penetrasyon, yatay sürüklenme,
  zemin altına batmama ve uyku durumunu ölçmek.
- Isınmış, aktif ve temaslı 3D sahnede ölçülen 300 adımda heap tahsisi
  olmadığını doğrulamak.
- Release'de 500 dinamik cisimli temas yoğun 3D sahnede ortalama adım süresini
  `<= 8.0 ms/adım`, uyuyan 3D sahnede adım süresini aynı sahnenin aktif
  halinin `<= %20`'si olarak sınırlamak; uyuyan sahnede
  `solvedContactConstraints == 0` ve `awakeBodies == 0` sayaçlarını tüm
  presetlerde doğrulamak.

## Derleme ve çalıştırma

Depo kökünden:

```powershell
cmake --preset dev
cmake --build --preset dev --target vectors_phase09_check
.\build\dev\bin\vectors_phase09_check.exe

# Yalnızca check adlarını ve [perf] etiketlerini listele
.\build\dev\bin\vectors_phase09_check.exe --list

# Farklı bir determinizm tohumuyla çalıştır
.\build\dev\bin\vectors_phase09_check.exe --seed 12345
```

Release ile (zamanlama bütçeleri zorunlu):

```powershell
cmake --preset release
cmake --build --preset release --target vectors_phase09_check
.\build\release\bin\vectors_phase09_check.exe
```

CTest ile: `ctest --preset dev -L phase09 --output-on-failure` (test adı
`phase09.check`, etiketi `phase09`, zaman aşımı 60 s).

Çıkış kodu `0` = FAIL yok, `1` = en az bir FAIL, `2` = geçersiz komut satırı
(bilinmeyen argüman veya eksik/geçersiz `--seed` değeri dahil). Varsayılan
tohum `6840227782638526189`'dur.

`dev` ve sanitize derlemelerinde performans check'leri fonksiyonel şartları
çalıştırır, yalnızca süre eşiğini `[SKIP]` olarak işaretler:

- `perf_500_bodies_3d_final`: ısınma ve ölçüm adımları çalışır, 8.0 ms eşiği
  Release'e özeldir.
- `perf_resting_3d_low_power_final`: sahne uykuya oturtulur,
  `solvedContactConstraints == 0` ve `awakeBodies == 0` doğrulanır; uyku/aktif
  süre oranı eşiği Release'e özeldir.

## Kapsam

| Check | Ne doğrular? |
|---|---|
| `ccd_3d_bullet_vs_thin_static_wall` | `2 cm` kalınlığındaki (`halfWidth = 0.01 m`) statik levhaya doğru `140 m/s` hızla fırlatılan `0.05 m` yarıçaplı continuous küre tünellemez; ilk adımda temasa kırpılır (konum toleransı `5 mm`), küre yüzeyi levha yüzeyini geçmez, temas/solver işi görülür ve küre `2.0e-2 m/s` toleransı içinde durur. Discrete/continuous farkı `tests/unit/collision/ccd3d_test.cpp` ve senaryo testleriyle kanıtlanır. |
| `ccd_3d_fast_body_vs_dynamic_body` | Sıfır yerçekiminde `150 m/s` hızlı continuous küre, duran dinamik hedef küreye tünellemeden çarpar; temas anında merkezler arası uzaklık yarıçaplar toplamının altına inmez (tolerans `5 mm`), toplam doğrusal momentum relative tolerans `%5` içinde korunur ve çarpışma sonrası bağıl hız `0.1 m/s` toleransı içinde sıfırlanır. |
| `ccd_3d_fast_sphere_vs_rotated_thin_wall` | Döndürülmüş ince statik duvara yüksek hızla çarpan continuous küre duvar düzleminden geçmez; küre merkezinin yüzey normali boyunca offset'i `yüzey - yarıçap` sınırının (`-0.07000 m`) `5 mm` toleransı içinde kalır. |
| `fuzz_3d_100_random_scenes_no_nan` | Taban tohumdan türetilen 100 rastgele 3D sahne (statik zemin/duvarlar, küre/kutu/kapsül/konveks hull, dinamik/kinematic/sensör karışımı) 120 adım koşulur: tüm cisimler sonlu, `|konum| <= 100 m`, hız `<= 100 m/s`, açısal hız `<= 100 rad/s`. |
| `fuzz_3d_determinism_replay` | Sabit tohumlu 3D fuzz sahnesi iki ayrı `World3` kopyasında 120 adım koşulur; son `WorldStateHash` (cisim, eklem, temas ve olay durumu, `motionQuality` dahil) birebir aynıdır. |
| `stack_10_boxes_3d_stable_30s` | 10 kutuluk dikey 3D yığın 1800 adım (`30 s`): maksimum penetrasyon `<= 0.08 m`, yatay sürüklenme `<= 0.25 m`, en düşük merkez `y >= 0.40 m`; yığın uyur (`sleepingBodies == 10`, `awakeBodies == 0`) ve hız `0.00000 m/s`'dir. |
| `steady_state_step_zero_allocations_3d` | 200 hareketli dinamik kutu + 5 statik engel (`friction = 0`, `restitution = 1`) içeren arena 5 adım ısıtılır; aktif ve temaslı olduğu doğrulandıktan sonra 300 adım boyunca `operator new`/aligned `new` sayacıyla heap tahsisi ölçülür: `0` tahsis, tüm cisimler sonlu, son adımda hâlâ aktif/çözülen temas var. |
| `perf_500_bodies_3d_final` `[perf]` | 501 cisim (500 dinamik kutu + zemin), 5 katmanlı yoğun ızgara: 30 ısınma + 60 ölçüm adımı; Release'de ortalama `<= 8.0 ms/adım`, sahne sonlu ve çözülen temas `> 0`. Debug/sanitize'da süre eşiği `[SKIP]`. |
| `perf_resting_3d_low_power_final` `[perf]` | 201 cisim (200 dinamik kutu + zemin) uykuya oturur; uyuyan adımda `solvedContactConstraints == 0`, `awakeBodies == 0`, `solverIterations == 0` tüm presetlerde doğrulanır. Release'de 300 uyuyan adımın ortalaması, aktif referansın (5 ısınma + 20 ölçüm adımı) ortalamasının `<= %20`'sidir. |

## Beklenen çıktı

`release` çıktısından örnek (güncel ölçüm; sayısal alanlar platform/derleyiciye
göre küçük farklılık gösterebilir):

```text
Vectors - Phase 09 check (3D CCD, robustness and v1.0 release)
Seed: 6840227782638526189
[RUN ] ccd_3d_bullet_vs_thin_static_wall
[PASS] ccd_3d_bullet_vs_thin_static_wall — continuous 3D bullet stops at thin static wall (min x -0.05995 m)
[RUN ] ccd_3d_fast_body_vs_dynamic_body
[PASS] ccd_3d_fast_body_vs_dynamic_body — continuous 3D bullet hit dynamic target without tunneling (min separation 0.29995 m, momentum error 0.000000 kg*m/s)
[RUN ] ccd_3d_fast_sphere_vs_rotated_thin_wall
[PASS] ccd_3d_fast_sphere_vs_rotated_thin_wall — continuous sphere stopped by rotated thin wall (max normal offset -0.06995 m, contact -0.07000 m)
[RUN ] fuzz_3d_100_random_scenes_no_nan
[PASS] fuzz_3d_100_random_scenes_no_nan — 100 3D scenes x 120 steps from base seed 6840227782638526189 stayed finite (max |pos| 21.427 m, max speed 23.701 m/s, max angular 27.625 rad/s)
[RUN ] fuzz_3d_determinism_replay
[PASS] fuzz_3d_determinism_replay — seed 6840227782638526189, scene seed 6840227782638526189, final hash 0x6ef8c9a8b3330671 matched on replay
[RUN ] stack_10_boxes_3d_stable_30s
[PASS] stack_10_boxes_3d_stable_30s — 10 boxes stable for 30 s (max penetration 0.02407 m, drift 0.03770 m, min center y 0.4484 m, max speed 0.00000 m/s, sleeping 10/10)
[RUN ] steady_state_step_zero_allocations_3d
[PASS] steady_state_step_zero_allocations_3d — 300 active steady-state 3D steps, 0 heap allocations, 22 contacts / 22 solved on last step
[RUN ] perf_500_bodies_3d_final
[PASS] perf_500_bodies_3d_final — 60 measured steps: 6.3173 ms/step <= 8.0 ms/step (501 bodies, 2000 contacts, 2000 solved)
[RUN ] perf_resting_3d_low_power_final
[PASS] perf_resting_3d_low_power_final — sleeping 0.00022 ms/step vs active 2.3844 ms/step (0.01%), solved contacts 0, awake bodies 0 after 121 settle steps
Summary: 9 passed, 0 failed, 0 skipped
```

`dev` ve sanitize'da aynı komut `Summary: 7 passed, 0 failed, 2 skipped`
verir (iki `[perf]` check'inin yalnızca süre eşiği atlanır).

## Tolerans politikası ve sabitler

Tüm toleranslar `examples/phase09_release_3d/main.cpp` içinde adlandırılmış
sabitlerdir:

| Sabit | Değer | Gerekçe |
|---|---|---|
| `kCheckDt` | `1/60 s` | Oyun adımı; tüm check'ler sabit adımla ilerler. |
| `kCcdPositionTolerance` | `5.0e-3 m` | Süpürme hedefi `0.05 mm` örtüşmeyi hedefler; 5 mm konum/offset payı bırakır. |
| `kCcdPenetrationTolerance` | `5.0e-3 m` | Hiçbir cismin engel yüzeyini geçmediğinin kanıtı. |
| `kCcdVelocityTolerance` | `2.0e-2 m/s` | Çarpışma sonrası çözücü hız kalıntısı. |
| `kMomentumRelativeTolerance` | `0.05` | Toplam momentumun başlangıca göre `%5` korunumu. |
| `kRelativeVelocityTolerance` | `0.1 m/s` | Esnek olmayan çarpışma sonrası bağıl hız kalıntısı. |
| `kFuzzSceneCount` / `kFuzzStepsPerScene` | `100` / `120` | 2 saniyelik fuzz penceresi; 60 s check hedefi içinde kalır. |
| `kFuzzPositionBound` | `100.0 m` | 2 s'de sonlu/sınırlı hareket. |
| `kFuzzSpeedBound` / `kFuzzAngularBound` | `100.0 m/s` / `100.0 rad/s` | Hız/açısal hız patlaması olmadığının kanıtı. |
| `kStackBoxCount` / `kStackSteps` | `10` / `30 * 60` | 30 saniyelik yığın kararlılığı. |
| `kStackPenetrationTolerance` | `0.08 m` | Oturmuş temasta kabul edilen geçici derinlik. |
| `kStackDriftTolerance` | `0.25 m` | 30 s sonunda yatay sürüklenme sınırı. |
| `kStackMinimumCenterY` | `0.40 m` | Kutuların zemine batmadığının kanıtı. |
| `kZeroAllocWarmupSteps` / `kZeroAllocMeasuredSteps` | `5` / `300` | Isınma (kapasite büyümeleri) ile ölçüm penceresini ayırır; ölçüm boyunca sahne aktif kalır. |
| `kPerf500BudgetMs` | `8.0 ms/adım` | AGENTS.md §7 3D final bütçesi; yalnızca Release'de zorunlu. |
| `kSleepingRatioBudget` | `0.20` | Uyuyan 3D sahne adımı aktif halin en fazla `%20`'si. |
| `kSettleLimitSteps` | `30 * 60` | Uykuya oturma için üst sınır (30 s); aşımı FAIL'dir. |

Çekirdek CCD sabitleri (`src/collision/ccd3d.hpp`): iterasyon sınırları
`kCcd3dMaxAdvanceIterations = 64`, `kCcd3dMaxGjkIterations = 40`, GJK toleransı
`kCcd3dGjkTolerance = 1.0e-5F` (10 µm) ve temas hedefi
`kCcd3dOverlapTarget = 0.5F * kContactTolerance` (`0.05 mm`). Çözücü ve uyku
sabitleri `include/vectors/world/world_common.hpp` içindedir
(`kVelocityIterations3D = 40`, `kPositionIterations = 8`).

## 3D CCD özeti ve sınırlamalar

- `MotionQuality::Continuous` seçili hareketli cisimler için `World3::Step`
  içinde, hız çözümünden sonra ve dönüşüm entegrasyonundan önce destek
  fonksiyonuna dayalı Minkowski CSO üzerinde muhafazakâr ilerleme (conservative
  advancement) ile en erken öteleme temas fraksiyonu hesaplanır
  (`src/collision/ccd3d.cpp`). Küre, kutu, kapsül ve konveks hull çiftlerinin
  tümü aynı çekirdekle süpürülür.
- Herhangi bir continuous temas öngörülürse tüm hareketli cisimler o adımda
  `fixedDt * fraction` kadar ilerler; gerçek impuls/restitution/sürtünme bir
  sonraki adımın normal dar faz + çözücü turunda uygulanır.
- Sensörler, filtreyle dışlanan çiftler ve `collideConnected == false` eklemle
  bağlı çiftler süpürülmez. İlk durumda dar fazın temaslı saydığı çiftler
  süpürme yerine normal temas çözümüne bırakılır. `Discrete` gövdenin bu
  adımdaki yer değiştirmesi hedef olarak göreli harekete katılır.
- **Dönme kaynaklı tünelleme v1.0'da kapsam dışıdır:** dönüş, kırpılmış
  fraksiyonla entegre edilir; hızlı dönen ince bir cismin uç noktaları bir adım
  içinde engelden geçebilir. Ayrıntılar ve alternatifler
  `docs/adr/0008-3d-continuous-collision.md` ve
  `docs/RELEASE_NOTES_v1.0.0.md` içindedir.

## İlgili sandbox sahneleri

Faz 9 yeni görsel sandbox sahnesi eklemez; 3D görsel doğrulama
`vectors_sandbox_3d` exe'sindeki Faz 8 sahneleriyle yapılır (`phase08_stack`,
`phase08_pyramid`, `phase08_ramp`, `phase08_ragdoll`, `phase08_hinge_motor`).
Resmi kanıt bu check exe'si, `tests/unit/collision/ccd3d_test.cpp`,
`tests/scenarios/robustness_scenario_test.cpp`,
`tests/fuzz/random_scene_fuzz_test.cpp` ve tüm CTest paketidir.
