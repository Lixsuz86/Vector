# Faz 5 — 2D sağlamlaştırma, CCD ve determinizm check exe'si

`vectors_phase05_check`, 2D motorun hızlı cisimler altında tünellemeden çarpıştığını, discrete/continuous farkını, 20 kutuluk yığının uzun ömürlü kararlılığını ve sabit tohumlu rastgele sahnelerde determinizm ile sonluluğu headless olarak doğrular. Yalnızca `vectors` public API'si ve `vectors_example_common` kullanılır.

## Amaç

- `MotionQuality::Continuous` seçili çok hızlı bir merminin ince statik duvarda ilk temasta durduğunu, discrete modun aynı duvarı tünellediğini göstermek.
- Aynı merminin hareketli ince bir kinematic duvar tarafından yakalandığını ve duvarın hızını koruduğunu doğrulamak.
- İki hızlı continuous cismin birbirini tünellemeden algılayıp temas halinde durduğunu göstermek.
- Discrete/continuous karşılaştırmasının check'in kendisinde ayrım yaratabildiğini (baseline tünellerken continuous modun durması) kanıtlamak.
- Sabit tohumlu rastgele sahnenin iki kez çalıştırıldığında aynı 64-bit durum hash'ini verdiğini doğrulamak.
- 200 rastgele sahnenin her birinde 120 adım boyunca NaN/sonsuz değer, patlama veya çökme olmadığını kontrol etmek.
- 20 kutuluk dikey yığının 10 saniye (600 adım) kararlı kaldığını; penetrasyon, hız, yatay sürüklenme ve üst yüksekliğin adlandırılmış toleranslar içinde kaldığını doğrulamak.

## Derleme ve çalıştırma

Depo kökünden:

```powershell
cmake --preset dev
cmake --build --preset dev --target vectors_phase05_check
.\build\dev\bin\vectors_phase05_check.exe

# Yalnızca check adlarını listele
.\build\dev\bin\vectors_phase05_check.exe --list

# Farklı bir determinizm tohumuyla çalıştır
.\build\dev\bin\vectors_phase05_check.exe --seed 12345
```

Release ile:

```powershell
cmake --preset release
cmake --build --preset release --target vectors_phase05_check
.\build\release\bin\vectors_phase05_check.exe
```

CTest ile: `ctest --preset dev -L phase05 --output-on-failure`.

Çıkış kodu `0` = FAIL yok, `1` = en az bir FAIL, `2` = geçersiz komut satırı. Bilinmeyen argüman veya eksik/geçersiz `--seed` değeri `2` döndürür.

Bu fazda Release'e özel süre bütçesi check'i yoktur; yedi check de her derlemede çalışır ve skip üretmez (`7 passed, 0 failed, 0 skipped`).

## Kapsam

| Check | Ne doğrular? |
|---|---|
| `ccd_bullet_vs_thin_static_wall` | `0.02 m` kalınlığındaki statik duvara `120 m/s` hızla giden `0.05 m` yarıçaplı daire mermi ilk adımda duvar yüzeyinde (`x = -0.01 - 0.05 m`) durdurulur; 60 adım boyunca yüzeyi geçmez, sonsuz değer üretmez, temas oluşur ve hız sıfıra yakınsar. |
| `ccd_bullet_vs_thin_kinematic_wall` | `-30 m/s` hareketli ince kinematic duvara `90 m/s` ile giden continuous mermi duvar yüzeyini geçmez; penetrasyon sınırlı kalır, kinematic duvar hızını korur ve mermiye o hızı aktarır. |
| `ccd_two_fast_bodies_collide` | Zıt yönlerde `130 m/s` ile yaklaşan iki continuous daire birbirinin içinden geçmez; ayrım `2r` çevresinde kalır, sıra korunur ve temas halinde dururlar. |
| `ccd_improves_over_discrete_baseline` | Aynı sahne: `Discrete` mermi ince duvarı geçip `x > 0.5 m`'ye ulaşır ve hiç temas üretmez; `Continuous` mermi `x ≈ -0.06 m`'de durur ve temas üretir. |
| `determinism_fuzz_replay` | `--seed` (varsayılan `0x5EED5EED5EED5EED`) tabanından türetilen sahne iki kez kurulup 120 adım ilerletilir; iki çalıştırmanın `WorldStateHash` değeri bit düzeyinde eşittir. Tohum ve hash çıktıda raporlanır. |
| `fuzz_200_random_scenes_no_nan` | Taban tohumdan türetilen 200 rastgele sahne (statik zemin/duvarlar + rastgele daire/kutu/çokgen dinamik ve kinematic cisimler, %35 continuous, rastgele sürtünme/restitution) 120 adım çalıştırılır; tüm etkin cisimler sonludur ve konum/hız/açısal hız sınırları içinde kalır. |
| `stack_20_boxes_robustness` | Statik zemin üzerine 20 adet `1 m` kutu yerleştirilir ve 10 saniye simüle edilir; tüm cisimler sonlu, temas penetrasyonu, hız, yatay sürüklenme ve üst kutu yüksekliği tolerans içindedir. Yığın uyuduysa bir kez uyandırılıp güncel temaslar ölçülür. |

Zorunlu yedi check'in tamamı `examples/phase05_robustness_2d/main.cpp` içindedir. Rastgele sahne üreteci `examples/common/random_scene.hpp` (`DeterministicRng`, SplitMix64) ve durum hash'i `examples/common/state_hash.hpp` (FNV-1a 64-bit, pointer/padding bağımsız) dosyalarındadır.

## Beklenen çıktı

Varsayılan tohumla (`dev` ve `release` aynı fonksiyonel sonucu verir):

```text
Vectors - Phase 05 check (2D robustness, CCD, determinism)
Seed: 6840227782638526189
[RUN ] ccd_bullet_vs_thin_static_wall
[PASS] ccd_bullet_vs_thin_static_wall — continuous bullet stops at first contact with thin static wall (min x -0.059950)
[RUN ] ccd_bullet_vs_thin_kinematic_wall
[PASS] ccd_bullet_vs_thin_kinematic_wall — continuous bullet is caught by thin moving kinematic wall (max penetration 0.000051 m)
[RUN ] ccd_two_fast_bodies_collide
[PASS] ccd_two_fast_bodies_collide — two fast continuous bodies collide without tunneling (min separation 0.199949 m)
[RUN ] ccd_improves_over_discrete_baseline
[PASS] ccd_improves_over_discrete_baseline — same scene tunnels in Discrete (final x 119.500000 m) and is caught in Continuous (final x -0.059950 m)
[RUN ] determinism_fuzz_replay
[PASS] determinism_fuzz_replay — seed 6840227782638526189, scene seed 6840227782638526189, final hash 0xf5e2fd230f046105 matched on replay
[RUN ] fuzz_200_random_scenes_no_nan
[PASS] fuzz_200_random_scenes_no_nan — 200 scenes x 120 steps from base seed 6840227782638526189 stayed finite (max |pos| 9.033123 m, max speed 17.780008 m/s, max angular 39.469074 rad/s)
[RUN ] stack_20_boxes_robustness
[PASS] stack_20_boxes_robustness — 20-box stack stayed stable for 10 s (penetration 0.002083 m, speed 0.001565 m/s, drift 0.010469 m, top y 19.968182 m)
Summary: 7 passed, 0 failed, 0 skipped
```

`--seed <n>` farklı bir taban tohumu verir; determinizm hash'i ve 200 sahnenin ölçüm değerleri tohuma göre değişebilir. `--list` yedi check adını yazar (bu fazda `[perf]` etiketli check yoktur).

## Tolerans politikası ve sözleşmeler

Tüm tolerans ve sınırlar `examples/phase05_robustness_2d/main.cpp` içinde adlandırılmış sabitlerdir:

| Sabit | Değer | Gerekçe |
|---|---|---|
| `kCheckDt` | `1/60 s` | Sabit zaman adımı; tüm check ve senaryolar aynı adımla ilerler. |
| `kCcdPositionTolerance` | `5e-3 m` | Süpürme hedef örtüşmesi `5e-5 m`; kayan nokta ve çözücü yanıtı için 5 mm pay. |
| `kCcdPenetrationTolerance` | `5e-3 m` | Hiçbir mermi duvar yüzeyini bu paydan fazla geçemez. |
| `kCcdVelocityTolerance` | `2e-2 m/s` | Temas sonrası sıfır hız / kinematic duvar hızı aktarımı artığı. |
| `kFuzzPositionBound` | `100 m` | 2 saniyelik rastgele sahne simülasyonunda makul konum üst sınırı. |
| `kFuzzSpeedBound` | `100 m/s` | Hız patlamasını (NaN dışı taşma/kaçış) yakalamak için üst sınır. |
| `kFuzzAngularBound` | `100 rad/s` | Açısal hız patlamasını yakalamak için üst sınır. |
| `kStackSpeedTolerance` | `5e-2 m/s` | Oturmuş 20 kutuluk yığının kalan hızı. |
| `kStackPenetrationTolerance` | `5e-2 m` | Temas başına izin verilen en büyük penetrasyon. |
| `kStackDriftTolerance` | `5e-1 m` | Yığının 10 saniyedeki en büyük yatay kayması. |
| `kStackHeightTolerance` | `5e-1 m` | En üst kutunun beklenen `y = 20 m` merkezine yakınlığı. |
| `kFuzzSceneCount` / `kFuzzStepsPerScene` | `200` / `120` | Roadmap'teki 200 rastgele sahne × 120 adım zorunlu kapsamı. |

Süpürme hedefi `kCcdOverlapTarget = 0.5 * kContactTolerance = 5e-5 m` olup dar faz temas toleransıyla uyumludur. CCD yalnızca öteleme hareketini kapsar; dönme kaynaklı tünelleme bu fazda kapsam dışıdır (ADR-005). Hızlı bir continuous temas öngörüldüğünde o adımda tüm hareketli cisimler en erken temas fraksiyonuna kadar ilerletilir; fiziksel impuls/restitution bir sonraki adımın normal temas çözümünde uygulanır. 20 kutuluk yığın için `kVelocityIterations` ADR-005 ile 20'ye yükseltilmiştir.

## İlgili sandbox sahnesi

`vectors_sandbox.exe --scene phase05_bullets` (veya `--scene bullets`, tuş `7`) üç şeritte continuous mermiyi discrete eşiyle karşılaştırır: ince statik bölmeye doğru `60 m/s` ile fırlatılan continuous mermiler bölmede durur, discrete mermiler bölmeyi tüneller ve sağdaki kalın yakalayıcıda durur. Continuous cisimlerin dış çizgisi yeşil çizilir. `--smoke` yedi sahnenin tamamını OpenGL 3.3 Core bağlamında doğrular; sandbox görsel demodur, resmi kanıt bu check exe'si ve CTest paketidir.
