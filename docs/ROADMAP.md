# Vectors — Yol Haritası

> **Durum:** Faz 9 tamamlandı (M4, v1.0.0); tüm fazlar tamamlandı
>
> **Güncel faz:** Tamamlandı (v1.0) — v1.0.0 etiketi için git commit/tag kullanıcı yönlendirmesi bekliyor
>
> **Son güncelleme:** 2026-12-29
>
> **Kural dosyası:** [`../AGENTS.md`](../AGENTS.md)

## 1. Amaç ve ilkeler

Vectors; C++20 ile yazılan, render bağımsız (headless), **2D'de başlayıp 3D'ye evrilen**, **gerçekçi fiziği düşük güç tüketimiyle** birleştiren bir katı cisim fizik motorudur.

Bu yol haritası takvim değil, **kanıt kapıları** dizisidir. Bir faz; kapsamı, doğrulama exe'si, testleri ve çıkış kriterleri kanıtlanmadan kapanmaz.

Temel ilkeler:

1. **Gerçekçi fizik:** SI birimleri; geometri ve yoğunluktan doğru kütle/eylemsizlik; impuls-momentum; Coulomb sürtünmesi; esneklik; kısıt tabanlı eklemler. Her davranış analitik hesap, korunum yasası veya değişmez testiyle doğrulanır. Görsel ikna edicilik tek başına kabul değildir.
2. **Az güç:** Aynı doğrulukta daha az CPU işi, bellek trafiği ve tahsis. Uyuyan dünyalar için iş yapılmaz; geniş faz dar faza elemeden önce çalışır; hot path tahsis etmez. Optimizasyon ölçümle yapılır, fizik toleransı pahasına değil.
3. **2D'den 3D'ye:** 2D, sağlam bir temel ve doğrulama alanıdır. 3D'ye özel tipler Faz 7'de gelir; 2D testleri ve algoritmaları korunur. 2D'yi 3D uğruna yeniden yazmak yasaktır.
4. **Determinizm:** Sabit zaman adımı, kararlı sıralama, sabit tohumlu testler. Aynı derleme + aynı girdi bit düzeyinde deterministik hedeflenir.
5. **Tek iş parçacığı, önce doğruluk:** Çok iş parçacığı, SIMD ve GPU fiziği v1.0 kapsamı dışındadır; ölçüm gerektirirse sonrasında değerlendirilir.

## 2. Performans ve güç bütçeleri

Ölçüm: **Release, tek iş parçacığı, ısınma hariç ortalama adım süresi**. Donanım, derleyici ve bayraklar `docs/benchmarks.md`'ye kaydedilir. Zamanlama bütçeleri Release'de zorunlu, Debug/sanitize'da `[SKIP]`'tir; fonksiyonel kısımlar her derlemede çalışır. Bütçeler kullanıcı onayı ve ADR olmadan gevşetilemez. Mümkünse gerçek güç/enerji ölçümü de raporlanır (ör. RAPL); bağlayıcı kapılar CPU süresi, sıfır tahsis ve `WorldStats` iş sayaçlarıdır.

| Bütçe | Hedef | Bağlayıcı doğrulama |
|---|---|---|
| 2D MVP | 200 dinamik cisim, temas yoğun sahne, ortalama **<= 8.0 ms/adım** | Faz 3 → `perf_200_bodies_2d` |
| 2D final | 1000 dinamik cisim, temas yoğun sahne, ortalama **<= 4.0 ms/adım** | Faz 6 → `perf_1000_bodies_2d` |
| 3D final | 500 dinamik cisim, temas yoğun sahne, ortalama **<= 8.0 ms/adım** | Faz 8/9 → `perf_500_bodies_3d`, `perf_500_bodies_3d_final` |
| Uyuyan sahne | Adım süresi aynı sahnenin aktif halinin **<= %20'si**; `WorldStats::solvedContactConstraints == 0` ve `WorldStats::awakeBodies == 0` | Faz 4, 6, 8, 9 ilgili uyku bütçesi check'leri |
| Tahsis | Isınma sonrası `World::step()` **sıfır heap tahsisi** | Faz 6 ve 9 tahsis check'leri |

> `WorldStats` alanları: `bodyCount`, `awakeBodies`, `sleepingBodies`, `broadphasePairs`, `narrowphasePairs`, `contactConstraints`, `solvedContactConstraints`, `solverIterations`.

## 3. Yol haritası nasıl kullanılır?

- **Güncel faz yalnızca burada tutulur.** AI ajanı işe başlarken bu bölümü ve ilgili fazı okur.
- Durum işaretleri: `[ ]` başlanmadı, `[~]` devam ediyor, `[x]` çıkış kriterleri kanıtlandı, `[!]` engellendi.
- Faz başlarken durum `[~]` yapılır. Faz yalnızca tüm çıkış kriterleri sağlandığında, kanıtları yazılarak `[x]` işaretlenir ve "Güncel faz" bir sonraki faza taşınır.
- Faz atlanmaz; sonraki fazın özelliği "hazırlık" adına erkenden eklenmez.
- Bir fazın kapsamı, check listesi veya bütçesi değişecekse kullanıcı onayı gerekir; değişiklik bu dosyaya işlenir.

## 4. Faz doğrulama exe'leri (genel sözleşme)

Kullanıcı her fazın sonunda o fazın kapsamını çalıştıran ve örnekleyen tek bir exe çalıştırır. Ayrıntılı sözleşme `AGENTS.md` §9'dadır; buradaki adlar ve davranış bağlayıcıdır.

- **Exe adı:** `vectors_phaseNN_check` (`NN = 00..09`).
- **Kaynak:** `examples/phaseNN_<slug>/main.cpp` ve `README.md`; ortak harness `examples/common/`.
- **Binary:** `build/dev/bin/vectors_phaseNN_check.exe` (Release için `build/release/bin/...`; Windows dışında `.exe` yok).
- **Çalıştırma:** Argümansız çalıştırma tüm zorunlu check'leri ve örnek senaryoyu koşar. `--list` check adlarını ve varsa `perf` etiketini listeler. `--seed <n>` desteklenir.
- **Çıktı:** `[RUN ] ad`, `[PASS] ad`, `[FAIL] ad — neden`, `[SKIP] ad — neden`; sonda `Summary: X passed, Y failed, Z skipped`.
- **Çıkış kodu:** `0` = FAIL yok; `1` = en az bir FAIL; `2` = geçersiz komut satırı.
- **Skip:** Yalnızca Release'e özel süre eşikleri Debug/sanitize'da skip edilir; fonksiyonel kısım çalışır. Başka skip kullanıcı onayı ister.
- **Kapsam:** Aşağıda her faz için listelenen check adları bağlayıcıdır. Check eklenebilir; silme/yeniden adlandırma/zayıflatma kullanıcı onayı ister.
- **CTest:** Test adı `phaseNN.check`, etiketi `phaseNN`. Örnek: `ctest --preset dev -L phase03 --output-on-failure`.
- **Tek başına yeterli değil:** Exe'nin geçmesi fazı kapatmaz; birim/senaryo/fuzz testleri, sanitizer, varsa benchmark ve doküman kriterleri de gereklidir.
- **Süre hedefi:** Varsayılan çalıştırma Release'de hedef olarak <= 60 saniyedir.
- **README içeriği:** Her örnek dizinindeki README; amacı, derleme/çalıştırma komutlarını, check listesini, beklenen çıktıyı ve varsa ilgili sandbox sahnesini anlatır.

```powershell
# Örnek: Faz 3 exe'sini derle ve çalıştır
cmake --build --preset dev --target vectors_phase03_check
.\build\dev\bin\vectors_phase03_check.exe

# Release'de performans bütçeleriyle birlikte
cmake --build --preset release --target vectors_phase03_check
.\build\release\bin\vectors_phase03_check.exe
```

### Exe envanteri

| Exe | Kaynak dizini | Kapsadığı alan | Durum |
|---|---|---|---|
| `vectors_phase00_check` | `examples/phase00_bootstrap/` | Build, public API link, harness, C++20 | `[x]` |
| `vectors_phase01_check` | `examples/phase01_math_core/` | 2D matematik, dönüşümler, AABB, handle | `[x]` |
| `vectors_phase02_check` | `examples/phase02_collision_2d/` | 2D şekiller, kütle, broadphase, narrowphase/manifold | `[x]` |
| `vectors_phase03_check` | `examples/phase03_dynamics_2d/` | 2D dinamik MVP, temas çözücü, sandbox | `[x]` |
| `vectors_phase04_check` | `examples/phase04_world_2d/` | Eklemler, filtre/olay, ada/uyku, sorgular | `[x]` |
| `vectors_phase05_check` | `examples/phase05_robustness_2d/` | 2D CCD, fuzz, determinizm | `[x]` |
| `vectors_phase06_check` | `examples/phase06_performance_2d/` | 2D performans, sıfır tahsis, snapshot, final | `[x]` |
| `vectors_phase07_check` | `examples/phase07_collision_3d/` | 3D matematik, şekiller, GJK/EPA, manifold | `[x]` |
| `vectors_phase08_check` | `examples/phase08_dynamics_3d/` | 3D dinamik, eklemler, 3D sandbox, bütçeler | `[x]` |
| `vectors_phase09_check` | `examples/phase09_release_3d/` | 3D CCD, fuzz, final bütçeler, v1.0 | `[x]` |

## 5. Faz özeti ve kilometre taşları

| Faz | Ad | Odak | Büyüklük | Durum |
|---|---|---|---|---|
| 0 | Bootstrap | CMake, test, harness, ADR altyapısı | S | `[x]` |
| 1 | 2D matematik ve çekirdek | `Vec2`, `Rot2`, `Transform2`, `AABB2`, handle | S | `[x]` |
| 2 | 2D çarpışma | Şekiller, kütle, broadphase, temas manifoldu | L | `[x]` |
| 3 | 2D dinamik MVP | Dünya, integratör, impuls çözücü, sandbox | L | `[x]` |
| 4 | 2D dünya özellikleri | Eklemler, filtre/olay, ada/uyku, sorgular | L | `[x]` |
| 5 | 2D sağlamlaştırma | CCD, fuzz, determinizm | L | `[x]` |
| 6 | 2D performans ve final | Sıfır tahsis, bütçeler, snapshot, API | M | `[x]` |
| 7 | 3D matematik ve çarpışma | `Vec3`, `Quat`, GJK/EPA, 3D manifold | XL | `[x]` |
| 8 | 3D dinamik ve eklemler | 3D çözücü, eklemler, sandbox, bütçeler | XL | `[x]` |
| 9 | 3D sağlamlaştırma ve v1.0 | 3D CCD, fuzz, final bütçeler, yayın | L | `[x]` |

**Kilometre taşları:**

- **M1 — 2D Playable Core (Faz 3, tamamlandı):** Eklem öncesi temel 2D dinamik; yığın, rampa, esneklik; 200 cisim bütçesi; görsel sandbox.
- **M2 — 2D Production-Ready (Faz 6):** Eklemler, uyku, CCD, determinizm, sıfır tahsis, 1000 cisim <= 4 ms, yayınlanabilir 2D API ve doküman.
- **M3 — 3D Playable Core (Faz 8, tamamlandı):** 3D konveks çarpışma, 3D dinamik, eklemler, 500 cisim <= 8 ms, 3D sandbox.
- **M4 — 3D Production-Ready / v1.0 (Faz 9, tamamlandı):** 3D CCD, fuzz, sıfır tahsis, final güç bütçeleri, doküman ve `v1.0.0` sürüm numarası/notları (git etiketi kullanıcı yönlendirmesi bekliyor).

## 6. Kapsam dışı (v1.0'a kadar)

Yumuşak cisim, sıvı, kumaş, dinamik konkav şekiller, karakter kontrolcüsü, tam oyun motoru, editör, GPU fiziği, ağ/rollback, çok iş parçacıklı çözücü, SIMD'ye özel optimizasyon, dinamik üçgen mesh. Statik üçgen mesh/heightfield v1.0 sonrası adayıdır. Hızlı dönen ince cisimlerin dönme kaynaklı tünellemesi v1.0'da garanti edilmez ve dokümante edilir.

## 7. Fazlar

### Faz 0 — Bootstrap ve mühendislik temeli

**Durum:** `[x]` · **Büyüklük:** S · **Check exe:** `vectors_phase00_check` (`examples/phase00_bootstrap/`)

**Amaç:** Boş depoyu tekrarlanabilir build, test ve doğrulama altyapısına kavuşturmak.

**Kapsam ve teslimler:**

- Git deposu, `.gitignore`, `README.md`, klasör düzeni.
- CMake >= 3.25, `CMakePresets.json` (`dev`, `release`, `sanitize`), Ninja, CTest; C++20, eklentiler kapalı, uyarılar hata. Çıktılar `build/<preset>/bin/`.
- `vectors` statik kütüphanesi (sürüm bildiren minimal public API), `vectors_tests`, Catch2 v3 pinli `FetchContent` ve bir smoke test.
- `vectors_example_common` harness'ı: check kaydı, `[PASS]/[FAIL]/[SKIP]` çıktısı, `Summary`, çıkış kodu, `--list`, deterministik tohum yardımcıları.
- `examples/phase00_bootstrap/main.cpp` ve `README.md`; CTest kaydı `phase00.check`, etiket `phase00`.
- `.clang-format`; `docs/adr/template.md`; ADR dizini.

**`vectors_phase00_check` kapsamı:**

- `library_links_and_reports_version` — `vectors` public API'siyle sürüm bilgisi okunur.
- `cpp20_standard_active` — derlemenin C++20 olduğu doğrulanır.
- `check_harness_detects_success_and_failure` — harness'ın başarı/başarısızlık raporlaması öz-testi.
- `deterministic_rng_known_sequence` — sabit tohumun bilinen diziyi ürettiği doğrulanır.

**Çıkış kriterleri:**

- `dev` ve `release` configure/build sıfır uyarıyla başarılı; smoke test ve `phase00.check` yeşil.
- `vectors_phase00_check --list` ve argümansız çalıştırma beklenen çıktı ve çıkış koduyla çalışıyor.
- README'deki build/test komutları gerçekten çalışıyor; CTest etiketi `phase00` mevcut.
- Araç zinciri destekliyorsa `sanitize` preset'i temiz; desteklemiyorsa nedeni README'de yazılı.

**Riskler:** Catch2 indirme adımı ağ erişimi gerektirebilir; sürüm pinlenir, çevrimdışı durum README'de not edilir.

**Kanıt:** Windows x64; CMake 4.3.2, Ninja 1.13.2, Git 2.55.0, GCC 16.1.0 (`dev`/`release`), Clang 22.1.8 (`sanitize`), Catch2 v3.8.1. `dev` ve `release` configure/build sıfır uyarıyla başarılı; `ctest --preset dev` ve `ctest --preset release` 2/2 geçti (`phase00.check`, `unit.library exposes a semantic version`); `ctest --preset dev -L phase00` 1/1 geçti. `vectors_phase00_check` üç presetde de 4 passed, 0 failed, 0 skipped ve çıkış 0 verdi; `--list` 4 check adı döndürdü (çıkış 0); `--seed 12345` tohumu raporladı (çıkış 0); eksik/geçersiz `--seed` ve bilinmeyen argüman çıkış 2 verdi. `sanitize` (Clang, RelWithDebInfo + ASan/UBSan) build ve CTest 2/2 temiz.

---

### Faz 1 — 2D matematik ve çekirdek veri modeli

**Durum:** `[x]` · **Büyüklük:** S · **Check exe:** `vectors_phase01_check` (`examples/phase01_math_core/`)

**Amaç:** 2D fiziğin doğrulanabilir matematik ve kimlik temelini kurmak.

**Kapsam ve teslimler:**

- `Real = float` (`include/vectors/math/real.hpp`); adlandırılmış tolerans yardımcıları ve sabitler.
- `Vec2`, `Rot2`, `Transform2`, `AABB2`; açı sarma `[-pi, pi)`, bileşim, ters, nokta dönüşümü.
- Jenerasyonlu handle altyapısı (`Handle<Tag>`, slot yeniden kullanımında eski handle'ı reddeden denetim) ve `BodyId` / `ShapeId` türleri.
- ADR-001: skaler hassasiyet ve tolerans politikası.
- Birim testleri: vektör işlemleri, dönüşüm tersi, açı sınırları, AABB, handle geçersizleşmesi.
- `examples/phase01_math_core/` check exe'si ve README'si.

**`vectors_phase01_check` kapsamı:**

- `vec2_operations_match_analytic_values`
- `rot2_angle_wrap_and_inverse`
- `transform2_compose_inverse_roundtrip`
- `aabb2_overlap_merge_contains`
- `handle_generation_rejects_stale_after_slot_reuse`
- `seeded_rng_known_sequence_reproducible`

**Çıkış kriterleri:**

- Check exe'si ve birim testleri `dev`/`release`'de yeşil; sanitizer temiz.
- Matematik tipleri değer türüdür, heap tahsis etmez; toleranslar adlandırılmıştır.
- 3D tipleri (`Vec3`, `Quat`, `Transform3`) henüz eklenmemiştir.
- ADR-001 yazılmış ve kabul edilmiştir.

**Riskler:** `±pi` sınırında açı sarma ve float tolerans seçimi; sınır testleri zorunludur.

**Kanıt:** Windows x64; CMake 4.3.2, Ninja 1.13.2, GCC 16.1.0 (`dev`/`release`), Clang 22.1.8 (`sanitize`), Catch2 v3.8.1. `dev`, `release` ve `sanitize` temiz (0 uyarı) derlendi; her üç presetde CTest 23/23 geçti (`phase00.check`, `phase01.check`, 21 unit testi). `vectors_phase01_check` üç presetde de 6 passed, 0 failed, 0 skipped ve çıkış 0 verdi; `--list` 6 check adı döndürdü (çıkış 0), `--seed 12345` tohumu raporladı (çıkış 0), bilinmeyen argüman çıkış 2 verdi; `ctest --preset dev -L phase01` 1/1 geçti. `Vec2`/`Rot2`/`Transform2`/`AABB2` ve `BodyId`/`ShapeId` trivially copyable değer türleri olarak `static_assert` ile doğrulandı; 3D tipi eklenmedi. ADR-001 yazıldı ve kabul edildi; `clang-format --dry-run --Werror` temiz.

---

### Faz 2 — 2D çarpışma algılama

**Durum:** `[x]` · **Büyüklük:** L · **Check exe:** `vectors_phase02_check` (`examples/phase02_collision_2d/`)

**Amaç:** 2D şekiller, kütle özellikleri, geniş faz ve dar fazı dinamikten bağımsız olarak doğrulamak.

**Kapsam ve teslimler:**

- Şekiller: `Circle`, `Box` (OBB), `ConvexPolygon`; doğrulama, dünya-uzayı AABB, yoğunluktan kütle ve eylemsizlik hesabı.
- Geniş faz: brute-force oracle + üretim yapısı (Sweep-and-Prune veya dinamik AABB ağacı). ADR-002 bu kararı kaydeder.
- Dar faz: daire-daire, daire-çokgen, çokgen-çokgen (SAT + referans/olay kenarı kırpma).
- Temas manifoldu: 2D'de en fazla 2 nokta; normal A'dan B'ye, pozitif penetrasyon, deterministik nokta sırası ve feature kimlikleri. Çift sırası kanonik ve tekildir.
- `examples/phase02_collision_2d/` check exe'si ve README'si.

**`vectors_phase02_check` kapsamı:**

- `circle_circle_analytic_contact`
- `circle_polygon_face_and_vertex_contacts`
- `polygon_polygon_box_face_two_points`
- `polygon_polygon_rotated_edge_case`
- `deep_containment_normal_and_depth`
- `pair_flip_symmetry_randomized`
- `mass_properties_match_analytic_formulas`
- `broadphase_matches_bruteforce_oracle`
- `randomized_500_pairs_no_nan`

**Çıkış kriterleri:**

- Tüm check'ler ve birim testleri yeşil; randomize testler sabit tohumlu ve tekrarlanabilir.
- Geniş faz çift kümesi, randomize sahnelerde oracle ile birebir aynı; çift tekrarı yok.
- A/B ters çevrildiğinde normal ters döner, derinlik korunur; hiçbir girdide NaN/sonsuz değer yok.
- Geçersiz şekiller (negatif yarıçap, dejenere çokgen, negatif yoğunluk) açık hatayla reddedilir.
- Dinamik/çözücü henüz yoktur; ADR-002 yazılmıştır.

**Riskler:** Kırpma sonrası dejenere kenarlar ve derin iç içe geçme; oracle karşılaştırması ve sabit tohumlu rastgele testlerle azaltılır.

**Kanıt:** Windows x64; CMake 4.3.2, Ninja 1.13.2, GCC 16.1.0 (`dev`/`release`), Clang 22.1.8 (`sanitize`), Catch2 v3.8.1. `dev`, `release` ve `sanitize` temiz (0 uyarı) derlendi; her üç presetde CTest 41/41 geçti (`phase00.check`, `phase01.check`, `phase02.check`, 38 unit testi; Faz 2'de 17 yeni test vakası eklendi). `vectors_phase02_check` üç presetde de 10 passed, 0 failed, 0 skipped ve çıkış 0 verdi; zorunlu 9 check adı `--list` çıktısında mevcut (çıkış 0), `--seed 12345` rastgele sahneleri tekrarlanabilir biçimde yeniden üretti (çıkış 0), bilinmeyen argüman çıkış 2 verdi; `ctest --preset dev -L phase02` 1/1 geçti. Ölçüm: `vectors_phase02_check` Debug/Release ~0.1 sn, sanitizer CTest toplam ~1.3 sn. `clang-format --dry-run --Werror` proje kaynaklarında temiz; 3D tipi eklenmedi; `Collide` ve `Broadphase::ComputePairs` tahsis yapmaz (çağıranın `outPairs` kapasitesi yeterliyken). ADR-002 yazıldı ve kabul edildi (Sweep-and-Prune; brute-force yalnızca oracle).

---

### Faz 3 — 2D dinamik MVP (M1)

**Durum:** `[x]` · **Büyüklük:** L · **Check exe:** `vectors_phase03_check` (`examples/phase03_dynamics_2d/`)

**Amaç:** Gerçekçi, deterministik ve görsel olarak incelenebilir 2D katı cisim simülasyonunun ilk çalışan sürümünü üretmek.

**Kapsam ve teslimler:**

- `World`: sabit adım, gövde ekleme/kaldırma, `BodyType::{Static, Dynamic, Kinematic}`, kütle/eylemsizlik, kuvvet/tork/impuls, yerçekimi, damping, yarı-örtük Euler.
- Malzeme: sürtünme ve restitution; AGENTS.md'deki varsayılan karışım kuralları; restitution hız eşiği.
- Temas çözücü: sıralı impuls, sıcak başlangıç, Coulomb sürtünmesi, temas kalıcılığı ve konum düzeltmesi. Konum düzeltme yöntemi ADR-003 ile seçilir (split impulse / NGS karşılaştırması).
- `WorldStats` sayaçları (en az AGENTS.md §7'deki alanlar); istatistik toplamak tahsis yapmaz.
- Sandbox: 2D render kütüphanesi seçimi ADR-004; `phase03_stack`, `phase03_ramp`, `phase03_restitution` sahneleri ve temel debug çizimi.
- `examples/phase03_dynamics_2d/` check exe'si ve README'si.

**`vectors_phase03_check` kapsamı:**

- `free_fall_analytic` — serbest düşüş konumu analitik çözümle tolerans içinde.
- `projectile_motion_analytic` — yatay hızlı eğik atış menzili ve tepe noktası analitik çözümle uyumlu.
- `kinematic_transport_analytic` — sabit hızlı kinematic cisim analitik konumda ilerler.
- `elastic_collision_momentum_and_energy` — esnek kafa kafaya çarpışmada momentum ve kinetik enerji korunur.
- `restitution_coefficient_behavior` — ayrılma hızı, `e` katsayısı ve yaklaşma hızı ilişkisini sağlar; momentum korunur.
- `friction_stopping_distance` — sabit sürtünmeli düzlemde durma mesafesi analitik tahminle uyumlu.
- `stack_10_boxes_stable_10s` — 10 kutu 10 saniye kararlı; penetrasyon ve sürüklenme tanımlı tolerans içinde, NaN yok.
- `deterministic_repeatability` — aynı tohumlu sahne iki kez çalıştırıldığında son durum hash'i aynı.
- `perf_200_bodies_2d` — `[perf]` 200 dinamik cisim, temas yoğun sahne, ortalama <= 8.0 ms/adım (Release zorunlu; Debug'da süre `[SKIP]`).

**Çıkış kriterleri:**

- Tüm check'ler, birim/senaryo testleri ve sanitizer yeşil.
- Analitik ve korunum toleransları check içinde adlandırılmış ve gerekçeli; hiçbir sahnede NaN/sonsuz değer yok.
- Release'de `perf_200_bodies_2d` bütçesi karşılanmış ve sonuç kaydedilmiş.
- Sandbox'ta üç sahne çalışıyor; stack sahnesi gözle de makul görünüyor (check exe'sinin yerini tutmaz).
- ADR-003 ve ADR-004 yazılmış; **M1** tamamlanmıştır.

**Riskler:** Çözücü kararsızlığı ve yığın titremesi; ADR-003'te karşılaştırmalı senaryo, sıcak başlangıç ve yeterli iterasyonla azaltılır. Görsel ayar uğruna tolerans gevşetilmez.

**Kanıt:** Windows x64 (13th Gen Intel Core i5-13500H); CMake 4.3.2, Ninja 1.13.2, GCC 16.1.0 (`dev`/`release`), Clang 22.1.8 (`sanitize`), Catch2 v3.8.1, GLFW 3.4, GLAD v2.0.8. `dev`, `release` ve `sanitize` temiz (0 uyarı) derlendi; her üç presetde CTest 58/58 geçti (`phase00..03.check`, 54 unit testi; Faz 3'te 16 yeni birim/senaryo testi eklendi). `vectors_phase03_check` Release'de 10 passed, 0 failed, 0 skipped; `dev` ve `sanitize`'da 9 passed, 0 failed, 1 skipped (yalnızca `perf_200_bodies_2d` süre eşiği `[SKIP]`, fonksiyonel kısım çalıştı), üçünde de çıkış 0. `--list` 10 check ve `perf_200_bodies_2d [perf]` etiketini yazdı (çıkış 0); `--seed 12345` çalıştı (çıkış 0); bilinmeyen argüman/eksik `--seed` çıkış 2 verdi; `ctest --preset dev -L phase03` 1/1 geçti. Ölçüm (Release, tek iş parçacığı, 60 ısınma + 120 ölçüm adımı): `perf_200_bodies_2d` 200 dinamik + 3 statik cisim, 400 temas, ortalama **0.428 ms/adım <= 8.0 ms** (tekrarlanan çalıştırmalarda 0.43–1.41 ms). `vectors_sandbox.exe --smoke` üç presetde de çıkış 0 verdi: OpenGL 3.3 Core bağlamı, üç sahnenin 120 adımı ve çizimi, `glGetError == GL_NO_ERROR` (`phase03_stack` 13 cisim/20 temas, `phase03_ramp` 11/16, `phase03_restitution` 6/2). `phase03_stack` görsel pencerede 182 adımda incelendi: 10 kutu düşey ve hizalı duruyor, temas noktası/normal çizimleri görünür ve makul. ADR-003 (sıralı impuls + sıcak başlangıç + Coulomb + split impulse; NGS/Baumgarte karşılaştırıldı) ve ADR-004 (OpenGL 3.3 Core + GLFW 3.4 + GLAD v2.0.8, yalnızca `sandbox/`) yazıldı ve kabul edildi; **M1** tamamlandı. `clang-format --dry-run --Werror` 49 proje kaynağında temiz; 3D tipi eklenmedi; hot path tamponları `AddBody` sırasında önceden ayrılır (sıfır tahsis ölçümü Faz 6 kapsamındadır). Riskler: piramit sürtünme yaklaşımı, yüksek kütle oranlarında sabit 10 hız iterasyonu, `0.1 m` sıcak başlangıç eşleşme yarıçapı ve derin penetrasyonda `kMaxCorrectionVelocity` sınırı; ayrıntı ADR-003'tedir.

---

### Faz 4 — 2D dünya özellikleri: eklemler, olaylar, uyku, sorgular

**Durum:** `[x]` · **Büyüklük:** L · **Check exe:** `vectors_phase04_check` (`examples/phase04_world_2d/`)

**Amaç:** 2D motoru gerçek kullanıma yaklaştırmak: eklemler, filtreleme, sensörler/olaylar, adalar/uyku ve sahne sorguları.

**Kapsam ve teslimler:**

- Eklemler: `Distance`, `Revolute`, `Prismatic`, `Weld`; `Revolute` ve `Prismatic` için limit ve motor; `collideConnected` davranışı; eklemlerde sıcak başlangıç.
- Çarpışma filtreleme: kategori/maske/grup; sensörler (fiziksel yanıt yok, olay var); deterministik sıralı `begin`/`end` temas olayları; olay tamponları ısınma sonrası tahsis yapmaz.
- Adalar ve uyku: ada bazlı çözüm, uyku eşikleri, kuvvet/impuls/yeni temas/eklem değişimiyle uyandırma; `WorldStats` güncel.
- Sahne sorguları: 2D ışın (ray cast) en yakın isabet/normal/mesafe ve AABB/bölge örtüşme sorgusu.
- Sandbox: `phase04_pendulum`, `phase04_chain`, `phase04_slider` sahneleri.
- `examples/phase04_world_2d/` check exe'si ve README'si.

**`vectors_phase04_check` kapsamı:**

- `revolute_pendulum_energy_and_length` — sarkaç bağlantı uzunluğu ve enerji sürüklenmesi tolerans içinde.
- `revolute_limit_and_motor` — açı limiti durdurur; motor hedef hıza yakınsar.
- `prismatic_limit_and_motor` — doğrusal limit durdurur; motor hedef hıza yakınsar.
- `distance_joint_chain_stability` — 10 halkalı zincir kopmaz, uzama tolerans içinde, NaN yok.
- `weld_joint_drift_under_load` — yük altında kaynaklı gövdenin bağıl konum/açı sürüklenmesi tolerans içinde.
- `collision_filter_matrix` — kategori/maske/grup kuralları beklenen çiftleri engeller/izin verir.
- `sensor_begin_end_events_once` — sensöre giriş/çıkış olayları tam bir kez ve deterministik sırada üretilir; cisim sapmaz.
- `island_sleep_and_wake_rules` — yığın uyur; dış impuls/yeni temas/eklem değişimi ilgili adayı uyandırır.
- `raycast_and_region_queries` — ışın isabet/isabet yok/sıralama ve bölge sorgusu beklenen kümeyi verir.
- `perf_sleeping_scene_low_power` — `[perf]` 200 cisimlik uyuyan sahne: Release'de adım süresi aktif halin <= %20'si; tüm derlemelerde `solvedContactConstraints == 0` ve `awakeBodies == 0` (Debug'da yalnız süre `[SKIP]`).

**Çıkış kriterleri:**

- Tüm check'ler, birim/senaryo testleri ve sanitizer yeşil; önceki fazların check'leri de yeşil.
- Eklem limitleri/motorları, filtreleme, sensör olayları ve uyandırma kuralları testle kanıtlanmış.
- `perf_sleeping_scene_low_power` Release bütçesi karşılanmış; sayaçlar uyuyan sahnede sıfır çözücü işini doğruluyor.
- Sandbox eklem sahneleri çalışıyor.

**Riskler:** Eklem kararlılığı ve uyandırma hataları; her eklem türü ve uyandırma yolu için ayrı senaryo. Olay sırası determinizmi için kararlı sıralama.

**Kanıt:** Windows x64 (13th Gen Intel Core i5-13500H); CMake 4.3.2, Ninja 1.13.2, GCC 16.1.0 (`dev`/`release`), Clang 22.1.8 (`sanitize`), Catch2 v3.8.1, GLFW 3.4, GLAD v2.0.8. `dev`, `release` ve `sanitize` temiz (0 uyarı) derlendi; her üç presetde CTest 93/93 geçti (`phase00..04.check`, 88 unit/senaryo testi; Faz 4'te 34 yeni birim/senaryo testi eklendi). `vectors_phase04_check` Release'de 10 passed, 0 failed, 0 skipped; `dev` ve `sanitize`'da 9 passed, 0 failed, 1 skipped (yalnızca `perf_sleeping_scene_low_power` süre eşiği `[SKIP]`, sayaç ve fonksiyonel kısımlar PASS), üçünde de çıkış 0. `--list` 10 zorunlu check adını ve `perf_sleeping_scene_low_power [perf]` etiketini yazdı (çıkış 0); `--seed 12345` çalıştı (çıkış 0); bilinmeyen argüman ve eksik `--seed` çıkış 2 verdi; `ctest --preset dev -L phase04` 1/1 geçti. Ölçüm (Release, tek iş parçacığı, 200 dinamik + 3 statik kutu, 60 ısınma + 120 ölçüm adımı): uyuyan sahne `0.000228 ms/adım` (tekrarlanan çalıştırmada 0.000478 ms/adım), aynı sahnenin aktif hali `0.193598 ms/adım` (0.209032 ms/adım) — oran **~%0.1–0.2 <= %20**; uyuyan sahnede `solvedContactConstraints == 0`, `awakeBodies == 0`, `sleepingBodies == 200`, `solverIterations == 0`. `vectors_sandbox.exe --smoke` üç presetde de çıkış 0 verdi: OpenGL 3.3 Core bağlamı, altı sahnenin 120 adımı ve çizimi (`phase03_stack` 13 cisim, `phase03_ramp` 11/16 temas, `phase03_restitution` 6/2, `phase04_pendulum` 2, `phase04_chain` 7, `phase04_slider` 2), `glGetError == GL_NO_ERROR`; `phase04_*` sahneleri eklem çapaları ve bağlantı çizgileriyle çizilir. Eklem çözücüsü (dört tür, sıcak başlangıç, hız düzeyi Baumgarte), filtreleme (kategori/maske/grup), sensörler (kısıtsız, olaylı), deterministik `Begin`/`End` olayları, ada tabanlı çözüm/uyku/uyandırma, `WorldStats`, ışın ve AABB/bölge sorguları public API Doxygen'i ve `examples/phase04_world_2d/README.md`'deki adlandırılmış toleranslarla belgelenmiştir; 3D tipi eklenmedi. `clang-format --dry-run --Werror` tüm proje kaynaklarında temiz. Riskler: eklem limit/motor yakınsaması ve uyandırma zincirleri her eklem türü/senaryo ve check ile test edilir; uyuyan 200 kutuluk yığın mikro titreme nedeniyle 30 saniyelik deterministik settle penceresine kadar sürebilir; olay sırası kanonik çift sırasına bağlıdır.

---

### Faz 5 — 2D sağlamlaştırma, CCD ve determinizm

**Durum:** `[x]` · **Büyüklük:** L · **Check exe:** `vectors_phase05_check` (`examples/phase05_robustness_2d/`)

**Amaç:** Hızlı cisimler, rastgele sahneler ve uzun simülasyonlar altında 2D motorun güvenilirliğini kanıtlamak.

**Kapsam ve teslimler:**

- 2D sürekli çarpışma algılama (CCD): `MotionQuality::{Discrete, Continuous}`; sürekli modda hızlı cisim ile statik/kinematik ince engel ve hızlı cisim–hızlı cisim çarpışmaları tünellemeden yakalanır. Yöntem ADR-005 ile kaydedilir.
- Temas/yığın kararlılığı iyileştirmeleri; sürtünme ve restitution uç durumları; tünelleme regresyonları.
- Determinizm denetimi: kararlı çift/temas sırası, tohumlanmış fuzz tekrarı, snapshot hash karşılaştırması.
- Fuzz altyapısı: `tests/fuzz/` içinde sabit tohumlu hızlı fuzz testleri; check exe'sinde 200 sahnelik çalıştırma.
- Sandbox: `phase05_bullets` sahnesi (discrete/continuous karşılaştırması).
- `examples/phase05_robustness_2d/` check exe'si ve README'si.

**`vectors_phase05_check` kapsamı:**

- `ccd_bullet_vs_thin_static_wall` — çok hızlı mermi ince statik duvarı geçmez; continuous mod ilk temasta durdurur, NaN yok.
- `ccd_bullet_vs_thin_kinematic_wall` — hareketli ince kinematic duvarı hızlı cisim tünellemez.
- `ccd_two_fast_bodies_collide` — iki hızlı cisim birbirini tünellemeden algılar.
- `ccd_improves_over_discrete_baseline` — aynı sahne discrete modda tünellerken continuous modda tünellemez (check'in duyarlılığını kanıtlar).
- `determinism_fuzz_replay` — sabit tohumlu rastgele sahne iki kez aynı son durum hash'ini verir.
- `fuzz_200_random_scenes_no_nan` — 200 rastgele sahne x 120 adım; NaN/sonsuz değer, patlama veya çökme yok.
- `stack_20_boxes_robustness` — 20 kutuluk yığın uzun simülasyonda kararlı; hız ve penetrasyon sınırlı.

**Çıkış kriterleri:**

- Tüm check'ler, birim/senaryo/fuzz testleri ve sanitizer yeşil; tüm önceki faz check'leri yeşil.
- CCD regresyonları tünellemeyi engelliyor; discrete/continuous farkı belgelenmiş.
- Deterministik tekrar ve fuzz testleri sabit tohumla kararlı; tohumlar çıktıda raporlanıyor.
- ADR-005 yazılmış; CCD'nin performans etkisi not edilmiş (asıl ölçüm Faz 6'da).

**Riskler:** TOI/sürekli algılama uç durumları ve hızlı cisim–hızlı cisim karmaşıklığı; ADR-005'te kapsam ve iterasyon sınırları netleştirilir. Çözülemeyen uç durum sessizce kapsam dışına atılamaz; düzeltilir veya kullanıcı onayıyla kapsam revize edilir.

**Kanıt:** Windows x64 (13th Gen Intel Core i5-13500H); CMake 4.3.2, Ninja 1.13.2, GCC 16.1.0 (`dev`/`release`), Clang 22.1.8 (`sanitize`), Catch2 v3.8.1, GLFW 3.4, GLAD v2.0.8. `dev`, `release` ve `sanitize` temiz (0 uyarı) derlendi; her üç presetde CTest 108/108 geçti (`phase00..05.check` ve 102 birim/senaryo/fuzz testi; Faz 5'te 14 yeni test vakası: 7 CCD birim testi, 4 sağlamlaştırma senaryosu, 3 fuzz/determinizm testi). `vectors_phase05_check` üç presetde de 7 passed, 0 failed, 0 skipped ve çıkış 0 verdi; `--list` 7 zorunlu check adını yazdı (çıkış 0), `--seed 12345` çalıştı (çıkış 0), geçersiz argüman/tohum çıkış 2 verdi; `ctest --preset dev -L phase05` 1/1 geçti (Release'de check ~0.10 sn, CTest 0.09 sn; 60 sn hedefi içinde). Varsayılan tohum `6840227782638526189` ile check çıktısı: `ccd_bullet_vs_thin_static_wall` minimum x `-0.059950` (ilk temasta durdu); `ccd_bullet_vs_thin_kinematic_wall` maksimum penetrasyon `0.000051 m`; `ccd_two_fast_bodies_collide` minimum ayrılma `0.199949 m`; `ccd_improves_over_discrete_baseline` aynı sahnede discrete son x `119.500000 m` (tünelleme) continuous son x `-0.059950 m` (yakalama); `determinism_fuzz_replay` final hash `0xf5e2fd230f046105` tekrarda eşleşti; `fuzz_200_random_scenes_no_nan` 200 sahne x 120 adımda sonlu kaldı (maks |konum| `9.033123 m`, maks hız `17.780008 m/s`, maks açısal hız `39.469074 rad/s`); `stack_20_boxes_robustness` 10 s boyunca kararlı kaldı (penetrasyon `0.002083 m`, hız `0.001565 m/s`, sürüklenme `0.010469 m`, üst y `19.968182 m`). CCD yöntemi ADR-005'te kaydedildi (öteleme tabanlı swept TOI: daire-daire, daire-çokgen, çokgen-çokgen swept SAT; en erken TOI'ye göre hareketli cisimlerin global kırpılması; impuls/restitution ertesi adımın normal temas çözümünde; sensör/filtre/`collideConnected=false` hariç; dönme kaynaklı tünelleme kapsam dışı ve belgeli) ve ADR-003'e ADR-005 supersede notu eklendi. `vectors_sandbox.exe --smoke` üç presetde de çıkış 0 verdi: OpenGL 3.3 Core bağlamı, yedi sahnenin (`phase03_*`, `phase04_*`, `phase05_bullets` 9 cisim) 120 adımı ve çizimi, `glGetError == GL_NO_ERROR`; `phase05_bullets` continuous/discrete mermi çiftlerini yeşil continuous dış çizgiyle gösterir. `clang-format --dry-run --Werror` 67 proje kaynağında temiz. Riskler: dönme kaynaklı CCD tünellemesi v1.0 kapsam dışı; continuous modda swept TOI taraması ve global kırpma ek iş yükü getirir, asıl performans etkisi `docs/benchmarks.md` ile Faz 6'da ölçülecektir.

---

### Faz 6 — 2D performans, düşük güç ve üretim hazırlığı (M2)

**Durum:** `[x]` · **Büyüklük:** M · **Check exe:** `vectors_phase06_check` (`examples/phase06_performance_2d/`)

**Amaç:** 2D motoru düşük güç bütçeleriyle üretim kullanımına hazır hale getirmek ve API'yi sabitlemek.

**Kapsam ve teslimler:**

- `vectors_bench` benchmark hedefleri ve `docs/benchmarks.md` (donanım, derleyici, bayraklar, önce/sonra sayıları).
- Profil tabanlı optimizasyonlar: hot path'te sıfır heap tahsisi, geniş/dar faz ve çözücüde gereksiz kopya/geçişlerin kaldırılması; fiziksel çıktı korunarak ölçülmüş iyileştirmeler.
- `WorldStats` ve `DebugDraw` public callback'i; bellek içi snapshot/serialization ve dosya G/Ç'si `tools/` katmanında; deterministik replay.
- 2D public API incelemesi, İngilizce API dokümanı, README ve örneklerin tamamlanması.
- Sandbox: `phase06_2d_gallery` (tüm 2D sahneleri ve debug çizimi).
- `examples/phase06_performance_2d/` check exe'si ve README'si.

**`vectors_phase06_check` kapsamı:**

- `steady_state_step_zero_allocations` — ısınmış dünyada ölçülen 300 adımda heap tahsisi 0 (tüm derlemelerde zorunlu).
- `broadphase_matches_oracle_1000` — 1000 cisimlik randomize sahnede geniş faz çiftleri brute-force oracle ile aynı.
- `stack_50_boxes_stable_10s` — 50 kutuluk yığın 10 saniye kararlı; penetrasyon ve sürüklenme tanımlı tolerans içinde.
- `snapshot_replay_deterministic` — snapshot'tan yeniden yükleme + 300 adım, orijinal çalıştırmayla aynı son hash'i verir.
- `perf_1000_bodies_2d` — `[perf]` 1000 dinamik cisim, temas yoğun sahne, ortalama <= 4.0 ms/adım (Release zorunlu; Debug'da süre `[SKIP]`).
- `perf_resting_1000_low_power` — `[perf]` 1000 cisim uyuduktan sonra adım süresi aktif halin <= %20'si; `solvedContactConstraints == 0` ve `awakeBodies == 0` (Debug'da yalnız süre `[SKIP]`, sayaçlar zorunlu).

**Çıkış kriterleri:**

- Tüm check'ler, birim/senaryo/fuzz testleri ve sanitizer yeşil; tüm önceki faz check'leri yeşil.
- `perf_1000_bodies_2d` <= 4.0 ms ve uyku bütçesi Release'de karşılanmış; sonuçlar `docs/benchmarks.md`'de.
- `steady_state_step_zero_allocations` tüm derlemelerde geçiyor.
- 2D API ve dokümanlar tamamlanmış; **M2** tamamlanmıştır. 3D'ye özel tip/özellik eklenmemiştir.

**Riskler:** Erken/ölçümsüz optimizasyon ve API'de son dakika değişikliği; her optimizasyon önce/sonra ölçümü ve değişmeyen fizik testleriyle yapılır. 60 saniyelik check hedefi aşılırsa benchmark ve check süreleri ayrılır.

**Kanıt:** Windows x64 (13th Gen Intel Core i5-13500H); CMake 4.3.2, Ninja 1.13.2, GCC 16.1.0 (`dev`/`release`), Clang 22.1.8 (`sanitize`), Catch2 v3.8.1, GLFW 3.4, GLAD v2.0.8. `dev`, `release` ve `sanitize` temiz (0 uyarı) derlendi; her üç presetde CTest 120/120 geçti (`phase00..06.check` ve 113 birim/senaryo/fuzz testi; Faz 6'da 11 yeni vaka: 3 snapshot, 5 `DebugDraw`, 2 `tools/` dosya G/Ç, 1 `Rot2::FromCosSin`). Kayıtlar: `vectors_bench` (`benchmarks/main.cpp`) ve `docs/benchmarks.md`; profil tabanlı optimizasyonlar (Broadphase sıralı id + `std::sort`, `detail::CollideTrusted`/`ComputeWorldAabbTrusted`, poligon edge normalleri, dar `ReserveForCount`) önce/sonra ölçümleriyle kaydedildi (dense 1000 cisim 1.6060 → 1.3948 ms/adım, hash `0x233102cbe0e81d40` sabit; 50 kutu 0.0353 → 0.0324 ms/adım, hash `0xce9ecd8a58fcba37` sabit; broadphase sorgu 0.22922 → 0.20023 ms, rebuild 0.12029 → 0.01011 ms/adım; dar faz kutu-kutu 0.00013 → 0.00011 ms/çağrı, checksum 171432; resting uyuyan 0.00119 ms/adım vs aktif 1.0177 ms/adım = %0.12). `vectors_phase06_check`: Release 6 passed, 0 failed, 0 skipped (çıkış 0); `dev` ve `sanitize` 4 passed, 0 failed, 2 skipped (yalnız süre/oran `[SKIP]`, uyku sayaçları doğrulandı); `--list` altı zorunlu check'i `[perf]` etiketleriyle yazdı (çıkış 0), `--seed 12345` 6/6 geçti (çıkış 0), geçersiz argüman çıkış 2 verdi; `ctest --preset release -L phase06` 1/1 (~0.67 sn, 60 sn hedefi içinde). Varsayılan tohum `6840227782638526189` ile Release ölçümleri: `steady_state_step_zero_allocations` 300 adımda 0 heap tahsisi; `broadphase_matches_oracle_1000` silme sonrası 3289 çift brute-force oracle ile aynı; `stack_50_boxes_stable_10s` maks penetrasyon `0.037287 m`, sürüklenme `0.019194 m`, hız `0.000000 m/s`, min merkez y `0.4455 m`; `snapshot_replay_deterministic` 4165 bayt bit-exact round-trip, 300 adım sonrası hash `0x5a72bbbf5a6ee407` eşleşti, bozuk/kesik snapshot dünyayı değiştirmeden reddedildi; `perf_1000_bodies_2d` 120 adımda `1.4635 ms/adım` ≤ 4.0 ms (1003 cisim, 2010 temas, 1930 çözülen); `perf_resting_1000_low_power` uyuyan `0.00126 ms/adım` vs aktif `1.0154 ms/adım` = %0.12 ≤ %20, `solvedContactConstraints == 0`, `awakeBodies == 0`, 250 adımda uyudu. Public API: `World::SaveSnapshot`/`LoadSnapshot` (`vectors/world/snapshot.hpp`), `World::DrawDebug` + `DebugDrawOptions` (`vectors/world/debug_draw.hpp`), `Vectors::tools` dosya G/Ç (`tools/snapshot_io.{hpp,cpp}`, 64 MiB sınırı); İngilizce `docs/API_2D.md` ve ADR-009 yazıldı. Sandbox: `phase06_2d_gallery` (28 cisim, 21 temas) tüm 2D sahneleri birleştirir ve debug çizimi public `World::DrawDebug` callback'ini kullanır; `--smoke` sekiz sahneyle çıkış 0 verdi. `clang-format --dry-run --Werror` 79 proje kaynağında temiz. Riskler: snapshot formatı v1 ve yalnızca v1 yüklenir; `ReserveForCount` patolojik tümü-üst-üste sahnede ilk adımda bir kez büyüyebilir (kod yorumunda belgeli); gerçek güç/enerji ölçümü (ör. RAPL) bu ortamda alınmadı, düşük güç göstergesi CPU süresi, uyku sayaçları ve sıfır tahsistir.

---

### Faz 7 — 3D matematik ve çarpışma algılama

**Durum:** `[x]` · **Büyüklük:** XL · **Check exe:** `vectors_phase07_check` (`examples/phase07_collision_3d/`)

**Amaç:** 3D dinamikten önce sağlam 3D geometri, konveks çarpışma ve temas manifoldu temelini kurmak.

**Kapsam ve teslimler:**

- `Vec3`, `Quat`, `Transform3`, `Mat3`, `AABB3`, ortonormal taban yardımcıları; 3D sağ el kuralı sözleşmeleri.
- Şekiller: `Sphere`, `Box` (OBB), `Capsule`, `ConvexHull`; destek fonksiyonları (support mapping), kütle ve 3x3 eylemsizlik tensörü.
- Geniş faz: 3D AABB ağacı/SAP (mevcut yapının uzantısı veya yeni seçim); brute-force oracle ve deterministik çift sırası.
- Dar faz (ADR-006): konveks-konveks için GJK + EPA; doğrulanmış analitik hızlı yollar (ör. küre-küre, küre-kutu/kapsül); en fazla 4 noktalı temas manifoldu (yüz kırpma/indirgeme, feature kimlikleri, deterministik sıra). Box-box yüz teması 4 noktaya kadar üretilir.
- EPA için iterasyon limiti, derin iç içe geçme davranışı ve sonlu/sıfır olmayan normal garantisi.
- 2D check'lerinin ve testlerinin tamamı yeşil kalır.
- `examples/phase07_collision_3d/` check exe'si ve README'si. Görsel 3D önizleme opsiyoneldir; zorunlu 3D sandbox Faz 8'dedir.

**`vectors_phase07_check` kapsamı:**

- `vec3_quat_transform3_roundtrip`
- `sphere_sphere_analytic_contact`
- `sphere_box_and_capsule_analytic_contacts`
- `box_box_face_contact_up_to_four_points`
- `gjk_epa_matches_analytic_oracles`
- `mass_properties_3d_match_formulas`
- `pair_flip_symmetry_randomized_3d`
- `broadphase3d_matches_bruteforce_oracle`
- `randomized_convex_pairs_no_nan`
- `epa_deep_overlap_respects_iteration_cap`

**Çıkış kriterleri:**

- Tüm check'ler, birim testleri ve sanitizer yeşil; tüm 2D check'leri yeşil.
- Randomize testlerde NaN/sonsuz değer yok; A/B ters çevrildiğinde normal ters dönüyor, derinlik sonlu ve pozitif kalıyor.
- Geniş faz oracle ile aynı; 3D şekil kütle/eylemsizlikleri analitik formüllerle doğrulanmış.
- ADR-006 yazılmış; desteklenen/edilmeyen şekil çiftleri ve manifold sınırları belgelenmiş.
- Henüz 3D dinamik yoktur; kapsam dışına taşan "hazırlık" eklenmemiştir.

**Riskler:** GJK/EPA yakınsama ve dejenere uç durumlar; genel konveks hull'lar için manifold kalitesi. Analitik oracle'lar, iterasyon limiti, sabit tohumlu rastgele testler ve box/küre/kapsül için doğrulanmış yollar ile azaltılır. Bu faz en yüksek teknik riskli fazdır; çıkış kriterleri kanıtlanmadan Faz 8'e geçilmez.

**Kanıt:** Windows x64 (13th Gen Intel Core i5-13500H); CMake 4.3.2, Ninja 1.13.2, GCC 16.1.0 (`dev`/`release`), Clang 22.1.8 (`sanitize`), Catch2 v3.8.1. `dev`, `release` ve `sanitize` uyarıların hata sayıldığı ayarlarla temiz derlendi; her üç presetde CTest 142/142 geçti (`phase00..07.check` + 134 birim/senaryo/fuzz testi; 21 yeni 3D unit testi: 5 matematik [`Vec3`, `Mat3`, `Quat`, `Transform3`, `AABB3`/`OrthonormalBasis3`], 2 şekil/destek/AABB, 3 `Broadphase3`, 3 kütle özellikleri, 8 dar faz/manifold/EPA cap). `vectors_phase07_check`: `--list` 10 zorunlu check adını yazdı (çıkış 0); varsayılan tohum `6840227782638526189` ile Release'de 10 passed, 0 failed, 0 skipped (çıkış 0, 19 ms <= 60 sn hedefi; CTest `phase07.check` Release 0.02 sn), `dev` ve `sanitize`'da da 10/10 geçti (skip yok); `--seed 12345` 10/10, geçersiz tohum ve bilinmeyen argüman çıkış 2; Release 500 tohumluk sweep 0 hata (~28.5 sn). Varsayılan tohum sonuçları: `vec3_quat_transform3_roundtrip` maks dönüş/transform/taban hataları `2e-6`/`4e-6`/`0`; `sphere_sphere_analytic_contact` 77 temas/120 çift, maks derinlik hatası 0; `sphere_box_and_capsule_analytic_contacts` 40 rastgele küre–kapsül derinlik hatası 0; `box_box_face_contact_up_to_four_points` 4 noktalı yığın/döndürülmüş yüzler ve 100 rastgele çift simetrisi; `gjk_epa_matches_analytic_oracles` maks küre derinlik hatası `0.000037 m`, maks kutu derinlik hatası `0.000001 m`, min normal nokta çarpımları `0.999940`/`1.000000`; `mass_properties_3d_match_formulas` küre/kutu/kapsül/hull formülleri; `pair_flip_symmetry_randomized_3d` 128/160 örtüşen çiftte ters normal + korunmuş derinlik/nokta, EPA cap 0; `broadphase3d_matches_bruteforce_oracle` 120 proxy'de 66 çift, mutasyon sonrası 39 çift oracle ile aynı; `randomized_convex_pairs_no_nan` 260 çift (154 temas, 106 ayrık) sonlu/tekrarlanabilir; `epa_deep_overlap_respects_iteration_cap` 60 derin çiftte maks GJK `3/32`, EPA `24/160`, cap 0 ve sonlu sıfır olmayan normaller. `clang-format --dry-run --Werror` 101 proje kaynağında 0 ihlal. 2D check exe'leri `phase00..06` 4/6/10/10/10/7/6 passed, 0 failed, 0 skipped ve çıkış 0 verdi; tüm 2D testleri yeşil kaldı. ADR-006 yazıldı; desteklenen/edilmeyen çiftler, tek noktalı genel hull manifold sınırı, EPA iterasyon/cap davranışı ve feature kimlikleri belgelendi. Kapsam dışı 3D dinamik, eklem, 3D sandbox ve 3D CCD eklenmedi; bağımlılık veya public API kapsam dışına taşmadı. Riskler: genel hull çiftlerinde tek noktalı manifold, EPA float sliver/derin iç içe geçme hassasiyeti ve 3D geniş fazın büyük sahnelerde ölçülmesi; Faz 8 yığın kararlılığı için gerekirse çok noktalı hull manifold ayrı ADR ile genişletilecek, 3D performans bütçeleri Faz 8/9'da doğrulanacaktır.

---

### Faz 8 — 3D dinamik, eklemler ve 3D sandbox (M3)

**Durum:** `[x]` · **Büyüklük:** XL · **Check exe:** `vectors_phase08_check` (`examples/phase08_dynamics_3d/`)

**Amaç:** 3D konveks çarpışmayı gerçekçi dinamik, eklemler ve düşük güç bütçeleriyle çalışan bir motora dönüştürmek.

**Kapsam ve teslimler:**

- 3D temas çözücü: sıralı impuls, sıcak başlangıç, iki dik teğet yönlü Coulomb sürtünmesi (piramit yaklaşımı belgelenir), restitution, konum düzeltmesi; ada/uyku ve `WorldStats` 3D'ye taşınır.
- 3D eklemler: `BallSocket`, `Hinge`, `Slider`, `Distance`, `Fixed`; `Hinge` ve `Slider` için limit + motor; `collideConnected` davranışı; sıcak başlangıç.
- 3D sorgular: ışın (ray cast) ve AABB/bölge örtüşmesi.
- 3D sandbox (ADR-007): `phase08_stack`, `phase08_pyramid`, `phase08_ramp`, `phase08_ragdoll`, `phase08_hinge_motor` sahneleri ve debug çizimi.
- `examples/phase08_dynamics_3d/` check exe'si ve README'si.

**`vectors_phase08_check` kapsamı:**

- `free_fall_and_projectile_3d_analytic` — 3D serbest düşüş ve eğik atış analitik çözümle uyumlu.
- `restitution_and_momentum_3d_oblique` — eğik 3D çarpışmada normal doğrultusunda restitution, momentum korunumu.
- `friction_incline_3d` — eğik düzlemde kutu sürtünmesi analitik ivme/durma mesafesiyle uyumlu.
- `stack_10_boxes_3d_stable_15s` — 10 kutu 15 saniye kararlı; penetrasyon/sürüklenme tanımlı tolerans içinde.
- `ball_socket_pendulum_3d` — 3D küresel sarkaç bağlantı uzunluğu ve enerji sürüklenmesi tolerans içinde.
- `hinge_limit_and_motor_3d` — menteşe limiti durdurur; motor hedef açısal hıza yakınsar.
- `slider_limit_and_motor_3d` — kaydırıcı limiti durdurur; motor hedef doğrusal hıza yakınsar.
- `jointed_chain_or_ragdoll_3d_stable` — 3D eklemli zincir/ragdoll uzun simülasyonda kopmaz, NaN yok.
- `distance_and_fixed_joints_3d_stable` — 3D mesafe ve sabit eklemler yük altında tanımlı uzunluk/bağıl dönüşüm toleransını korur.
- `determinism_3d_repeatability` — aynı tohumlu 3D sahne iki kez aynı son hash'i verir.
- `perf_500_bodies_3d` — `[perf]` 500 dinamik cisim, temas yoğun sahne, ortalama <= 8.0 ms/adım (Release zorunlu; Debug'da süre `[SKIP]`).
- `perf_resting_3d_low_power` — `[perf]` 3D uyuyan sahne adımı aktif halin <= %20'si; `solvedContactConstraints == 0`, `awakeBodies == 0` (Debug'da yalnız süre `[SKIP]`).

**Çıkış kriterleri:**

- Tüm check'ler, birim/senaryo testleri, sanitizer ve önceki tüm faz check'leri yeşil.
- Release'de `perf_500_bodies_3d` ve uyku bütçesi karşılanmış; sonuçlar kayıtlı.
- 3D sandbox sahneleri çalışıyor; ADR-007 yazılmış.
- 2D API ve testleri bozulmamıştır; **M3** tamamlanmıştır.

**Riskler:** 3D sürtünme/çözücü eşleşmesi, eklem çerçeveleri ve manifold kalitesinden kaynaklanan yığın kararsızlığı. Erken 3D performans profili, iki teğetli sürtünme ve her eklem için ayrı senaryo zorunludur; 2D'deki çözüm ilkeleri korunur.

**Kanıt:** Windows x64 (13th Gen Intel Core i5-13500H); CMake 4.3.2, Ninja 1.13.2, GCC 16.1.0 (`dev`/`release`), Clang 22.1.8 (`sanitize`), Catch2 v3.8.1. `dev`, `release` ve `sanitize` uyarıların hata sayıldığı ayarlarla temiz derlendi; her üç presetde CTest 157/157 geçti (`phase00..08.check` + 148 birim/senaryo/fuzz testi; 14 yeni 3D dinamik unit testi 4864 assertion). `vectors_phase08_check`: `--list` 12 zorunlu check adını `[perf]` etiketleriyle yazdı (çıkış 0); varsayılan tohum `6840227782638526189` ile Release'de `12 passed, 0 failed, 0 skipped` (çıkış 0; `--seed 12345` de 12/12), `dev` ve `sanitize`'da `10 passed, 0 failed, 2 skipped` (yalnızca `perf_500_bodies_3d` süre ve `perf_resting_3d_low_power` oran eşiği skip; fonksiyonel kısımlar çalıştı, çıkış 0); geçersiz argüman çıkış 2. Release sonuçları: `free_fall_and_projectile_3d_analytic` maks hız hatası `7e-6 m/s`, konum hatası `1.1e-5 m`; `restitution_and_momentum_3d_oblique` yaklaşma `-2.9894 m/s` -> ayrılma `2.3915 m/s` (beklenen `2.3915`), momentum/teğetsel hata `0`; `friction_incline_3d` `mu=0.45`, analitik yavaşlama `1.7251 m/s^2`, `0.5 s` hızı `1.1375` vs `1.1375`, durma mesafesi `1.1428` vs `1.1594 m`; `stack_10_boxes_3d_stable_15s` 10/10 uyudu, maks penetrasyon `0.02407 m`, sürüklenme `0.03770 m`, en düşük merkez `0.4484 m`; `ball_socket_pendulum_3d` maks ankraj hatası `0.000831 m`, normalize enerji sürüklenmesi `0.007499`; `hinge_limit_and_motor_3d` motor hız hatası `0.00000 rad/s`, limit açısı `0.4000 rad`; `slider_limit_and_motor_3d` motor hız hatası ve limit duruşu tolerans içinde; `jointed_chain_or_ragdoll_3d_stable` 7 halkalı zincir 10 s'de kopmadı, NaN yok; `distance_and_fixed_joints_3d_stable` uzunluk ve bağıl dönüşüm toleransları korundu; `determinism_3d_repeatability` iki kopyada aynı hash `0x906d6c951a9f0873` (tohum 12345, 180 adım, 22 cisim, 6 eklem). `perf_500_bodies_3d` Release'de 30 ısınma + 60 ölçüm adımında **6.0147 ms/adım <= 8.0 ms/adım** (501 cisim, 2000 temas/çözülen kısıt); `perf_resting_3d_low_power` 200 dinamik cisim + zemin 121 adımda uyudu, 300 uyuyan adım **0.00022 ms/adım** vs aktif **2.2321 ms/adım** = **%0.01 <= %20**, tüm presetlerde `solvedContactConstraints == 0`, `awakeBodies == 0`, `solverIterations == 0`. 3D iterasyon sabiti `kVelocityIterations3D = 40` (2D `20` değişmedi); 20 iterasyonda 10 kutuluk yığın 15 s'de 0.867 m sürüklenip uyumazken 40 iterasyon 0.0377 m sürüklenmeyle uyur ve 500 cisim bütçesi içinde kalır (`docs/adr/0007-3d-dynamics-joints-and-sandbox.md`). 3D sandbox ayrı `vectors_sandbox_3d` exe'sine ayrıldı; `vectors_sandbox --smoke` (8 2D) ve `vectors_sandbox_3d --smoke` (5 3D: `phase08_stack`, `phase08_pyramid`, `phase08_ramp`, `phase08_ragdoll`, `phase08_hinge_motor`) `dev`/`release`/`sanitize` derlemelerinde toplam 13 sahneyi adım/çizim/sonluluk/OpenGL hatası olmadan çıkış 0 ile geçti; 3D sahnelerde `World3::DrawDebug` kullanıldı, yeni bağımlılık eklenmedi (ADR-004 yığını yeniden kullanıldı). `clang-format --dry-run --Werror` 115 proje kaynağında 0 ihlal. ADR-007 yazıldı (3D solver, iki teğetli piramit sürtünme, 40 iterasyon gerekçesi, eklem blokları/limit/motor, split impulse, sorgular, ada/uyku, 3D sandbox render kararı). 2D API'si, testleri ve `kVelocityIterations = 20` korundu; 3D CCD, 3D fuzz, 3D snapshot, 3D sıfır tahsis kapısı ve 3D benchmark senaryoları eklenmedi (Faz 9). Riskler: kare sürtünme piramidi çapraz yönde `sqrt(2)`'ye kadar sapabilir; genel GJK/EPA çiftleri tek noktalı manifold üretir; eklemlerde ayrı konum çözücüsü yoktur; 3D CCD yoktur. Sıfır tahsis kapısı, 3D CCD/fuzz ve 3D benchmark senaryoları Faz 9'da doğrulanacaktır.

---

### Faz 9 — 3D CCD, sağlamlaştırma ve v1.0 (M4)

**Durum:** `[x]` · **Büyüklük:** L · **Check exe:** `vectors_phase09_check` (`examples/phase09_release_3d/`)

**Amaç:** 3D motoru hızlı cisimler, rastgele sahneler ve düşük güç bütçeleri altında üretim seviyesine getirmek ve `v1.0.0` olarak yayınlamak.

**Kapsam ve teslimler:**

- 3D CCD (ADR-008): `MotionQuality::{Discrete, Continuous}`; sürekli modda hızlı öteleme hareketli konveks cisimler statik/kinematik ve dinamik cisimlere karşı tünellemeden çarpışır; döndürülmüş ince engeller desteklenir. Hızlı dönen ince cisimlerin dönme kaynaklı tünellemesi v1.0'da garanti edilmez ve dokümante edilir.
- 3D fuzz altyapısı ve deterministik replay; uzun süreli yığın/performans regresyonları.
- Hot path tahsis denetimi (3D); `vectors_bench` 3D senaryoları ve `docs/benchmarks.md` güncellemesi.
- Public API dokümanı, README, örnekler, sürüm notları; `v1.0.0` etiketi.
- `examples/phase09_release_3d/` check exe'si ve README'si.

**`vectors_phase09_check` kapsamı:**

- `ccd_3d_bullet_vs_thin_static_wall` — çok hızlı 3D cisim ince statik duvarı geçmez; continuous mod ilk temasta durdurur.
- `ccd_3d_fast_body_vs_dynamic_body` — hızlı cisim dinamik hedefi tünellemeden vurur; momentum/restitution makul.
- `ccd_3d_fast_sphere_vs_rotated_thin_wall` — döndürülmüş ince duvara hızlı çarpma tünellemez (öteleme CCD'si).
- `fuzz_3d_100_random_scenes_no_nan` — 100 rastgele 3D sahne x 120 adım; NaN/sonsuz değer, patlama veya çökme yok.
- `fuzz_3d_determinism_replay` — sabit tohumlu 3D fuzz sahnesi iki kez aynı son hash'i verir.
- `stack_10_boxes_3d_stable_30s` — 10 kutuluk 3D yığın 30 saniye kararlı; toleranslar korunur.
- `steady_state_step_zero_allocations_3d` — ısınmış 3D dünyada ölçülen 300 adımda heap tahsisi 0.
- `perf_500_bodies_3d_final` — `[perf]` 500 dinamik cisim, temas yoğun sahne, ortalama <= 8.0 ms/adım (Release zorunlu; Debug'da süre `[SKIP]`).
- `perf_resting_3d_low_power_final` — `[perf]` uyuyan 3D sahne adımı aktif halin <= %20'si; `solvedContactConstraints == 0`, `awakeBodies == 0` (Debug'da yalnız süre `[SKIP]`).

**Çıkış kriterleri:**

- `dev` ve `release`'de tüm CTest paketi (birim, senaryo, fuzz, `phase00..09` check'leri) yeşil; sanitizer temiz.
- Release'de tüm performans, uyku ve sıfır tahsis bütçeleri karşılanmış; `docs/benchmarks.md` güncel.
- ADR-008 yazılmış; bilinen sınırlamalar (ör. dönme kaynaklı CCD) README/sürüm notlarında açıkça belgelenmiş.
- `v1.0.0` etiketi atılmış; **M4** tamamlanmış ve güncel faz "Tamamlandı (v1.0)" olarak güncellenmiştir.

**Riskler:** 3D CCD uç durumları, fuzz'ın yavaşlaması ve son dakika performans regresyonları. Fuzz sayıları 60 saniyelik check hedefini aşmayacak şekilde ayarlanır; CCD kapsamı ADR-008'de net sınırlarla tanımlanır; performans regresyonu halinde yeni özellik eklenmez, önce bütçe geri kazanılır.

**Kanıt:** Windows x64 (13th Gen Intel Core i5-13500H); CMake 4.3.2, Ninja 1.13.2, GCC 16.1.0 (`dev`/`release`), Clang 22.1.8 (`sanitize`), Catch2 v3.8.1. `dev`, `release` ve `sanitize` uyarıların hata sayıldığı ayarlarla temiz derlendi; her üç presetde CTest **175/175** geçti (`phase00..09.check` + 165 birim/senaryo/fuzz testi; Faz 9'da 17 yeni test: 9 `tests/unit/collision/ccd3d_test.cpp`, 5 3D saha/senaryo testi `tests/scenarios/robustness_scenario_test.cpp`, 3 3D fuzz testi `tests/fuzz/random_scene_fuzz_test.cpp`). `vectors_phase09_check`: `--list` 9 zorunlu check adını iki `[perf]` etiketiyle yazdı (çıkış 0); varsayılan tohum `6840227782638526189` ile Release'de `9 passed, 0 failed, 0 skipped` (çıkış 0; `--seed 12345` da 9/9), `dev` ve `sanitize`'da `7 passed, 0 failed, 2 skipped` (yalnızca iki `[perf]` süre/oran eşiği skip; fonksiyonel kısımlar ve uyku sayaçları doğrulandı, çıkış 0); bilinmeyen argüman çıkış 2; CTest `phase09.check` Release 1.04 sn, `dev` 2.49 sn, `sanitize` 2.31 sn (60 sn hedefi içinde). Release sonuçları: `ccd_3d_bullet_vs_thin_static_wall` ince statik duvarda min x `-0.05995 m` (discrete/continuous farkı `tests/unit/collision/ccd3d_test.cpp` ve senaryo testleriyle kanıtlandı); `ccd_3d_fast_body_vs_dynamic_body` min ayrım `0.29995 m`, momentum hatası `0.000000 kg*m/s`; `ccd_3d_fast_sphere_vs_rotated_thin_wall` maks normal offset `-0.06995 m` vs temas `-0.07000 m`; `fuzz_3d_100_random_scenes_no_nan` 100 sahne × 120 adım sonlu (maks `|konum| 21.427 m`, hız `23.701 m/s`, açısal `27.625 rad/s`); `fuzz_3d_determinism_replay` iki kopyada son hash `0x6ef8c9a8b3330671` aynı; `stack_10_boxes_3d_stable_30s` 10/10 uyudu, maks penetrasyon `0.02407 m`, sürüklenme `0.03770 m`, en düşük merkez `0.4484 m`, hız `0.00000 m/s`; `steady_state_step_zero_allocations_3d` 300 **aktif** adımda `0` heap tahsisi (son adımda 22 temas / 22 çözülen); `perf_500_bodies_3d_final` 60 adımda **6.3173 ms/adım ≤ 8.0 ms/adım** (501 cisim, 2000 temas/çözülen; tekrarlanan koşuda 7.4120 ms/adım); `perf_resting_3d_low_power_final` 121 adımda uyudu, 300 uyuyan adım **0.00022–0.00023 ms/adım** vs aktif **2.3844–2.5579 ms/adım** = **%0.01 ≤ %20**, `solvedContactConstraints == 0`, `awakeBodies == 0`. `vectors_bench` 3D senaryoları: `dense_500_bodies_3d` 6.2843 ms/adım (hash `0x9f3ee0bd59656e13`), `resting_200_bodies_3d` %0.01 (0.00022 vs 2.2804 ms/adım), `ccd_bullets_3d` 0.00625 ms/adım; `--list` 9 senaryo yazdı, bilinmeyen senaryo çıkış 2. 3D CCD: `MotionQuality::{Discrete, Continuous}` (`Body3Def::motionQuality`, `World3::SetMotionQuality`), destek fonksiyonuna dayalı Minkowski CSO üzerinde GJK en yakın nokta + muhafazakâr ilerleme (`src/collision/ccd3d.{hpp,cpp}`, `kCcd3dGjkTolerance = 1.0e-5F`, `kCcd3dOverlapTarget = 0.05 mm`, 64 ilerleme / 40 GJK iterasyonu), küre/kutu/kapsül/hull çiftlerinin tümü, statik/kinematik/dinamik ve döndürülmüş ince hedefler; `World3::Step` içinde hız çözümünden sonra küresel fraksiyon kırpma, sensör/filtre/`collideConnected` dışlaması, `WorldStateHash`'e `motionQuality` dahil; sıfır tahsis; dönme kaynaklı tünelleme v1.0'da kapsam dışı ve dokümante. Sağlamlaştırma: `examples/common/random_scene3d.hpp` sabit tohumlu 3D rastgele sahne üreteci ve `WorldStateHash(World3)`; 10 kutuluk yığın 30 s kararlı. Doküman/sürüm: `docs/adr/0008-3d-continuous-collision.md`, `docs/API_3D.md`, `docs/RELEASE_NOTES_v1.0.0.md`, `examples/phase09_release_3d/README.md`, güncel `docs/benchmarks.md` ve `README.md`; sürüm `1.0.0` (`CMakeLists.txt`, `include/vectors/version.hpp`, `src/version.cpp`, `examples/phase00_bootstrap/README.md` örnek çıktısı). `clang-format --dry-run --Werror` 121 proje kaynağında 0 ihlal. Riskler/sınırlamalar: dönme kaynaklı CCD tünellemesi v1.0'da garanti edilmez; continuous temas olduğunda tüm hareketli cisimler o adımda kırpılmış fraksiyonla ilerler; genel GJK/EPA çiftleri tek noktalı manifold üretebilir; 3D eklemlerde ayrı konum çözücüsü yoktur; statik üçgen mesh/heightfield, yumuşak cisim, çok iş parçacıklı çözücü ve SIMD kapsam dışıdır; gerçek güç/enerji ölçümü (ör. RAPL) alınmamıştır. **Not:** `v1.0.0` git etiketi depoda hiç commit bulunmadığından ve açık kullanıcı talimatı olmadan commit/tag atılmadığından henüz oluşturulmadı; sürüm numarası ve sürüm notları hazırdır.

---

## 8. Risk yönetimi

| Risk | Etki | Önlem |
|---|---|---|
| 3D'ye erken geçiş / kapsam kayması | 2D temel yarım kalır, iki tarafta da kararlılık düşer | Faz kapıları; M2 tamamlanmadan 3D tipi/özelliği yok; check exe'si zorunlu |
| Çözücü kararsızlığı, yığın titremesi | Gerçekçilik ve güven kaybı | Analitik + yığın senaryoları; ADR-003; sıcak başlangıç; adlandırılmış toleranslar |
| Temas manifoldu hataları | Yanlış normal/derinlik, enerji patlaması | Oracle testleri, A/B simetrisi, feature kimlikleri, randomize testler |
| GJK/EPA yakınsama sorunları | 3D çarpışmada kilitlenme veya NaN | ADR-006; analitik hızlı yollar; iterasyon limiti; randomize konveks testleri |
| Determinizm regresyonu | Tekrarlanamayan hatalar | Kararlı sıralama; sırasız kapsayıcı yasağı; sabit tohumlu replay hash testleri |
| Performans için fiziğin bozulması | Bütçe geçer, doğruluk düşer | Aynı toleranslarla tüm testler + önce/sonra ölçümü; bütçe değişikliği kullanıcı onayına bağlı |
| AI sapması / aşırı mühendislik | Tutarsız kod, şişen kapsam | `AGENTS.md`, faz kilidi, tek check exe sözleşmesi, kural değişikliğinde kullanıcı onayı |
| Check exe'lerinin yavaşlaması veya flaky olması | Faz sonu kontrolünün güvenilmezliği | Fonksiyonel testlerde duvar saati yok; süre bütçeleri yalnız Release; tohum çıktıda; 60 sn hedefi |
| Bağımlılık / araç zinciri sorunları | Build'in kurulamaması | Catch2 pinli ve izole; render yalnız sandbox'ta; çevrimdışı durum README'de |
| Dönme kaynaklı CCD tünellemesi | Hızlı dönen ince cisimlerde nadir hata | v1.0'da kapsam dışı olarak belgelenir; öteleme CCD'si test edilir; v1.0 sonrası aday |

## 9. Karar kayıtları (ADR)

| ADR | Konu | Faz | Durum |
|---|---|---|---|
| ADR-001 | Skaler hassasiyet ve tolerans politikası | 1 | Kabul edildi |
| ADR-002 | 2D geniş faz veri yapısı | 2 | Kabul edildi |
| ADR-003 | 2D temas çözücü ve konum düzeltmesi (split impulse) | 3 | Kabul edildi |
| ADR-004 | Sandbox 2D render yığını (OpenGL 3.3 Core + GLFW + GLAD) | 3 | Kabul edildi |
| ADR-005 | 2D sürekli çarpışma algılama yöntemi | 5 | Kabul edildi |
| ADR-006 | 3D konveks çarpışma ve manifold stratejisi | 7 | Kabul edildi |
| ADR-007 | 3D dinamik, eklemler ve 3D sandbox | 8 | Kabul edildi |
| ADR-008 | 3D sürekli çarpışma algılama yöntemi | 9 | Kabul edildi |
| ADR-009 | 2D snapshot formatı, `DebugDraw` callback sınırı ve `tools/` dosya G/Ç katmanı | 6 | Kabul edildi |

Kabul edilen ADR değiştirilmez; yeni bir ADR ile supersede edilir. Şablon `docs/adr/template.md`'dedir.

## 10. v1.0 sonrası adaylar (kapsam dışı)

- Statik üçgen mesh ve heightfield çarpışması.
- Ada bazlı çok iş parçacıklı deterministik çözücü.
- Ölçümle gerekçelendirilmiş SIMD optimizasyonları.
- Gelişmiş uyku sezgileri ve büyük ölçekli sahne yönetimi.
- Yumuşak cisim, kumaş, sıvı ve dinamik konkav şekiller.
- Dönme hareketi içeren tam CCD.

## 11. Değişiklik günlüğü

| Tarih | Değişiklik |
|---|---|
| 2026-12-22 | İlk yol haritası; faz doğrulama exe sözleşmesi ve düşük güç bütçeleri eklendi. |
| 2026-12-22 | Faz 0 kapandı: CMake/Ninja/CTest iskeleti, `vectors` kütüphanesi, Catch2 v3.8.1, ortak check harness'ı, `vectors_phase00_check` ve üç preset (`dev`, `release`, `sanitize`) doğrulandı. |
| 2026-12-22 | Faz 1 kapandı: `Real`/tolerans politikası (ADR-001), `Vec2`, `Rot2`, `Transform2`, `AABB2`, jenerasyonlu `Handle<Tag>` / `HandlePool<Tag>`, `BodyId`/`ShapeId`, 21 yeni unit testi ve `vectors_phase01_check` doğrulandı. |
| 2026-12-22 | Faz 2 kapandı: `Circle`/`Box`/`ConvexPolygon`, doğrulama, dünya AABB, kütle/eylemsizlik, Sweep-and-Prune geniş faz (ADR-002), SAT + kenar kırpma dar faz, 2 noktalı manifold ve feature kimlikleri, 17 yeni unit testi ve 10 check'li `vectors_phase02_check` doğrulandı. |
| 2026-12-23 | Faz 3 kapandı (M1): `Material`/`Body`/`World`, yarı-örtük Euler, sıralı impuls + sıcak başlangıç + Coulomb sürtünmesi + split impulse konum düzeltmesi (ADR-003), `WorldStats`, 16 yeni birim/senaryo testi, 10 check'li `vectors_phase03_check` (`perf_200_bodies_2d` Release 0.428 ms/adım <= 8.0 ms) ve OpenGL 3.3 Core + GLFW 3.4 + GLAD v2.0.8 sandbox (`phase03_stack`, `phase03_ramp`, `phase03_restitution`; ADR-004) doğrulandı; `dev`/`release`/`sanitize` CTest 58/58. |
| 2026-12-23 | Faz 4 kapandı: `Distance`/`Revolute`/`Prismatic`/`Weld` eklemleri (limit, motor, `collideConnected`, sıcak başlangıç), kategori/maske/grup filtreleme, sensörler ve deterministik `Begin`/`End` olayları, ada tabanlı çözüm/uyku/uyandırma, `WorldStats`, ışın ve AABB/bölge sorguları; 34 yeni birim/senaryo testi, 10 zorunlu check'li `vectors_phase04_check` (`perf_sleeping_scene_low_power` Release'de uyuyan 0.000228 ms/adım, aktif 0.193598 ms/adım, oran ~%0.12 <= %20; sıfır çözücü işi), `phase04_pendulum`/`phase04_chain`/`phase04_slider` sandbox sahneleri; `dev`/`release`/`sanitize` CTest 93/93. |
| 2026-12-24 | Faz 5 kapandı: 2D öteleme CCD (swept TOI + global kırpma; ADR-005), `MotionQuality::{Discrete, Continuous}`, temas/kararlılık iyileştirmeleri ve 20 hız iterasyonu (ADR-003 notu), sabit tohumlu fuzz/determinizm altyapısı; 14 yeni birim/senaryo/fuzz testi, 7 zorunlu check'li `vectors_phase05_check` (tüm presetlerde 7/7 geçti), `phase05_bullets` sandbox sahnesi; `dev`/`release`/`sanitize` CTest 108/108. |
| 2026-12-24 | Faz 6 kapandı (M2): `vectors_bench` + `docs/benchmarks.md`, sıfır tahsisli hot path ve geniş/dar faz optimizasyonları, sürümlü snapshot/replay (ADR-009), public `DebugDraw`, `Vectors::tools` dosya G/Ç'si, `docs/API_2D.md`, `phase06_2d_gallery` sandbox sahnesi; 11 yeni test, 6 zorunlu check'li `vectors_phase06_check` (Release'de 1000 cisim 1.4635 ms/adım ≤ 4.0 ve uyuyan oran %0.12 ≤ %20; sıfır tahsis); `dev`/`release`/`sanitize` CTest 120/120. |
| 2026-12-25 | Faz 7 kapandı: `Vec3`/`Mat3`/`Quat`/`Transform3`/`AABB3`/`OrthonormalBasis3`, `Sphere`/`Box3`/`Capsule`/`ConvexHull` şekilleri + destek fonksiyonu + kütle/3x3 eylemsizlik, deterministik `Broadphase3` (SAP), analitik dar faz yolları, GJK+EPA (iterasyon/cap güvenliği), 15 eksenli SAT + yüz kırpma ile 4 noktaya kadar kutu–kutu manifoldu ve kanonik A/B simetrisi (ADR-006); 21 yeni 3D unit testi, 10 zorunlu check'li `vectors_phase07_check` (Release 19 ms, 10/10, 500 tohumluk sweep 0 hata), `dev`/`release`/`sanitize` CTest 142/142 ve tüm 2D check'leri yeşil. |
| 2026-12-29 | Faz 8 kapandı (M3): `World3`/`Body3`, 3D sıralı impuls temas çözücüsü (sıcak başlangıç, iki teğetli Coulomb piramidi, restitution, split impulse, `kVelocityIterations3D = 40`), ada/uyku/`WorldStats`, `BallSocket`/`Hinge`/`Slider`/`Distance`/`Fixed` eklemleri (limit, motor, `collideConnected`, sıcak başlangıç), ışın ve AABB sorguları, `World3::DrawDebug`; 14 yeni 3D unit testi, 12 zorunlu check'li `vectors_phase08_check` (Release 12/12; `perf_500_bodies_3d` 6.0147 ms/adım <= 8.0, `perf_resting_3d_low_power` %0.01 <= %20), `phase08_stack`/`phase08_pyramid`/`phase08_ramp`/`phase08_ragdoll`/`phase08_hinge_motor` sandbox sahneleri + `Renderer3D` (ADR-007), `dev`/`release`/`sanitize` CTest 157/157 ve tüm 2D check'leri yeşil. |
| 2026-12-29 | Faz 9 kapandı (M4, v1.0.0): 3D öteleme CCD'si (`MotionQuality::{Discrete, Continuous}`, `Body3Def::motionQuality`, `World3::SetMotionQuality`; destek fonksiyonu CSO + GJK + muhafazakâr ilerleme; ADR-008), 3D rastgele sahne üreteci ve fuzz/replay, 30 s 10 kutuluk 3D yığın, 3D sıfır tahsis (300 aktif adımda 0), `vectors_bench` 3D senaryoları ve güncel `docs/benchmarks.md`, `docs/API_3D.md`, `docs/RELEASE_NOTES_v1.0.0.md`, `examples/phase09_release_3d/README.md`, sürüm `1.0.0`; 17 yeni test, 9 zorunlu check'li `vectors_phase09_check` (Release 9/9; `perf_500_bodies_3d_final` 6.3173 ms/adım <= 8.0, `perf_resting_3d_low_power_final` %0.01 <= %20), `dev`/`release`/`sanitize` CTest 175/175; `v1.0.0` git etiketi kullanıcı yönlendirmesi bekliyor. |
