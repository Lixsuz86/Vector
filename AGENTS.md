# AGENTS.md — Vectors AI Geliştirme Kuralları

Bu dosya, Vectors deposunda çalışan tüm AI ajanları için bağlayıcıdır. Kullanıcı talimatı bu kurallarla çelişirse çelişkiyi koda başlamadan önce bildir. Dokümanlar Türkçe; kod, API adları, kod yorumları ve commit mesajları İngilizcedir.

## 1. Misyon ve öncelik sırası

Vectors; C++20 ile yazılan, render bağımsız (headless), 2D'de başlayıp 3D'ye evrilen, **gerçekçi ve düşük güç tüketen** bir katı cisim (rigid body) fizik motorudur.

Her teknik kararda öncelik sırası:

1. Fiziksel doğruluk ve gerçekçilik
2. Kararlılık
3. Determinizm
4. Düşük güç / verimlilik
5. Okunabilirlik ve bakımcılık

- **Gerçekçilik:** SI birimleri, doğru kütle ve eylemsizlik, impuls-momentum ilişkisi, Coulomb sürtünmesi, esneklik (restitution) ve kısıt tabanlı eklemler. "Görsel olarak iyi görünmek" tek başına yeterli değildir; her fizik davranışı analitik senaryo veya değişmez (invariant) testiyle kanıtlanır.
- **Az güç:** Aynı doğruluk ve kararlılıkta daha az CPU işi, daha az bellek trafiği ve sıfır gereksiz tahsis. Optimizasyon ölçümle yapılır; doğruluk, kararlılık veya tolerans performans için feda edilmez.
- **2D'den 3D'ye:** 2D, öğrenme ve doğrulama alanıdır; 3D hedefi için birimler, eksenler, modül sınırları ve API sözleşmeleri baştan uyumludur. 2D'de kullanılmayan 3D soyutlaması eklenmez.

## 2. Kaynaklar ve okuma sırası

1. Bu dosya
2. `docs/ROADMAP.md` — güncel faz, kapsam, faz doğrulama exe'si ve çıkış kriterleri
3. İlgili `docs/adr/NNNN-*.md` kararları
4. İlgili kod, testler ve `examples/`

Güncel faz yalnızca `docs/ROADMAP.md` içinde tutulur; burada kopyalanmaz. Görev roadmap'teki bir faz ve kabul kriteriyle eşleşmiyorsa koda başlamadan önce kullanıcıya sorulur. Faz atlanmaz; çıkış kriterleri kanıtlanmadan sonraki faza geçilmez.

## 3. Teknoloji, build ve komutlar

- **Dil:** C++20, derleyici eklentileri kapalı (`CMAKE_CXX_EXTENSIONS OFF`). Hedefler MSVC, Clang ve GCC; öncelik Windows.
- **Build:** CMake >= 3.25, Ninja, CTest. Test çatısı Catch2 v3 (pinli sürüm, `FetchContent`).
- **Çekirdek bağımlılığı:** `vectors` hedefi yalnızca C++ standart kütüphanesini kullanır. Test, örnek ve sandbox bağımlılıkları izole ve pinlidir. Roadmap'te açıkça planlanan bağımlılıklar (Catch2 ve ADR ile seçilen sandbox render kütüphanesi) bu onay kapsamındadır; bunların dışındaki her yeni bağımlılık kullanıcı onayı ister.
- **Presetler:** `dev` (Debug + testler + check exe'leri), `release` (optimize + testler + check exe'leri), `sanitize` (ASan/UBSan; destekleyen araç zincirinde).
- **Çıktı yolu:** Check exe'leri `build/<preset>/bin/` altına yazılır (Windows'ta `.exe` uzantılı).
- **Uyarılar hatadır.** Test, uyarı veya check devre dışı bırakılarak build geçirilmez.

Hedefler:

| Hedef | Rol |
|---|---|
| `vectors` | Headless fizik kütüphanesi; public API `include/vectors/` |
| `vectors_tests` | Catch2 birim, senaryo ve fuzz testleri |
| `vectors_phaseNN_check` | Her fazın kabul/örnek exe'si (`NN = 00..09`) |
| `vectors_example_common` | Check exe'lerinin ortak harness ve yardımcıları |
| `vectors_sandbox` | Görsel demo; yalnızca public API kullanır (Faz 3'ten itibaren) |
| `vectors_bench` | Benchmark hedefleri (Faz 6'dan itibaren) |

Faz 0'dan sonra geçerli komutlar:

```powershell
cmake --preset dev
cmake --build --preset dev
ctest --preset dev --output-on-failure
.\build\dev\bin\vectors_phase03_check.exe
```

```powershell
cmake --preset release
cmake --build --preset release
ctest --preset release --output-on-failure
.\build\release\bin\vectors_phase03_check.exe
```

Belirli bir fazın check exe'si: `ctest --preset dev -L phase03 --output-on-failure`.

## 4. Depo yapısı ve mimari sınırlar

```text
AGENTS.md
README.md
CMakeLists.txt
CMakePresets.json
docs/
  ROADMAP.md
  benchmarks.md              # Faz 6'dan itibaren
  adr/
    NNNN-karar-adi.md
include/vectors/
  math/  core/  collision/  dynamics/  constraints/  world/
src/
  math/  core/  collision/  dynamics/  constraints/  world/
tests/
  unit/  scenarios/  fuzz/  support/
examples/
  common/
  phase00_bootstrap/         # her faz için: main.cpp + README.md
  phase01_math_core/
  ...
  phase09_release_3d/
sandbox/
benchmarks/
```

- **Bağımlılık yönü:** `math → core → collision → dynamics → constraints → world`. `core` tüm modüller tarafından kullanılabilir. Ters yönlü bağımlılık ve döngü yasaktır.
- Render, pencere, platform servisleri ve dosya G/Ç çekirdekte yoktur. Snapshot üretimi bellek içi tamponla sınırlıdır; dosya işlemleri `sandbox/` veya `tools/` katmanındadır.
- `sandbox/`, check exe'leri ve örnekler yalnızca public API'yi kullanır. Birim testleri gerektiğinde iç başlıklara erişebilir; check exe'leri asla erişemez.
- Public başlıklar `include/vectors/<modül>/` altında, iç detaylar `src/` ve `detail/` altında tutulur. Public başlıklar gereksiz iç başlık içermez.
- 3D'ye özel tipler (`Vec3`, `Quat`, `Transform3`, 3D şekiller) Faz 7'den önce eklenmez. 3D eklenirken 2D yeniden yazılmaz; 2D algoritmaları ve testleri korunur. Ortaklaştırma yalnızca somut ihtiyaç ve ADR ile yapılır.
- Modül sınırları ve faz kapsamı dışındaki public API değişiklikleri kullanıcı onayı olmadan yapılamaz. Fazın gerektirdiği public API eklemeleri/değişiklikleri faz kapsamı içinde tasarlanır, İngilizce API yorumlarıyla belgelenir ve ilgili check exe'sinde kullanılır.

## 5. Kodlama kuralları

- **Biçim:** `.clang-format` (LLVM tabanlı, 100 sütun). Biçim tartışması yapılmaz; araç ne derse o uygulanır.
- **İsimlendirme:** Tipler, enum'lar ve konseptler `PascalCase`; fonksiyon ve metotlar `PascalCase`; değişkenler, parametreler ve public aggregate alanları `camelCase`; private veri üyeleri sonunda `_`; sabitler `kPascalCase`; makrolar `VECTORS_UPPER_SNAKE` (mecbur kalmadıkça makro yok).
- **Dosyalar:** `snake_case.hpp` / `snake_case.cpp`; testler `*_test.cpp`; başlık koruması `#pragma once`; `enum class` kullanılır.
- **Yorumlar:** İngilizce ve "neden" odaklı. Public API için İngilizce Doxygen (`///`). Türkçe yalnızca dokümanlarda ve örnek README'lerindedir.
- **Hata yönetimi:** Kurulum/oluşturma API'leri geçersiz girdiyi sessizce kabul etmez; açık hata döndürür. Programcı sözleşmesi ihlalleri debug'da `VECTORS_ASSERT` ile yakalanır. Hot path'te exception, RTTI, `dynamic_cast` ve sanal çağrı yoktur. Hata kodu/`Result` biçimi ilgili modülün public başlığında belgelenir.
- **Sihirli sayı yok:** Toleranslar, eşikler ve varsayılanlar birimini ve gerekçesini taşıyan adlandırılmış sabitlerdir.
- **Ölü kod yok:** Yorumlanmış kod, kullanılmayan yardımcı ve kayıtsız geçici çözüm bırakılmaz. Bilinçli teknik borç `TODO(isim): gerekçe` ve roadmap risk kaydıyla belgelenir.
- **Commit mesajları:** İngilizce, emir kipi, kısa başlık; ne ve neden değişti açıklanır.

## 6. Fizik ve matematik sözleşmeleri

- **Skaler:** Çekirdekte tek skaler türü `using Real = float;` (`include/vectors/math/real.hpp`). Çekirdekte double ile karışık hesap yapılmaz. Test oracle'ları gerekirse double kullanabilir.
- **Birimler:** metre, kilogram, saniye, radyan. Açılar dışarıya radyan verilir; derece dönüşümü yalnızca yardımcı katmandadır.
- **Varsayılan yerçekimi:** 2D `(0, -9.81)` m/s²; 3D `(0, -9.81, 0)` m/s². Değiştirilebilir, ancak varsayılan budur.
- **2D uzay:** XY düzlemi, +Y yukarı, +Z gözlemciye doğru; pozitif açı ve tork saat yönünün tersidir.
- **3D uzay:** Sağ el kuralı, +Y yukarı; pozitif açı pozitif eksenden orijine bakıldığında saat yönünün tersidir.
- **Zaman:** Simülasyon sabit zaman adımıyla ilerler (`World::Step(fixedDt)`); çekirdek duvar saatini okumaz. Accumulator ve render enterpolasyonu yalnızca sandbox katmanındadır. Değişken `dt` çekirdeğe verilmez.
- **Temas sözleşmesi:** Temas normali daima A'dan B'ye bakar; penetrasyon derinliği pozitiftir; temas noktaları dünya uzayındadır. A/B sırası değişince normal ters döner, derinlik aynı kalır. Temas noktaları ve özellik (feature) kimlikleri deterministik sıradadır.
- **Kütle:** Negatif kütle, yoğunluk veya eylemsizlik reddedilir. Statik cisimlerde ters kütle ve ters eylemsizlik sıfırdır; kinematic cisimler hızla sürülür ve kuvvetten etkilenmez.
- **Malzeme:** Restitution `[0, 1]`, sürtünme katsayısı `>= 0`. Varsayılan karışım: restitution için `max(a, b)`, sürtünme için `sqrt(a * b)`. Değişiklik ADR ister.
- **Kuvvetler:** `ApplyForce`/`ApplyTorque` ile biriktirilen kuvvet ve torklar `Step` sonunda temizlenir; kalıcı kuvvet her adımda yeniden uygulanır. Damping varsayılanı sıfırdır ve sürtünmeden ayrı bir mekanizmadır.
- **Çözücü:** Sıralı impuls (sequential impulse), sıcak başlangıç (warm starting), Coulomb sürtünmesi, restitution hız eşiği ve konum düzeltmesi kullanılır. Konum düzeltme yöntemi Faz 3'te ADR-003 ile kesinleşir. Yaklaşımlar (sonlu iterasyon, sürtünme piramidi vb.) dokümante edilir.
- **Uyku:** Uyku eşikleri fiziksel sönümleme değildir; eşik altındaki cisimleri dondurur. Uyanık bir cismin hareketini değiştirmemeli, uyandırma kuralları açık ve testli olmalıdır.
- **Determinizm:** Simülasyon yolunda `std::rand`, tohumlanmamış rastgelelik, duvar saati, iş parçacığı zamanlaması ve sırası garanti edilmeyen `unordered` kapsayıcı kullanılmaz. Temas/çift sıralaması kararlı sıralamayla yapılır. Aynı derleme + aynı girdi bit düzeyinde deterministik hedeflenir; farklı platform/derleyici için toleranslı eşdeğerlik hedeflenir, garanti edilmez.
- **Kayan nokta:** Asla `==` ile karşılaştırma yapılmaz. Her test ve senaryo toleransını adlandırılmış sabit olarak açıkça belirtir.
- **Derleyici aritmetiği:** `-ffast-math`, `/fp:fast` ve IEEE-754 dışı hızlı matematik bayrakları yasaktır; determinizm için IEEE uyumlu kayan nokta korunur.

## 7. Düşük güç ve verimlilik kuralları

"Az güç", ölçülebilir bir kabul kriteridir; slogan değildir. Aşağıdaki bütçeler `docs/ROADMAP.md` ile birlikte bağlayıcıdır:

| Bütçe | Hedef | Doğrulama |
|---|---|---|
| 2D MVP | 200 dinamik cisim, temas yoğun sahne, ortalama **<= 8.0 ms/adım** | `phase03` → `perf_200_bodies_2d` |
| 2D final | 1000 dinamik cisim, temas yoğun sahne, ortalama **<= 4.0 ms/adım** | `phase06` → `perf_1000_bodies_2d` |
| 3D final | 500 dinamik cisim, temas yoğun sahne, ortalama **<= 8.0 ms/adım** | `phase08` → `perf_500_bodies_3d`; `phase09` → `perf_500_bodies_3d_final` |
| Uyku | Uyuyan sahne adımı, aynı sahnenin aktif halinin **<= %20'si**; `WorldStats::solvedContactConstraints == 0` ve `WorldStats::awakeBodies == 0` | `phase04`, `phase06`, `phase08`, `phase09` uyku bütçesi check'leri |
| Tahsis | Isınma sonrası `World::step()` **sıfır heap tahsisi** | `phase06`, `phase09` tahsis check'leri |

- Ölçüm: Release, tek iş parçacığı, ısınma adımları hariç ortalama. Zamanlama bütçeleri Release'de zorunludur; Debug/sanitize'da yalnızca süre eşiği `[SKIP]` olur, fonksiyonel kısımlar yine çalışır.
- Bütçeler kullanıcı onayı ve ADR olmadan gevşetilemez. Donanım, derleyici ve bayraklar `docs/benchmarks.md`'ye kaydedilir. Mümkünse gerçek güç/enerji ölçümü de raporlanır (ör. RAPL); bütçe kapıları ise CPU süresi, tahsis ve `WorldStats` iş sayaçlarıdır.
- **Hot path kuralları (`World::Step` ve alt çağrıları):** heap tahsisi yok; exception, RTTI, `dynamic_cast`, sanal çağrı ve gizli `std::function` kopyası yok; sahiplenen çıplak pointer ve `shared_ptr` yok. Büyük veri `const&` veya `std::span` ile geçirilir; tamponlar kurulumda reserve edilir.
- Geniş faz, dar faza elemeden önce çalışır; uyuyan adalar için çözücü işi yapılmaz. Tüm dünya uyuyorsa adım erken çıkar.
- Veri düzeni (AoS/SoA) moda göre değil, profille seçilir. Erken SIMD, çok iş parçacığı ve özel ayırıcı (allocator) yasaktır.
- Her optimizasyon: (1) önce/sonra ölçümü, (2) tüm fizik testlerinin aynı toleranslarla yeşil kalması, (3) benchmark notu. Fiziksel çıktıyı tolerans dışında değiştiren "optimizasyon" kabul edilmez.
- `WorldStats` en az şu sayaçları sunar: `bodyCount`, `awakeBodies`, `sleepingBodies`, `broadphasePairs`, `narrowphasePairs`, `contactConstraints`, `solvedContactConstraints`, `solverIterations`. İstatistik toplamak tahsis yapmaz.

## 8. Test ve doğrulama

- **Katmanlar:** Catch2 birim testleri, senaryo testleri, sabit tohumlu fuzz testleri, faz doğrulama exe'leri ve görsel sandbox.
- **Fizik kuralı:** Her yeni fizik davranışı en az bir analitik hesap, korunum yasası (momentum/enerji) veya değişmez testiyle gelir. "Güzel görünüyor" kabul kriteri değildir.
- **Deterministik test:** Rastgele sahneler `examples/common` içindeki tohumlanabilir deterministik üreteçle kurulur; tohum çıktıda raporlanır. Testlerde uyku (`sleep`) ile senkronizasyon ve duvar saatiyle ilgili fonksiyonel eşik yoktur.
- **Tolerans:** Adlandırılmış ve gerekçeli. Toleransı gevşetmek veya testi silmek/atlamak kullanıcı onayı ister; sıkılaştırmak serbesttir.
- **Hata düzeltmesi:** Her hata düzeltmesi bir regresyon testiyle gelir.
- **Sanitizer:** Destekleyen araç zincirinde ASan/UBSan temiz olmalıdır; sızıntı, UB veya veri yarışı kabul edilmez.
- **Kanıt:** "Test geçti" demek için komut çalıştırılmış ve çıktısı görülmüş olmalıdır. Sonuçlar faz kapanış kanıtına yazılır.

## 9. Faz doğrulama exe'leri (bağlayıcı sözleşme)

Her fazın, o fazın kapsamını çalıştıran ve örnekleyen bir test exe'si vardır. Kullanıcı faz sonunda bu exe'yi çalıştırarak fazı kontrol eder.

- **Ad ve konum:** `vectors_phaseNN_check` (`NN = 00..09`), kaynak `examples/phaseNN_<slug>/main.cpp`, açıklama `examples/phaseNN_<slug>/README.md`. Ortak harness `examples/common/` altındadır. Faz dizin adları ve exe adları `docs/ROADMAP.md`'deki tabloda sabittir.
- **Bağımlılık:** Yalnızca `vectors` public API'si ve `vectors_example_common` kullanılır. İç başlıklara erişim yasaktır. Catch2'ye bağlı olmak zorunda değildir; kendi harness'ıyla çalışır.
- **Build:** `dev` ve `release` presetlerinde varsayılan olarak derlenir. CTest test adı `phaseNN.check`, etiketi `phaseNN`'dir.
- **Çalıştırma:** Argümansız çalıştırma tüm zorunlu check'leri ve örnek senaryoyu çalıştırır. `--list` check adlarını ve varsa `perf` etiketini yazar. `--seed <n>` desteklenir; başka bayraklar varsa README'de belgelenir.
- **Çıktı biçimi:** Her check için `[RUN ] ad`, ardından `[PASS] ad`, `[FAIL] ad — neden` veya `[SKIP] ad — neden`; sonda `Summary: X passed, Y failed, Z skipped`. İnsan okunur ek bilgi serbesttir.
- **Çıkış kodu:** `0` = hiç `FAIL` yok; `1` = en az bir `FAIL`; `2` = geçersiz komut satırı.
- **Skip kuralı:** Yalnızca Release'e özel zamanlama bütçesi, Debug/sanitize derlemesinde `[SKIP]` olabilir. Check hem fonksiyonel hem süre kontrolü içeriyorsa Debug'da fonksiyonel kısım çalışır, yalnızca süre eşiği skip edilir. Başka her skip kullanıcı onayı ister.
- **Zaman hedefi:** Varsayılan çalıştırma Release'de hedef olarak <= 60 saniyedir; fuzz sayıları bu hedefe göre ayarlanır.
- **Kapsam:** Roadmap'te listelenen check adları bağlayıcıdır. Check eklenebilir; silmek, yeniden adlandırmak veya zayıflatmak kullanıcı onayı ister.
- **Tek başına yeterli değildir:** Check exe'sinin geçmesi fazı tamamlamaz. Faz; birim/senaryo/fuzz testleri, sanitizer, varsa benchmark ve doküman kriterleriyle birlikte kapanır.
- **Görsel demo:** Sandbox sahneleri kullanıcının gözle incelemesi içindir; check exe'sinin yerini tutmaz. Her check README'si ilgili sandbox sahnesini (varsa) belirtir.

## 10. AI çalışma protokolü

1. **Oku:** Bu dosyayı, `docs/ROADMAP.md`'deki güncel fazı ve ilgili ADR'leri oku.
2. **Eşle:** Görevin hangi faza ve hangi çıkış kriterine ait olduğunu yaz. Faz dışıysa veya belirsizse kullanıcıya sor.
3. **Planla:** Dokunulacak dosyaları, eklenecek/değişecek check adlarını ve test planını kısaca açıkla. Faz kapsamı dışında public API değişikliği, yeni bağımlılık, ADR veya bütçe değişikliği gerekiyorsa uygulamadan önce onay al.
4. **Uygula:** En küçük değişikliği yap; mümkünse önce başarısız testi yaz. Aynı anda birden fazla fazın işini karıştırma. İlgili check exe'sini ve README'sini güncelle.
5. **Doğrula:** `dev` build ve ilgili testleri, `--list` ve argümansız check exe'sini çalıştır. Faz kapanışında `release` build, performans bütçeleri, sanitizer ve tüm CTest paketini çalıştır.
6. **Kaydet:** Yeni mimari kararı ADR olarak yaz. `docs/ROADMAP.md`'de durumu ve kanıtı güncelle. Faz kapanışında güncel fazı ilerlet.
7. **Raporla:** Değişen dosyalar, çalıştırılan komutlar, pass/fail/skip sayıları, performans sonuçları, açık riskler ve ertelenen işler.

Durum işaretleri: `[ ]` başlanmadı, `[~]` devam ediyor, `[x]` çıkış kriterleri kanıtlandı, `[!]` engellendi (engel ve gereken karar yazılır).

## 11. Yasaklar

- Roadmap dışına çıkmak, gelecekteki fazın özelliğini "hazırlık" adına eklemek.
- Test, check veya uyarıyı devre dışı bırakmak; toleransı gerekçesiz gevşetmek; flaky testi gizlemek.
- Kullanıcı onayı olmadan faz kapsamı dışında bağımlılık veya public API değiştirmek; ADR, performans bütçesi ya da faz kapsamını değiştirmek.
- Bu dosyayı (`AGENTS.md`) kendi başına değiştirmek. Kural değişikliği önerilir; onayı kullanıcı verir.
- Çekirdekte render/pencere/platform bağımlılığı, `std::rand`, duvar saati, sırasız kapsayıcı veya hot path'te tahsis/exception/RTTI kullanmak.
- Çalıştırılmamış komut için "geçti" demek; kanıtsız `[x]` işaretlemek.
- Performans için fiziksel doğruluğu, kararlılığı veya test kapsamını feda etmek.
- Bilinen bir hatayı sessizce yok saymak veya "şimdilik çalışıyor" hack'ini kayıtsız bırakmak.

## 12. Bitti Tanımı (DoD)

Bir görev veya faz ancak aşağıdakilerin tümü sağlandığında biter:

- [ ] Kod C++20 kurallarına uygun, uyarısız derleniyor; `dev` ve `release` build başarılı.
- [ ] İlgili birim, senaryo ve fuzz testleri yeşil; yeni fizik davranışı analitik/değişmez testiyle kanıtlanmış.
- [ ] Fazın `vectors_phaseNN_check` exe'si `--list` ve argümansız çalıştırmada geçiyor; kanıtlanan kapsam README'de anlatılmış.
- [ ] Faz kapanışında tüm CTest paketi (`phase00..NN` dahil) yeşil.
- [ ] Desteklenen araç zincirinde sanitizer temiz.
- [ ] Hot path'te tahsis yok; ilgili performans ve uyku bütçeleri Release'de karşılanmış ve sayılar kaydedilmiş.
- [ ] Public API/doküman/ADR güncel; `docs/ROADMAP.md` durumu ve kanıtı işlenmiş.
- [ ] Bilinen riskler, ertelenen işler ve açık ADR'ler raporlanmış.

## 13. Doküman bakımı

- **`AGENTS.md`:** Kural değişiklikleri yalnızca kullanıcı onayıyla yapılır. AI, gerekçeli bir değişiklik önerisi sunabilir.
- **`docs/ROADMAP.md`:** Durum ve kanıt alanlarını AI güncelleyebilir. Faz sırası, kapsamı, çıkış kriterleri, check listesi veya bütçe değişiklikleri kullanıcı onayı ister.
- **ADR'ler:** `docs/adr/NNNN-karar-adi.md` biçiminde, İngilizce veya Türkçe (tercihen İngilizce başlık + Türkçe gerekçe) yazılır. Kabul edilmiş ADR değiştirilmez; yeni ADR ile "Superseded by ADR-XXXX" olarak işaretlenir.
- **`docs/benchmarks.md`:** Donanım, derleyici, preset, bayraklar ve önce/sonra sonuçları kaydedilir. Bütçe kararları buradaki ölçümlere dayanır.
- **Çelişki:** `AGENTS.md` ile roadmap çelişirse `AGENTS.md`'deki ilke ve bütçeler esas alınır; çelişki kullanıcıya bildirilip roadmap düzeltilir.
