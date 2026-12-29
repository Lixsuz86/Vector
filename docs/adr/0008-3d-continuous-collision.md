# ADR-008: 3D sürekli çarpışma algılama (CCD) ve v1.0 sağlamlaştırması

- **Durum:** Kabul edildi
- **Tarih:** 2026-12-29
- **Faz:** Faz 9
- **İlgili dosyalar:** `include/vectors/dynamics/body_type.hpp`, `include/vectors/dynamics/body3.hpp`, `include/vectors/world/world3.hpp`, `src/collision/ccd3d.hpp`, `src/collision/ccd3d.cpp`, `src/world/world3.cpp`, `tests/unit/collision/ccd3d_test.cpp`, `tests/scenarios/robustness_scenario_test.cpp`, `tests/fuzz/random_scene_fuzz_test.cpp`, `examples/common/random_scene3d.hpp`, `examples/phase09_release_3d/main.cpp`

## Bağlam

`World3::Step` dönüşümleri adım sonunda `v * dt` kadar ilerletir ve çarpışmaları yalnızca adım başındaki dönüşümlerden dar faz ile bulur. İnce bir engelin kalınlığı bir adımdaki yer değiştirmeden küçükse hızlı bir 3D cisim engelin AABB'siyle hiç kesişmeden diğer tarafa geçer; iki hızlı cisim de adım içinde birbirini tüneller. Faz 5'te 2D için `MotionQuality::{Discrete, Continuous}` ve öteleme CCD'si (ADR-005) tanıtılmıştı; 3D için bu mekanizma Faz 9'a kadar yoktu.

Kısıtlar: sabit zaman adımı (`World3::Step(fixedDt)`), deterministik çift/sıra, hot path'te sıfır heap tahsisi, düşük güç için uyuyan/ayrık dünyalarda ek iş yapmama, döndürülmüş ince engeller dahil tüm 3D konveks şekil türleriyle çalışma ve dönme kaynaklı tünellemenin v1.0'da kapsam dışı olması.

## Karar

### 1. Kamusal API ve seçim

- `MotionQuality` (`Discrete`, `Continuous`) 2D ile ortak enum olarak kullanılır; `Body3Def::motionQuality` ve `Body3::motionQuality` varsayılanı `Discrete`'tir.
- `World3::SetMotionQuality(BodyId, MotionQuality)` seçimi değiştirir ve dinamik gövdeyi uyandırır; geçersiz/eski handle `false` döndürür.
- `WorldStateHash(World3)` gövde durumunun parçası olarak `motionQuality` alanını da hash'ler.
- `Discrete` mevcut davranışı korur (tünelleme mümkündür). `Continuous`, hareketli gövdenin öteleme yer değiştirmesi için süpürülmüş TOI hesabı yapar; dönme entegrasyonu ayrıca yapılır ve dönme kaynaklı tünelleme kapsam dışıdır.

### 2. Genel konveks swept TOI çekirdeği

`src/collision/ccd3d.{hpp,cpp}` içindeki `detail::SweepShapes3D` herhangi iki geçerli 3D konveks şekil (küre, kutu, kapsül, konveks hull) için sabit dönüşler altında öteleme yer değiştirmesi üzerinde ilk temas fraksiyonunu `[0, 1]` aralığında döndürür. Yöntem şekle özel analitik formül yerine destek fonksiyonlarına dayanır:

- **Minkowski CSO:** `C = B - A` konfigürasyon-uzayı engeli, `SupportPoint` ile hesaplanan destek noktalarıyla (`pointB - pointA`) temsil edilir. Göreli yer değiştirme `relative = displacementA - displacementB` olduğundan tek bir ışın sorgusu `query = relative * t` yeterlidir.
- **GJK mesafe sorgusu:** `GjkClosestPoint`, `query` noktasının `C`'ye en yakın noktasını ve içeride/tolerans içinde olup olmadığını döndürür. Simpleks 1–4 nokta arasında indirgenir; tolerans `kCcd3dGjkTolerance = 1.0e-5F` (10 µm), iterasyon sınırı `kCcd3dMaxGjkIterations = 40`'tır.
- **Muhafazakâr ilerleme (conservative advancement):** Ayrık durumda `normal = normalize(query - closest)` ve kapanma hızı `closing = -dot(relative, normal)` hesaplanır. `C` tamamen `closest`'tan geçen ve `normal` normalli destek düzleminin arkasında kaldığından, ışın bu düzlemi kesmeden önce temas edemez; ilerleme adımı `distance / closing` güvenli bir alt sınırdır. İterasyon sınırı `kCcd3dMaxAdvanceIterations = 64`'tür; sınıra ulaşılırsa son muhafazakâr fraksiyon döndürülür ve tünelleme yine engellenir.
- **Temas hedefi:** Temas anında `kCcd3dOverlapTarget = 0.5F * kContactTolerance = 5.0e-5 m` kadar örtüşme hedeflenir. Böylece kayan nokta yuvarlamasında bile ertesi adımda geniş faz AABB'leri kesişir ve dar faz teması görür.
- **Eleme:** İlk AABB'ler süpürülmüş AABB'lerle kesişmiyorsa erken `hit = false` döner. Başlangıçta AABB'leri kesişen ve dar fazın temaslı saydığı çiftler süpürmeye alınmaz; onları normal temas çözümü ele alır. Göreli yer değiştirme `(1e-6 m)^2` altındaysa süpürme yapılmaz.

### 3. Dünya adımına entegrasyon

`World3::Impl::ComputeCcdFraction(fixedDt)` çözücü hızları uygulandıktan sonra, dönüşüm entegrasyonundan önce en erken temas fraksiyonunu arar:

- Kaynak: hareketli (`awake` dinamik veya kinematic) ve `Continuous` seçili gövde; hedef: etkin, sensör olmayan, `ShouldCollide` filtresini geçen ve `collideConnected == false` eklemle engellenmemiş tüm gövde türleri (statik, kinematic, dinamik, uyuyan dinamik).
- `Discrete` gövde hedef olarak kullanılabilir; onun bu adımdaki yer değiştirmesi de göreli harekete katılır. Uyuyan dinamik hedef sabit kabul edilir. Hiç hareketli continuous gövde yoksa erken `1.0` döner; tamamen uyuyan dünya adım başında zaten erken çıkar.
- İki continuous gövde çifti yalnızca bir kez süpürülür (`bodyBContinuous && j < i` atlanır); maliyet `O(continuous_sources * bodies)`'dır ve sıra gövde slot indekslerine göre deterministiktir.
- Herhangi bir continuous temas öngörülürse, **tüm hareketli cisimler** (uyanık dinamik + kinematic) bu adımda yalnızca `fixedDt * ccdFraction` kadar entegre edilir; dönüş de aynı fraksiyonla ilerler. Böylece çiftin iki üyesi de temasa ulaşır; gerçek impuls/restitution/sürtünme bir sonraki adımın normal dar faz + çözücü turunda uygulanır.
- `ComputeCcdFraction` ve `SweepShapes3D` heap tahsisi yapmaz; sahnede continuous gövde yoksa ek maliyet yalnızca tek bir doğrusal taramadır.

### 4. v1.0 sağlamlaştırması

- `examples/common/random_scene3d.hpp` sabit tohumlu `DeterministicRng` (SplitMix64) ile sınırlı rastgele 3D sahneler (statik zemin + dört duvar, dinamik/kinematic küre, kutu, kapsül, konveks hull, isteğe bağlı sensör) üretir; `examples/common/state_hash.hpp` 3D dünya durumunu 64-bit FNV-1a ile hash'ler.
- 3D uzun süreli yığın kararlılığı, sıfır tahsis denetimi, fuzz ve final bütçe kapıları `vectors_phase09_check`, CTest senaryo/fuzz/unit testleriyle doğrulanır.
- `vectors_bench` 3D yoğun, uyuyan ve CCD senaryolarıyla genişletilir; sonuçlar `docs/benchmarks.md`'ye kaydedilir.

## Değerlendirilen alternatifler

- **Şekil çiftine özel analitik süpürme:** Küre–kutu gibi yaygın çiftlerde daha hızlı olabilirdi; ancak döndürülmüş ince engeller ve konveks hull'lar dahil dört şekil türünün tüm kombinasyonları için büyük miktarda kod ve bakım yükü getirirdi. Destek fonksiyonuna dayalı tek genel çekirdek tüm çiftleri kapsar; seçilen yol budur.
- **Sürekli GJK (conservative advancement yerine) / dar faz mühürleme:** Ayrı bir sürekli dar faz hattı gerektirir; mevcut GJK mesafe sorgusunu yeniden kullanmak daha küçük ve deterministiktir.
- **TOI anında aynı adımda impuls uygulama:** Çözücü sırası, sıcak başlangıç önbelleği ve split impulse ile etkileşimi karmaşıklaştırır. Hareketi TOI'ye kırpıp impulsu ertesi adımın mevcut çözücüsüne bırakmak ADR-005 ile tutarlı ve basittir.
- **Tam dönmeli CCD (sürekli açısal süpürme):** v1.0 kapsamı dışıdır; roadmap ve ADR-005 ile tutarlı olarak dönme kaynaklı tünelleme dokümante edilmiş sınır olarak bırakılmıştır.

## Sonuçlar

### Olumlu

- Hızlı öteleme hareketli 3D cisimler ince statik/kinematik/dinamik hedefleri ve döndürülmüş ince duvarları tünellemeden yakalanır; discrete/continuous farkı test ve check'lerle kanıtlanır.
- Mevcut 3D temas çözücüsü ve eklemler değişmeden kullanılır; determinizm ve sıfır tahsis korunur.
- `Discrete` varsayılanı sayesinde mevcut sahnelerin maliyeti artmaz; uyuyan dünya adımı erken döner.
- 10 kutuluk 3D yığın 30 saniye kararlı uyur; 500 cisim ve uyuyan sahne bütçeleri Release'de korunur.

### Olumsuz / riskler

- **Global hareket kırpma:** Bir continuous temas olduğunda ilgisiz hareketli cisimler de o adımda daha az ilerler (kısa süreli zaman genişlemesi). Bir sonraki adımda normal hızlarıyla devam ederler; basitlik ve çift tutarlılığı için bilinçli tercihtir.
- **Dönme kaynaklı tünelleme:** Çok hızlı dönen ince cisimlerin uç noktaları hâlâ tünelleyebilir; v1.0'da garanti edilmez ve README/sürüm notlarında belgelenmiştir.
- **Maliyet:** `ComputeCcdFraction` her hareketli continuous gövde için tüm etkin gövdeleri süpürür (`O(M * N)`); süpürülmüş AABB ön elemesi bu maliyeti pratikte belirgin biçimde azaltır. Yalnızca continuous gövde içeren sahneler etkilenir.
- **GJK toleransı:** Muhafazakâr ilerleme sırasında çok küçük tolerans (1e-6) sıyıran döndürülmüş ince duvarlarda yanlış ayrık sonuç üretebildiği için `kCcd3dGjkTolerance = 1.0e-5F` (10 µm) seçilmiştir. Bu, temas anını en fazla birkaç mikrometre erken/geç raporlayabilir; temas hedefi `kCcd3dOverlapTarget` ile dengelenir.
- **Toleranslı temas:** Ince duvar temalarında `kContactTolerance` kadar boşlukta temas üretilebilir; adlandırılmış sabittir ve 2D ile tutarlıdır.

### Gerçekçilik ve düşük güç etkisi

- Gerçek çarpışma yanıtı (momentum korunumu, restitution eşiği, Coulomb sürtünmesi) değişmeden kalır; CCD yalnızca doğru temas anını yakalar.
- `Discrete` varsayılanı ve uyuyan dünya erken çıkışı sayesinde tipik sahnelerin maliyeti artmaz; hot path'te yeni tahsis yoktur.

## Kanıt

- `tests/unit/collision/ccd3d_test.cpp`: `MotionQuality` varsayılanı/setter/uyandırma/geçersiz handle, küre/kutu/kapsül/hull süpürmeleri, döndürülmüş ince duvarlar, hareketli kinematic hedef, iki hızlı continuous cisim, sensör/filtre/eklem dışlaması, discrete baseline tünelleme.
- `tests/scenarios/robustness_scenario_test.cpp`: farklı hız rejimlerinde ince duvar, discrete/continuous farkı, dinamik hedef momentumu, dört farklı döndürülmüş ince duvar, 10 kutuluk 3D yığının 30 saniyelik kararlılığı.
- `tests/fuzz/random_scene_fuzz_test.cpp`: sabit tohumlu 3D sahnelerde replay hash eşitliği, sonlu/sınırlı durum ve döndürülmüş ince duvara karşı 30 denemelik continuous küre fuzz'ı.
- `examples/phase09_release_3d/main.cpp`: zorunlu 9 check (`ccd_3d_bullet_vs_thin_static_wall`, `ccd_3d_fast_body_vs_dynamic_body`, `ccd_3d_fast_sphere_vs_rotated_thin_wall`, `fuzz_3d_100_random_scenes_no_nan`, `fuzz_3d_determinism_replay`, `stack_10_boxes_3d_stable_30s`, `steady_state_step_zero_allocations_3d`, `perf_500_bodies_3d_final`, `perf_resting_3d_low_power_final`).
- Çalıştırma/ölçüm sonuçları `docs/ROADMAP.md` Faz 9 kanıt alanında ve `docs/benchmarks.md`'de raporlanır.
