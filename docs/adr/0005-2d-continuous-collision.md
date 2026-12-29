# ADR-005: 2D sürekli çarpışma algılama (CCD) ve sağlamlaştırma

- **Durum:** Kabul edildi
- **Tarih:** 2026-12-23
- **Faz:** Faz 5
- **İlgili dosyalar:** `include/vectors/dynamics/body.hpp`, `include/vectors/world/world.hpp`, `include/vectors/collision/narrowphase.hpp`, `src/collision/ccd.hpp`, `src/collision/ccd.cpp`, `src/collision/narrowphase.cpp`, `src/world/world.cpp`, `tests/unit/collision/ccd_test.cpp`, `tests/scenarios/robustness_scenario_test.cpp`, `tests/fuzz/random_scene_fuzz_test.cpp`, `examples/phase05_robustness_2d/main.cpp`

> Bu ADR, ADR-003'teki `kVelocityIterations = 10` değerini 20'ye yükseltir; ADR-003'ün diğer tüm kararları geçerlidir.

## Bağlam

Faz 3'teki yarı-örtük Euler entegrasyonu dönüşümleri adım sonunda `v * dt` kadar ilerletir ve çarpışmaları yalnızca adım başındaki dönüşümlerden dar faz ile bulur. İnce bir duvarın kalınlığı bir adımdaki yer değiştirmeden küçükse hızlı bir cisim duvarın AABB'si ile hiç kesişmeden diğer tarafa geçer; iki hızlı cisim de birbirlerini adım içinde tüneller. Faz 5, `MotionQuality::{Discrete, Continuous}` seçimiyle bu tünellemeyi önlemek, 20 kutuluk yığını uzun simülasyonda kararlı tutmak ve rastgele sahnelerde determinizmi kanıtlamak zorundadır.

Kısıtlar: sabit zaman adımı (`World::Step(fixedDt)`), deterministik çift/sıra, hot path'te sıfır heap tahsisi, düşük güç için uyuyan/ayrık dünyalarda ek iş yapmama ve dönme kaynaklı tünellemenin v1.0'da kapsam dışı olması.

## Karar

### 1. Kamusal API ve seçim

- `enum class MotionQuality : std::uint8_t { Discrete, Continuous };` eklenir; `BodyDef::motionQuality` varsayılanı `Discrete`'tir.
- `Body::motionQuality` canlı gövdenin seçimini taşır; `World::SetMotionQuality(BodyId, MotionQuality)` seçimi değiştirir ve dinamik gövdeyi uyandırır. Geçersiz/eski handle `false` döndürür.
- `Discrete` mevcut davranışı korur (tünelleme mümkündür). `Continuous`, hareketli gövdenin öteleme yer değiştirmesi için süpürülmüş TOI hesabı yapar; dönme entegrasyonu ayrıca yapılır ve dönme kaynaklı tünelleme kapsam dışıdır.

### 2. Swept TOI çekirdeği

`src/collision/ccd.{hpp,cpp}` içindeki `detail::SweepShapes` iki şeklin göreli öteleme yer değiştirmesi üzerinde ilk temas fraksiyonunu `[0, 1]` aralığında döndürür:

- **Daire–daire:** göreli harekette ikinci derece denklemin en erken kökü analitik olarak bulunur.
- **Daire–çokgen (kutu/konveks çokgen):** çokgen kenarları dışa doğru genişletilerek merkez noktası süpürülür; kenar-kesit ve köşe-daire isabetleri ele alınır.
- **Çokgen–çokgen:** ayrıştırma eksenleri (kenar normalleri) üzerinde süpürülmüş SAT aralıkları kesişir; en erken giriş fraksiyonu döndürülür.

Süpürme mesafesi, hedef temas toleransının yarısı kadar bir örtüşme (`kCcdOverlapTarget = 0.5F * kContactTolerance = 5.0e-5 m`) hedefler. Böylece kayserili yuvarlamada bile ertesi adımda geniş faz AABB'leri kesişir ve dar faz teması görür. `narrowphase`'te daire–daire ve daire–çokgen için temas eşiği `+ kContactTolerance` olarak genişletilmiş, boşluktaki sınır temaslarında penetrasyon sıfıra kırpılmıştır; kutu/çokgen SAT zaten bu toleransı kullanır. Zaten AABB'leri kesişen ve dar fazın temaslı saydığı çiftler süpürmeye alınmaz; onları normal temas çözümü ele alır. Sensörler ve zaten çözülmüş çiftler hariç tutulur.

### 3. Dünya adımına entegrasyon

`World::Impl::ComputeCcdFraction(fixedDt)` adım sonunda, çözücü hızları uygulandıktan sonra en erken temasa sahip fraksiyonu arar:

- Kaynak: hareketli (`awake` dinamik veya kinematic) ve `Continuous` seçili gövde; hedef: etkin, sensör olmayan, filtreyi (`ShouldCollide`) geçen ve `collideConnected == false` eklemle engellenmemiş tüm gövde türleri (statik, kinematic, dinamik, uyuyan dinamik).
- `Discrete` gövde hedef olarak kullanılabilir; onun bu adımdaki yer değiştirmesi de göreli harekete katılır. Uyuyan dinamik hedef sabit kabul edilir. Hiç hareketli continuous gövde yoksa erken `1.0` döner; tamamen uyuyan dünya zaten adım başında erken çıkar.
- Herhangi bir continuous temas öngörülürse, **tüm hareketli cisimler** (uyanık dinamik + kinematic) bu adımda yalnızca `dt * earliestFraction` kadar entegre edilir; dönüş de aynı fraksiyonla ilerler. Böylece etkilenen çiftin iki üyesi de temasa ulaşır; gerçek impuls/restitution/sürtünme bir sonraki adımın normal dar faz + çözücü turunda uygulanır. Bu "global hareket kırpma", continuous olmayan hareketli hedefin tam adım ilerleyip çifti kaçırmasını engeller.
- Çözüm sırası gövde slotu indekslerine göre sabittir; kapsayıcı sırasız değildir. `ComputeCcdFraction` ve `SweepShapes` heap tahsisi yapmaz.

### 4. Yığın sağlamlaştırması

Faz 5 kabul kriteri olan 20 kutuluk yığını kararlı tutmak için `include/vectors/world/world.hpp` içindeki `kVelocityIterations` 10'dan 20'ye yükseltilir. Sıralı impuls + sıcak başlangıç + split impulse formülasyonu ve diğer ADR-003 sabitleri değişmez. Bu, ADR-003'te bilinçli risk olarak not edilen "yüksek yığınlarda sabit 10 iterasyonla yakınsama zayıflaması" riskini hedefe uygun biçimde kapatır; maliyet yalnızca aktif temas/eklem çözülen adımlarda artar.

### 5. Determinizm ve test altyapısı

- `examples/common/random_scene.hpp` sabit tohumlu `DeterministicRng` (SplitMix64) ile sınırlı rastgele 2D sahneler üretir; `examples/common/state_hash.hpp` gözlemlenebilir dünya durumunun 64-bit FNV-1a hash'ini alır (pointer/padding bağımlılığı yoktur).
- `tests/fuzz/random_scene_fuzz_test.cpp` sabit tohumlu hızlı fuzz testleri, `examples/phase05_robustness_2d/main.cpp` ise 200 sahne × 120 adım NaN/patlama kontrolü ve replay hash karşılaştırması çalıştırır. Tohumlar çıktıda raporlanır.

## Değerlendirilen alternatifler

- **Yalnızca daha küçük sabit `dt` / alt adımlama:** İnce duvarlarda hâlâ tünelleme mümkündür; `fixedDt` sözleşmesini değiştirir ve maliyeti tüm sahneye yayar. Reddedildi.
- **Spekülatif temaslar:** Süpürme yerine genişletilmiş temas sınırlarıyla hız projeksiyonu yapılabilir; ancak kanonik temas manifoldu/çözücü sözleşmesini değiştirir ve dönme/kenar durumlarında karmaşık kısıtlar gerektirir. Bu fazda seçilmedi.
- **TOI anında aynı adımda impuls uygulama:** Daha "tek adımda tam yanıt" görünür; fakat çözücü sırası, sıcak başlangıç önbelleği ve split impulse ile etkileşimi büyük ölçüde karmaşıklaştırır. Hareketi TOI'ye kırpıp impulsu ertesi adımın mevcut çözücüsüne bırakmak deterministik ve daha basittir; seçilen yol budur.
- **Tam dönmeli CCD (sürekli açısal süpürme):** v1.0 kapsamı dışıdır ve ADR-003/roadmap ile tutarlı olarak dönme kaynaklı tünelleme dokümante edilmiş sınır olarak bırakılmıştır.

## Sonuçlar

### Olumlu

- Öteleme hareketinde hızlı daire/kutu cisimler ince statik ve kinematic duvarları ve birbirlerini tünellemeden yakalanır; discrete/continuous farkı check ve testlerle kanıtlanır.
- Mevcut fizik çözücüsü (restitution, sürtünme, sıcak başlangıç, split impulse) temas yanıtını değiştirmeden kullanılmaya devam eder.
- Discrete sahnelerde CCD maliyeti sıfırdır; uyuyan dünyada erken çıkış korunur. Determinizm korunur; hot path'e tahsis eklenmez.
- 20 kutuluk yığın 10 saniye kararlı kalır; hız, penetrasyon ve sürüklenme adlandırılmış toleranslardadır.

### Olumsuz / riskler

- **Global hareket kırpma:** Bir continuous temas olduğunda ilgisiz hareketli cisimler de o adımda daha az ilerler (kısa süreli zaman genişlemesi). Bir sonraki adımda normal hızlarıyla devam ederler; basitlik ve çift tutarlılığı için bilinçli tercihtir.
- **Dönme kaynaklı tünelleme:** Çok hızlı dönen ince cisimlerin uç noktaları hâlâ tünelleyebilir; v1.0'da garanti edilmez ve README/roadmap'te belgelenmiştir.
- **Maliyet:** `ComputeCcdFraction` şu anda her hareketli continuous gövde için tüm etkin gövdeleri tarar (`O(M * N)` süpürme testi). Phase 5'te performans bütçesi yoktur; asıl performans etkisi/optimizasyon (ör. süpürülmüş AABB ön elemesi) Faz 6'da ölçülüp değerlendirilecektir. Bu not, "CCD performans etkisi not edilmiştir (asıl ölçüm Faz 6'da)" kriterini karşılar.
- **Toleranslı temas:** `kContactTolerance` kadar boşlukta temas üretilmesi, çok küçük ölçekli sahnelerde temas eşiğinin görünür olmasına yol açabilir; `kShapeLengthTolerance` ile tutarlıdır ve adlandırılmış sabittir.

### Gerçekçilik ve düşük güç etkisi

- Gerçek çarpışma yanıtı (momentum korunumu, restitution eşiği, Coulomb sürtünmesi) değişmeden kalır; CCD yalnızca doğru temas anını yakalar.
- `Discrete` varsayılanı sayesinde mevcut sahnelerin maliyeti artmaz; CCD yalnızca açıkça istenen gövde ve hedeflerde çalışır. Uyuyan dünya adımı erken döner, hot path'te yeni tahsis yoktur.
- `kVelocityIterations` artışı yalnızca aktif çözüm adımlarında ek iş getirir; uyuyan dünyada çözücü hiç çalışmaz.

## Kanıt

- `tests/unit/collision/ccd_test.cpp`: `MotionQuality` varsayılanı/setter/uyandırma, daire ve kutu mermilerin ince statik duvarda durması, hareketli kinematic duvarın yakalaması, iki hızlı continuous cismin tünellememesi, elastik yansıma ve geri dönüşte yeniden tetiklenmeme, sensör/filtre dışlaması.
- `tests/scenarios/robustness_scenario_test.cpp`: farklı hız rejimlerinde ince duvar, discrete baseline tünelleme/continuous yakalama farkı, yüksek hızlı elastik restitution uç durumu ve 20 kutuluk yığının 10 saniyelik kararlılığı.
- `tests/fuzz/random_scene_fuzz_test.cpp`: sabit tohumlu rastgele sahnelerde replay hash eşitliği, sonlu/sınırlı durum ve rastgele ince duvarlara karşı continuous mermi tünelleme fuzz'ı.
- `examples/phase05_robustness_2d/main.cpp`: zorunlu 7 check (`ccd_bullet_vs_thin_static_wall`, `ccd_bullet_vs_thin_kinematic_wall`, `ccd_two_fast_bodies_collide`, `ccd_improves_over_discrete_baseline`, `determinism_fuzz_replay`, `fuzz_200_random_scenes_no_nan`, `stack_20_boxes_robustness`).
- Çalıştırma/ölçüm sonuçları `docs/ROADMAP.md` Faz 5 kanıt alanında raporlanır; performans ölçümü Faz 6'ya ertelenmiştir.
