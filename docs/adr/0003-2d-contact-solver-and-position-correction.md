# ADR-003: 2D temas çözücü ve konum düzeltmesi (split impulse)

> **Not:** `kVelocityIterations` değeri ADR-005 ile 10'dan 20'ye yükseltilmiştir. Bu tek değer dışındaki tüm kararlar geçerlidir; ADR-005 tarafından kısmen supersede edilmiştir.

- **Durum:** Kabul edildi
- **Tarih:** 2026-12-22
- **Faz:** Faz 3
- **İlgili dosyalar:** `include/vectors/world/world.hpp`, `src/world/world.cpp`, `tests/unit/dynamics/world_test.cpp`, `tests/scenarios/dynamics_scenario_test.cpp`, `examples/phase03_dynamics_2d/main.cpp`

## Bağlam

Faz 3'te 2D dinamik cisimler için sabit adımlı, deterministik ve temas yoğun sahnelerde kararlı bir çözücü gerekir. Çarpışma algılama Faz 2'de temas manifoldlarını (normal, pozitif penetrasyon, en fazla iki temas noktası) üretmektedir. Kalan problem, bu temasları gerçekçi biçimde çözmek ve ayrılırken enerji enjekte etmeden üst üste binen cisimleri ayırmaktır.

İki ayrı hata kaynağı vardır:

1. **Hız kısıtı:** Ayrılmayan (yaklaşan) temaslarda normal rölatif hız sıfır veya restitution hedefi kadar ayrılmalı; teğetsel hız Coulomb sürtünmesiyle sınırlanmalıdır.
2. **Konum kısıtı:** Sonlu zaman adımı ve sayısal hata nedeniyle temaslar penetre kalır. Bu penetrasyon gerçek hız çözücüsüne doğrudan yazılırsa (klasik Baumgarte) cisme kinetik enerji pompalanır; yığın titrer veya zıplar.

Ayrıca 10 kutuluk yığının 10 saniye kararlı kalması, kabul edilebilir CPU bütçesi (200 dinamik cisim, temas yoğun sahne, Release'de ortalama <= 8.0 ms/adım) ve sıfır heap tahsisi (ısınma sonrası) hedeflenir. Hot path'te exception, RTTI veya sıralanması belirsiz kapsayıcı kullanılamaz.

## Karar

**Sıralı impuls (sequential impulse) hız çözücüsü, sıcak başlangıç, Coulomb sürtünmesi ve split impulse konum düzeltmesi** kullanılır. Sabitler `include/vectors/world/world.hpp` içinde adlandırılmıştır:

| Sabit | Değer | Gerekçe |
|---|---|---|
| `kVelocityIterations` | 10 | 10 kutuluk yığın ve 200 cisimlik sahnede yakınsama için yeterli; maliyet doğrusal artar. |
| `kPositionIterations` | 8 | Split impulse sözde-hız çözümünde yığın penetrasyonunu slop sınırına indirir. |
| `kRestitutionVelocityThreshold` | 1.0 m/s | Bu eşiğin altındaki yaklaşma hızlarında restitution sıfırlanır (düşük hızlı zıplama/titreme önlenir). |
| `kLinearSlop` | 0.002 m | Kabul edilen küçük temas iç içe girmesi; sayısal titremeyi ve sürekli düzeltme çabasını azaltır. |
| `kBaumgarte` | 0.2 | Penetrasyonun her adımda kısmen düzeltilmesi; agresif projeksiyonun yarattığı sarsıntıyı önler. |
| `kMaxCorrectionVelocity` | 3.0 m/s | Çok derin penetrasyonda sözde-hızın patlamasını engeller. |

### Adım sırası

`World::Step(fixedDt)` sırası sabittir:

1. Geçersiz `dt` (sonlu değil veya `<= 0`) dünyayı değiştirmeden `false` döner.
2. Dinamik cisimlerde yerçekimi + biriken kuvvet/tork integrallenir; damping `v = v / (1 + damping * dt)` ile uygulanır. Kinematic cisimlere kuvvet uygulanmaz, hızları korunur.
3. Geniş faz (Sweep-and-Prune) mevcut dönüşümlerden güncellenir; statik-statik çiftler elenir; dar faz `Collide` ile temas manifoldları ve kısıtlar kurulur. Malzeme karışımı `MixFriction` (`sqrt(a*b)`) ve `MixRestitution` (`max(a,b)`) kullanır.
4. Sıcak başlangıç: önceki adımın birikmiş normal/teğet impulsu ilgili temas noktasına uygulanır.
5. `kVelocityIterations` iterasyon boyunca her temas noktası için sıralı impuls çözülür:
   - Normal impuls `jn >= 0` (çekme yok) ve birikimli impuls `max(0, jn + delta)` olacak biçimde sınırlanır.
   - Restitution hedefi yalnızca yaklaşma hızı `-normalVelocity > kRestitutionVelocityThreshold` ise `-e * normalVelocity` olarak kurulumda hesaplanır; aksi halde sıfırdır.
   - Sürtünme impulsu Coulomb konisi yerine piramit yaklaşımıyla `|jt| <= mu * jn` aralığına kıskaçlanır.
   - Etkin kütle `1 / (invMass + invInertia * (r x n)^2)` biçimindedir; moment kolu dünya ağırlık merkezine göredir.
6. Yarı-örtük Euler ile dönüşümler çözülmüş gerçek hızlarla entegre edilir.
7. Split impulse konum düzeltmesi: gerçek hızlardan ayrı `pseudoLinear` / `pseudoAngular` tamponlarında `kPositionIterations` iterasyon sözde-hız çözülür. Hedef sözde normal hız `min(kBaumgarte * max(0, penetration - kLinearSlop) / dt, kMaxCorrectionVelocity)` olarak alınır; sözde impuls `>= 0` kısıtına tabidir. Sonra yalnızca dinamik cisimlerin dönüşümleri sözde-hızlarla entegre edilir; gerçek hızlar değişmez.
8. Birikmiş impuls önbelleği bir sonraki adım için kaydedilir, biriken kuvvet/tork sıfırlanır.

### Sıcak başlangıç önbelleği

Sıcak başlangıç, kırılgan feature kimliği eşleşmesi yerine **gövde kimliği çifti + gövde-yerel temas noktası eşleşmesi** ile yapılır:

- Önbellek girdisi `(idAValue, idBValue, pointIndex, localPointA, localPointB, normalImpulse, tangentImpulse)` alanlarını taşır.
- Eşleşme, `(idAValue, idBValue)` sırasına göre `std::sort` edilmiş dizi üzerinde `std::lower_bound` ile bulunur; iki yerel noktanın en fazla `kContactMatchDistance = 0.1 m` uzaklıkta olduğu adaylar içinden en yakın olan seçilir.
- Bu eşleşme, neredeyse simetrik yüz temaslarında feature kimlikleri yer değiştirdiğinde yanlış köşeye tork enjekte edilmesini önler (Faz 3 geliştirmesinde feature ID eşleşmesiyle gözlenen yığın kararsızlığının düzeltmesi).
- Tamponlar `AddBody` sırasında `ReserveForCount` ile önceden ayrılır; `Step` içinde heap tahsisi yapılmaz.

## Değerlendirilen alternatifler

- **Nonlinear Gauss-Seidel (NGS) konum çözücüsü:** Konum kısıtlarını doğrudan dönüşümler üzerinde doğrusal olmayan biçimde çözer; yığınlarda çok sıkı penetrasyon ve düşük sürüklenme verebilir. Ancak her iterasyonda temas geometrisinin/yerel ankrajların yeniden değerlendirilmesi, kısıtların yeniden kurulması veya ayrı bir konum kısıtı biçimi gerekir; maliyet ve karmaşıklık split impulse'a göre yüksektir. Bu MVP'de split impulse seçildi; yığın penetrasyonu ileride yetersiz kalırsa (ör. Faz 5 sağlamlaştırma) NGS ölçülerek değerlendirilebilir.
- **Klasik Baumgarte (konum düzeltmesinin gerçek hız kısıtına eklenmesi):** Uygulaması en basit yöntemdir. Fakat düzeltme terimi gerçek hıza eklenir; cisimlere kinetik enerji enjekte eder, dinlenen yığınlarda titreme/zıplama üretir ve ayrılma hızı hedefini bozar. Fiziksel doğruluk önceliğiyle çeliştiği için reddedildi.
- **Konum düzeltmesi olmadan bırakma:** Penetrasyon birikir; yığınlar zamanla iç içe girer ve cisimler zemine batar. Reddedildi.
- **Yalnızca sonradan konum projeksiyonu (post-stabilization):** Hız çözücüsünden bağımsız projeksiyon da enerji dostudur, ancak temas noktalarının dönüşüm güncellemesiyle tutarlılığı ve çoklu temaslarda yakınsama için ayrı bir çözücü gerektirir; split impulse sözde-hız formülasyonu bunu aynı etkin kütle yapısıyla sağlar.

## Sonuçlar

### Olumlu

- Gerçek hızlar konum düzeltmesinden etkilenmez; dinlenen yığınlarda enerji enjeksiyonu yoktur.
- Sıralı impuls + sıcak başlangıç, 10 kutuluk yığını 10 saniye boyunca küçük penetrasyon ve sürüklenmeyle kararlı tutar.
- Tüm döngüler sabit sıralı vektörler üzerinde çalışır; çiftler kanonik sırada, çözücü sırası deterministiktir.
- Sabitler adlandırılmış ve check/test toleranslarından ayrıdır; ayar fizik toleransıyla karıştırılmaz.

### Olumsuz / riskler

- Piramit sürtünme yaklaşımı gerçek Coulomb konisinden biraz farklıdır; çok yönlü kayma durumlarında küçük yön hatası olabilir. Düşük hız / düşük maliyet için bilinçli yaklaşımdır.
- Sabit `kVelocityIterations` ile çok yüksek kütle oranlarında ve çok uzun zincirlerde yakınsama zayıflayabilir; bu fazda hedef 10 kutu yığınıdır.
- Sıcak başlangıç eşleşmesi `0.1 m` yerel nokta yarıçapına bağlıdır; çok hızlı kayan temaslarda eşleşme kaçabilir (yalnızca sıcak başlangıç kaybı, doğruluk kaybı değil).
- Split impulse, penetrasyonu adım başındaki konumdan hesaplar; aşırı hızlı veya çok derin penetrasyonda `kMaxCorrectionVelocity` sınırına takılır. CCD Faz 5'in konusudur.

### Gerçekçilik ve düşük güç etkisi

- Restitution hız eşiği düşük hızlı temaslarda gereksiz zıplamayı önler; momentum her iki çözücü aşamasında da korunur (impulslar eşit ve zıt yönlüdür).
- Split impulse 8 ek iterasyon yalnızca temas varken çalışır; temas yoksa çözücü hiç çalışmaz (`solverIterations == 0`).
- Sıcak başlangıç iterasyon sayısını düşürmeden yakınsamayı iyileştirir; önbellek araması `O(log n + k)`'dir ve tahsis yapmaz.
- 200 dinamik cisimlik temas yoğun sahnede Release bütçesi ölçümü `docs/ROADMAP.md` Faz 3 kanıt alanında kayıtlıdır.

## Kanıt

- `tests/unit/dynamics/world_test.cpp`: kuvvet/tork/impuls ilişkileri, statik/kinematic kuralları, istatistik sayaçları, geçersiz girdi reddi.
- `tests/scenarios/dynamics_scenario_test.cpp`: serbest düşüş, eğik atış, esnek çarpışmada momentum/enerji korunumu, restitution katsayısı ve hız eşiği, sürtünme durma mesafesi, 10 kutu yığın kararlılığı, tohumlu determinizm.
- `examples/phase03_dynamics_2d/main.cpp`: zorunlu Faz 3 check'leri (`free_fall_analytic`, `projectile_motion_analytic`, `kinematic_transport_analytic`, `elastic_collision_momentum_and_energy`, `restitution_coefficient_behavior`, `friction_stopping_distance`, `stack_10_boxes_stable_10s`, `deterministic_repeatability`, `perf_200_bodies_2d`).
- Ayrıntılı çalıştırma sonuçları `docs/ROADMAP.md` Faz 3 kanıt alanındadır.
