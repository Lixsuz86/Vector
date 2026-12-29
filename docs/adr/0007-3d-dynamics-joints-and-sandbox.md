# ADR-007: 3D dinamik, eklemler ve 3D sandbox

- **Durum:** Kabul edildi
- **Tarih:** 2026-12-29
- **Faz:** Faz 8
- **İlgili dosyalar:** `include/vectors/world/world3.hpp`, `include/vectors/world/world_common.hpp`, `include/vectors/constraints/joints3d.hpp`, `include/vectors/world/debug_draw3d.hpp`, `src/world/world3.cpp`, `src/constraints/joints3d.cpp`, `tests/unit/dynamics/world3_test.cpp`, `examples/phase08_dynamics_3d/main.cpp`, `examples/phase08_dynamics_3d/README.md`, `sandbox/main.cpp`, `sandbox/renderer3d.hpp`, `sandbox/renderer3d.cpp`, `sandbox/README.md`

## Bağlam

Faz 7, 3D matematik tiplerini, konveks şekilleri, deterministik `Broadphase3`'ü, analitik dar faz yollarını, GJK/EPA'yı ve 4 noktaya kadar kutu–kutu yüz temasını (ADR-006) sağladı. Faz 8 bu geometri zeminini, sabit adımlı, deterministik ve düşük güç tüketimli bir 3D katı cisim dünyasına dönüştürmelidir:

- 3D temas çözücüsü: sıralı impuls, sıcak başlangıç, iki dik teğet yönlü Coulomb sürtünmesi (piramit yaklaşımı belgelenir), restitution, split impulse konum düzeltmesi.
- 3D eklemler: `BallSocket`, `Hinge`, `Slider`, `Distance`, `Fixed`; `Hinge` ve `Slider` için limit + motor; `collideConnected`; sıcak başlangıç.
- 3D sorgular: ışın (ray cast) ve AABB/bölge örtüşmesi.
- Ada tabanlı uyku ve `WorldStats` 3D'de de geçerli olmalı; uyuyan dünya adımı erken çıkmalı.
- Release'de 500 dinamik cisimli temas yoğun 3D sahne ortalama `<= 8.0 ms/adım`; uyuyan sahne adımı aktif halinin `<= %20`'si ve `solvedContactConstraints == 0`, `awakeBodies == 0`.
- 3D sandbox sahneleri (`phase08_stack`, `phase08_pyramid`, `phase08_ramp`, `phase08_ragdoll`, `phase08_hinge_motor`) ve debug çizimi; yeni bağımlılık onayı yoktur.
- 2D public API'si, testleri ve davranışı korunur; Faz 8 kapsamı dışında 3D CCD, snapshot veya sıfır tahsis kapısı eklenmez.

Mevcut 2D ilkeleri (ADR-003) mümkün olduğunca korunmalı, ancak 3D'ye özgü serbestlik dereceleri (üç doğrusal + üç açısal eksen, dört noktalı kutu temasları, iki teğet ekseni, 3D eklem blokları) ayrı ve adlandırılmış sabitlerle ele alınmalıdır.

## Karar

### 1. `World3` döngüsü ve veri akışı

`World3`, 2D `World`'ün sabit adımlı döngüsünü 3D serbestlik dereceleriyle yansıtır. `Step(fixedDt)` geçersiz `dt`'yi (`<= 0`, NaN/sonsuz) dünyayı değiştirmeden `false` döndürerek reddeder. Geçerli adımda sıra sabittir:

1. Tüm dinamik cisimler uyuyor ve hareketli kinematic cisim yoksa geniş faz, dar faz, çözücü ve tema olayı işi yapılmadan erken dönülür; istatistiklerde `solvedContactConstraints == 0`, `awakeBodies == 0`, `solverIterations == 0` kalır.
2. Uyanık dinamik cisimlere yerçekimi + birikmiş kuvvet/tork uygulanır; damping `v = v / (1 + damping * dt)` ile ayrı yürütülür. Adım başında uyanıklık durumu anlık görüntüsü alınır; adım içinde temas/ada nedeniyle uyanan cisimler kuvvet entegrasyonunu tam bir kez alır.
3. `Broadphase3` mevcut dönüşümlerden yeniden kurulur, `ComputePairs` kanonik çift sırasını üretir. Statik–statik çiftler, `ShouldCollide` filtresi ve `collideConnected == false` eklem uçları elenir. Dar faz `Collide` çağrıları 3D manifoldları (normal A'dan B'ye, penetrasyon `>= 0`, dünya uzayı noktaları, en fazla 4 nokta) üretir. Sensörler temas görünümü ve çözücü kısıtı üretmez, yalnızca olay üretir.
4. Uyanık dinamiğe temas eden/bağlanan uyuyan cisimler uyandırılır; hareketli kinematic'e eklemlenen uyuyan dinamik uyandırılır.
5. Ada birleşimi (union-find) sensör olmayan temas kısıtları ve eklemler üzerinden kurulur; adada herhangi bir cisim uyanıksa tüm dinamik üyeler uyanır.
6. Sıcak başlangıç (temas + eklem) uygulanır, `kVelocityIterations3D` kez sıralı impuls çözümü yapılır (önce temas kısıtları, sonra eklemler; her ikisi de deterministik slot sırasında), ardından gerçek hızlarla yarı-örtük Euler konum entegrasyonu gelir.
7. Aktif temas varsa split impulse konum düzeltmesi sözde-hızlarla `kPositionIterations` kez çözülür ve yalnızca dinamik uyanık cisimlerin dönüşümlerine entegre edilir; gerçek hızlar değişmez.
8. Temas sıcak başlangıç önbelleği kaydedilir, ada tabanlı uyku güncellenir, birikmiş kuvvet/torklar temizlenir ve `WorldStats` doldurulur.

### 2. 3D temas çözücüsü ve sürtünme piramidi

Temas kısıtları 3D'de de sıralı impuls (sequential impulse) ile çözülür. Her temas noktası için:

- Normal ekseni manifold normali, teğet eksenleri `BuildOrthonormalBasis(normal)` ile üretilen iki dik birim vektördür. Taban normalden deterministik olarak türetilir; ek bir teğet döndürme durumu taşınmaz.
- Etkin kütle her eksen için ayrı hesaplanır: `1 / (invMassA + invMassB + invInertiaA * |rA x axis|^2 + invInertiaB * |rB x axis|^2)`.
- Normal impuls `jn >= 0` (çekme yok) ve birikimli `max(0, jn + delta)` olarak sınırlanır. Restitution hedefi yalnızca kurulumda yaklaşma hızı `-v_n > kRestitutionVelocityThreshold` ise `-e * v_n` olarak eklenir; altındaki hızlarda sıfırdır.
- **Sürtünme piramidi:** İki teğet ekseni için impuls birikimli olarak bağımsız kısıtlanır: `|jt1| <= mu * jn` ve `|jt2| <= mu * jn`. Bu, gerçek Coulomb konisinin kare kesitli piramit yaklaşımıdır. Eksen yönünde koniyle aynı sınırı verir; çapraz yönde toplam teğetsel impuls en fazla `sqrt(2) * mu * jn` olabilir. Düşük maliyetli, ayrıştırılmış ve deterministik olduğu için seçilmiştir; sonuç doküman ve ADR'de açıkça yaklaşım olarak belgelenir.
- Malzeme karışımı 2D ile aynıdır: restitution `max(a, b)`, sürtünme `sqrt(a * b)`.

Sıcak başlangıç, kırılgan feature kimliği yerine `(idAValue, idBValue)` çifti ve gövde-yerel temas noktası eşleşmesiyle yapılır (`kContactMatchDistance3 = 0.1 m`, en yakın eşleşme seçilir). Normal ve iki teğet impulsu ayrı saklanır; önbellek `(idA, idB, pointIndex)` sırasına göre sıralanır ve bir sonraki adımda `lower_bound` ile aranır. Tampon kapasiteleri cisim/eklem ekleme sırasında `ReserveForCount` / `ReserveForJoints` ile ayrılır.

**İterasyon sayısı:** 2D `kVelocityIterations = 20` değişmeden korunur. 3D için adlandırılmış yeni sabit `kVelocityIterations3D = 40` kullanılır. Gerekçe ölçülmüştür: 3D kutu–kutu teması 4 noktaya ve her nokta 3 impuls eksenine (normal + 2 teğet) sahiptir; 20 iterasyonda `0.46 + i * 0.92` aralıklı 10 kutuluk yığın 15 saniyede sürüklenip uyumaz (maksimum sürüklenme `0.867 m` ve 30 saniyede hâlâ uyanık). 40 iterasyonda aynı yığın `0.0377 m` sürüklenme ve `0.0241 m` penetrasyonla 15 saniye içinde uyur; 500 cisimli yoğun 3D sahne Release'de ortalama `6.01 ms/adım` ile `8.0 ms/adım` bütçesinin altında kalır. İterasyon sayısı sabittir ve `WorldStats::solverIterations` ile raporlanır.

### 3. Konum düzeltmesi

Temas penetrasyonu split impulse ile düzeltilir: gerçek hızlardan ayrı `pseudoLinear` / `pseudoAngular` tamponları kullanılır, `kPositionIterations = 8` iterasyon boyunca yalnızca normal yönde `>= 0` sözde impuls çözülür, hedef sözde normal hız `min(kBaumgarte * max(0, penetration - kLinearSlop) / dt, kMaxCorrectionVelocity)` olur (`kLinearSlop = 0.002 m`, `kBaumgarte = 0.2`, `kMaxCorrectionVelocity = 3.0 m/s`). Sözde hızlar konum entegrasyonundan sonra dönüşümlere eklenir; gerçek hızlara dokunulmaz.

### 4. 3D eklemler

`World3` beş eklem sunar: `BallSocket`, `Hinge`, `Slider`, `Distance`, `Fixed`. Ortak sözleşmeler:

- Yerel ankrajlar dünya uzayına çevrilir; moment kolları gövde kütle merkezine göredir. Dönüşüm hataları oluşturma anındaki referans oryantasyona göre kuaterniyon farkıyla hesaplanır (`qRel = qA^-1 * qB`, `qErr = qRel * qRef^-1`), dünya eksenine çevrilir ve `[-pi, pi]` aralığına sarılır.
- **BallSocket:** iki ankrajı birleştirir; 3x3 nokta etkin kütle bloğunun tersi (simetrik) ile çözülür.
- **Distance:** iki ankraj arasındaki serbest eksende uzunluğu korur; eksen `B - A` yönüyle kurulumda güncellenir, eksen etrafında dönmeyi sınırlamaz.
- **Hinge:** iki ankrajı birleştirir; gövde A'nın yerel ekseni etrafında dönüşe izin verir, eksene dik iki açısal serbestlik derecesini 2x2 blokla kilitler. Açı referans oryantasyona göre ölçülür; isteğe bağlı `enableLimit` (`lowerAngle`, `upperAngle`) ve `enableMotor` (`motorSpeed`, `maxMotorTorque`) desteklenir. Limit durumu `-1` alt, `+1` üst, `0` serbesttir; tek taraflı impuls kümeleri (`lowerImpulse >= 0`, `upperImpulse <= 0`) birikimli uygulanır. Motor hedef eksen hızına `maxMotorTorque * dt` sınırıyla yakınsar.
- **Slider:** gövdeler arası göreli dönüşü tamamen kilitler (3x3 açısal blok) ve eksene dik iki doğrusal serbestlik derecesini 2x2 blokla kilitler. Eksen boyunca çeviri serbesttir; `enableLimit` (`lowerTranslation`, `upperTranslation`) ve `enableMotor` (`motorSpeed`, `maxMotorForce`) aynı birikimli impuls mantığıyla çalışır. Çeviri koordinatı iki ankrajın eksen üzerindeki farkıdır.
- **Fixed:** iki ankrajı birleştirir ve tüm bağıl dönüşü kilitler (nokta 3x3 + açısal 3x3 blok).
- Tüm eklemlerde hız seviyesinde Baumgarte stabilizasyonu kullanılır: `kJointBaumgarte = 0.2`, doğrusal/açısal düzeltme hızı limiti `10.0` (`kJointLinearCorrectionLimit`, `kJointAngularCorrectionLimit`). Ayrı bir eklem konum çözücüsü yoktur; bu, Faz 8 kapsamında düşük maliyetli ve yeterli kararlılıktadır.
- Sıcak başlangıç eklem başına birikimli nokta/açısal/eksen/limit/motor impulslarını taşır ve her adımda hazırlıkta yeniden uygulanır. Eklem yalnızca en az bir ucu uyanık dinamik gövdeyse aktif olur; iki uç da statik/kinematic veya uyuyan dinamikse çözücü işi yapılmaz.
- `collideConnected = false` (varsayılan) eklem uçları arasındaki temas çiftini engeller; `true` ise normal temas kuralları geçerlidir. Eklem ekleme/silme uçlardaki dinamik cisimleri uyandırır; cisim silinince ona bağlı eklemler de silinir ve bağlı dinamikler uyandırılır.
- Geçersiz eklem tanımları (`InvalidBody`, `SameBody`, `InvalidParameter`, `HandleExhausted`) dünyayı değiştirmeden açık hata döndürür.

### 5. Sorgular ve debug çizimi

- `World3::RayCast` ışını yön normalizasyonu sonrasında her aktif gövdenin yerel uzayında analitik olarak sınar: küre (küresel denklem), kutu (OBB slab), kapsül (segment + yarım küre kapaklar + silindir), konveks hull (yüz yarım uzayları). En yakın isabet seçilir; eşitlikte düşük slot indeksi kazanır. Geçersiz girdi (`maxDistance < 0`, sıfır yön, NaN/sonsuz) veya isabetsizlik `false` döndürür ve `outHit`'i değiştirmez. Şeklin içinde veya sınırında başlayan ışın mesafe `0` ve ışına ters normal döndürür.
- `World3::QueryAabb` sonlu ve doğru sıralı bölgeyle dünya AABB'si kesişen (dokunma dahil) aktif gövdeleri slot sırasında döndürür; geçersiz bölge boş liste döndürür.
- `World3::DrawDebug`, 2D `DebugDraw` sözleşmesinin 3D karşılığıdır: cisimler (tel kafes şekil, AABB, hız vektörü, kütle merkezi), eklemler (ankraj çizgisi/çarpı) ve son adımın temas noktaları/normalleri slot sırasında deterministik olarak callback'lere iletilir; callback eksikse no-op'tur ve callback dışında tahsis yapmaz.

### 6. Ada, uyku ve istatistikler

Ada birleşimi sensör olmayan temas kısıtları ve aktif eklemler üzerinden union-find ile yapılır. Ada, tüm dinamik üyeleri `kLinearSleepTolerance = 0.02 m/s` ve `kAngularSleepTolerance = 0.05 rad/s` altında `kTimeToSleep = 0.5 s` boyunca kalırsa birlikte uyur; hızlı bir üye tüm adanın zamanlayıcısını sıfırlar. Uyuyan cisme temas/eklem/impuls/kuvvet/set çağrıları onu uyandırır. `WorldStats` 2D ile aynı sekiz alanı 3D için doldurur; `contactConstraints` 3D'de nokta sayısıdır (çift başına en fazla 4). Uyuyan sahnede erken çıkış, geniş/dar faz ve çözücü maliyetini sıfıra indirir.

### 7. 3D sandbox render kararı

3D sandbox için **yeni bağımlılık eklenmez**; ADR-004 ile onaylanmış OpenGL 3.3 Core + GLFW 3.4 + GLAD v2.0.8 yığını yeniden kullanılır. Sandbox'a eklenen `sandbox::Renderer3D`:

- Tek perspektif shader, tek dinamik vertex tamponu ve tek çizim çağrısı ile batch'lenmiş çizim yapar; küre/kutu/kapsül/konveks hull için yarı saydam dolgu (`alpha = 0.28`) ve tel kafes/çizgi/çapraz/ok geometrisi üretir.
- `World3::DrawDebug` callback'lerini (`line`, `point`) tüketir; eklemler, AABB'ler, temas noktaları ve normaller public API üzerinden çizilir.
- Yörünge (orbit) kamerası sağlar; sahneler `phase08_stack`, `phase08_pyramid`, `phase08_ramp`, `phase08_ragdoll`, `phase08_hinge_motor` adlarıyla `--scene` üzerinden seçilir. 3D sahneler ayrı `vectors_sandbox_3d` exe'sinde `Run3DInteractive` döngüsüyle çalışır; `F1`–`F5` sahne değiştirir, `R` sıfırlar, `Space` duraklatır, `B` AABB'leri, `C` temasları açar/kapatır. 2D sandbox `vectors_sandbox` exe'sinde kalır; 2D sahne adları ve `1`–`8`/`P` kontrolleri korunur.
- **Derinlik testi bilinçli olarak kapalıdır** (`glDisable(GL_DEPTH_TEST)`); dolgular yarı saydamdır ve çizgiler/debug geometrisi yüzeylerin arkasında kalsa bile görünür kalır. Bu, görsel debug okunabilirliği için tercih edilmiş bir sadeleştirmedir; fizik doğruluğunu etkilemez. Görsel derinlik ipucu tel kafes ve yörünge kamerasıyla sağlanır.
- `--smoke` gizli pencerede ilgili exe'nin sahnelerini (`vectors_sandbox`: 8 2D, `vectors_sandbox_3d`: 5 3D) 120 adım ilerletir, çizer, sonluluk ve `glGetError() == GL_NO_ERROR` kontrolü yapar.

### 8. Sabitler

Yeni/ortak adlandırılmış sabitler (`include/vectors/world/world_common.hpp`, `joints3d.hpp`, `world3.cpp`):

| Sabit | Değer | Gerekçe |
|---|---|---|
| `kVelocityIterations` | 20 | 2D değeri korunur (ADR-003/ADR-005). |
| `kVelocityIterations3D` | 40 | 4 noktalı 3D temas + iki teğet; yığın kararlılığı ve 8 ms bütçesi için ölçümle seçildi. |
| `kPositionIterations` | 8 | Split impulse yakınsaması. |
| `kRestitutionVelocityThreshold` | 1.0 m/s | Düşük hızlı zıplama/titremeyi önler. |
| `kLinearSlop` | 0.002 m | Küçük kabul edilen penetrasyon. |
| `kBaumgarte` | 0.2 | Kısmi konum düzeltmesi. |
| `kMaxCorrectionVelocity` | 3.0 m/s | Derin penetrasyonda sözde-hız patlamasını önler. |
| `kJointBaumgarte` | 0.2 | Eklem hız seviyesi stabilizasyonu. |
| `kJointLinearCorrectionLimit` / `kJointAngularCorrectionLimit` | 10.0 | Eklem düzeltme hızı sınırı. |
| `kLinearSleepTolerance` / `kAngularSleepTolerance` | 0.02 m/s / 0.05 rad/s | Ada uyku eşiği. |
| `kTimeToSleep` | 0.5 s | Ada ortak uyku süresi. |
| `kContactMatchDistance3` | 0.1 m | Sıcak başlangıç yerel nokta eşleşme yarıçapı. |
| `kMinDistanceJoint3Length` | 1.0e-4 m | Geçerli en küçük mesafe eklemi uzunluğu. |
| `kMinJoint3AxisLength` | 1.0e-6 | Sıfır/neredeyse sıfır eksen reddi. |

## Değerlendirilen alternatifler

- **3D için 2D çözücüyü jenerikleştirme (şablon/soyutlama):** 2D döngüsünü 3D ile ortak bir şablon çözücüye taşımak kod tekrarını azaltabilirdi, ancak 2D hot path'ine risk getirir, 2D/3D farklı temas noktası/eksen geometrisi nedeniyle koşullu dallar ve karmaşık türler üretir, ayrıca 2D davranışının bit düzeyinde korunmasını zorlaştırırdı. AGENTS.md §4 ortaklaştırmayı somut ihtiyaç ve ADR'ye bağlar; bu fazda 2D korunarak ayrı `world3.cpp` ve paylaşılan sabit/tipler (`world_common.hpp`) seçildi.
- **Tek teğet ekseni / koni projeksiyonu:** 2D'deki tek teğet ekseni 3D'ye genişletilemez; tam dairesel koni projeksiyonu piramit yaklaşımına göre daha doğru olurdu, ancak ek iteratif düzeltme/trigonometri getirir ve bu fazın ölçüm bütçesinde gerekli değildir. Kare piramit (iki bağımsız teğet) düşük maliyetli ve deterministik olduğu için seçildi; çapraz yön hatası belgelendi.
- **3D'de 20 hız iterasyonu:** 2D ile aynı sayıyı kullanmak cazipti; fakat 4 noktalı kutu temasları ve iki teğet ekseni ile 10 kutuluk 3D yığın 20 iterasyonda kararlı uyumuyor (0.867 m sürüklenme). 40 iterasyon bütçe içinde kaldığı için seçildi.
- **Eklemler için ayrı konum çözücüsü (NGS):** Daha düşük eklem kayması verebilir, ancak ek bir konum iterasyon katmanı ve eklem türü başına doğrusal olmayan geometri güncellemesi gerektirir. Hız seviyesi Baumgarte + limitli düzeltme, tüm zorunlu senaryolarda toleranslar içinde kaldı; gelecekte yüksek kütle oranı/zincir ihtiyacı doğarsa ölçülerek değerlendirilebilir.
- **Yeni 3D render kütüphanesi (bgfx, SDL, Dear ImGui, vs.):** Yeni bağımlılık kullanıcı onayı gerektirir ve mevcut OpenGL 3.3 Core + GLFW + GLAD yığını 3D çizim için yeterlidir. ADR-004 yığını korunup ayrı `Renderer3D` eklendi.
- **3D render'ı 2D `Renderer` içine genişletme:** Tek sınıfta iki shader/projeksiyon yolu karışır ve 2D çizim regresyon riski doğar. Ayrı `Renderer3D` seçildi; 2D `Renderer` değişmeden kaldı.
- **Derinlik testi açık klasik görünüm:** Daha "gerçekçi" görünürdü, ancak debug çizgileri/temas normalleri/eklem çapaları yüzey arkasında kaybolurdu. Görsel debug aracı için derinlik testi kapalı, yarı saydam dolgulu görünüm tercih edildi.

## Sonuçlar

### Olumlu

- 3D dinamik, eklemler ve sorgular headless `vectors` API'sinde tamamlandı; 2D API'si ve testleri korundu (CTest 157/157 tüm presetlerde).
- Deterministik sıralama (çift/slot sırası, `std::sort`/`lower_bound`, iki alias'sız sıralı tampon) sayesinde aynı tohumlu 3D sahne iki kopyada aynı `WorldStateHash`'i üretir.
- 500 dinamik cisimli yoğun 3D sahne Release'de `6.01 ms/adım <= 8.0 ms/adım`; uyuyan sahne `0.00022 ms/adım` vs aktif `2.23 ms/adım` (`%0.01 <= %20`) ve sayaçlar `solvedContactConstraints == 0`, `awakeBodies == 0`.
- Tüm zorunlu 3D eklem ve sürtünme/restitution senaryoları analitik/korunum testleriyle kanıtlandı; 14 unit testi 4864 assertion, 12 check.
- 3D sandbox beş zorunlu sahne ve debug çizimiyle çalışır; yeni bağımlılık yoktur.

### Olumsuz / riskler

- Kare sürtünme piramidi çapraz yönde gerçek Coulomb konisinden en fazla `sqrt(2)` kadar sapabilir; düşük hızlı/statik temaslarda kabul edilebilir, yüksek hızlı kayma gerektiren sahnelerde gözlenmelidir.
- Genel GJK/EPA çiftleri ADR-006 gereği tek noktalı manifold üretir; hull yığınları kutu yığınları kadar kararlı değildir. `Box` yüz teması 4 noktaya kadar çıktığı için zorunlu yığın sahneleri `Box` ile kurulur.
- Eklemlerde ayrı konum çözümü yoktur; yüksek kütle oranları, uzun zincirler ve çok sayıda eklem aynı adada birleştiğinde Baumgarte düzeltme limitleri nedeniyle kalıcı sapma artabilir. 7 halkalı zincir 10 saniyede `0.084 m` maksimum bağlantı hatasıyla tolerans (`0.15 m`) içindedir.
- 40 hız iterasyonu 500 cisimde bütçenin altında olsa da (`~6.0 ms`), daha büyük veya daha yoğun sahnelerde CPU maliyeti doğrusal artar; Faz 9'da 500 cisim final bütçesi yeniden ölçülecektir.
- 3D CCD yoktur; hızlı 3D cisimler ince engelleri tünelleyebilir (Faz 9 kapsamı, `World3` dokümanında belgelendi).
- 3D snapshot, 3D zero-allocation check ve `vectors_bench` 3D senaryoları bu fazın kapsamı dışındadır; Faz 9 kapsamındadır.
- Sandbox derinlik testi kapalı olduğu için görsel derinlik algısı sınırlıdır; bu yalnızca görsel debug aracını etkiler, fiziği etkilemez.
- Bu ortamda gerçek güç/enerji ölçümü (RAPL) alınmamıştır; düşük güç göstergesi CPU süresi, uyku sayaçları ve erken çıkıştır.

### Gerçekçilik ve düşük güç etkisi

- Tüm çarpışma yanıtı impuls-momentum ilişkisine dayanır; normal impuls çekmez, sürtünme normal impulsla sınırlıdır, restitution hız eşiği düşük hızlı temaslarda enerji enjeksiyonunu engeller, konum düzeltmesi gerçek hızlara dokunmaz.
- 3D'de iki teğet ekseni Coulomb sürtünmesini 2D'den daha gerçekçi temsil eder; piramit yaklaşımı belgelenmiş tek sadeleştirmedir.
- Eklemler momentum ve kısıt geometrisini (nokta, eksen, limit, motor) korur; Baumgarte yalnızca sayısal sürüklenmeyi düzeltir ve hızla sınırlıdır.
- Uyuyan adalar için çözücü işi yapılmaz; tüm dünya uyuduğunda geniş/dar faz dahil hiçbir iş yapılmaz. 500 cisim bütçesi ve uyku oranı ölçümle kanıtlanmıştır.
- Determinizm sabit adım, sabit sıralama ve duvar saati/rastgelelik yokluğu ile korunur.

## Kanıt

- `tests/unit/dynamics/world3_test.cpp`: 14 test vakası, 4864 assertion (doğrulama, serbest düşüş/eğik atış, eğik çarpışma, kutu yığını, ışın sorguları, temas olayları/filtre/sensör, eklem doğrulama/silme, sarkaç, menteşe motor/limit, kaydırıcı motor/limit, mesafe/sabit eklem, 7 halkalı zincir, `collideConnected`, debug çizimi).
- `examples/phase08_dynamics_3d/main.cpp`: 12 zorunlu check. Release varsayılan tohum `6840227782638526189` ile `12 passed, 0 failed, 0 skipped`, çıkış 0; `dev`/`sanitize` `10 passed, 0 failed, 2 skipped` (yalnızca süre/oran eşiği), çıkış 0; `--list` 12 adı `[perf]` etiketleriyle listeler; `--seed 12345` 12/12 geçer; geçersiz argüman çıkış 2.
- Release performans (Windows x64, 13th Gen Intel Core i5-13500H, GCC 16.1.0, `-O3 -DNDEBUG`, tek iş parçacığı): `perf_500_bodies_3d` 60 ölçüm adımında `6.0147 ms/adım <= 8.0 ms/adım` (501 cisim, 2000 temas, 2000 çözülen); `perf_resting_3d_low_power` uyuyan `0.00022 ms/adım` vs aktif `2.2321 ms/adım` = `%0.01 <= %20`, 121 adımda oturma, `solvedContactConstraints == 0`, `awakeBodies == 0`, `solverIterations == 0`.
- `ctest --preset dev|release|sanitize --output-on-failure`: 157/157 geçti (Faz 0–8 check'leri ve 148 unit/senaryo/fuzz testi); `phase08.check` Release 0.68 s (`<= 60 s` hedefi).
- `vectors_sandbox.exe --smoke` ve `vectors_sandbox_3d.exe --smoke`: `dev`, `release` ve `sanitize` derlemelerinde sırasıyla 8 2D ve 5 3D sahnenin adım/çizim/sonluluk/OpenGL kontrolleri çıkış 0 ile geçti. 3D satırlar: `phase08_stack` 11 cisim/40 temas, `phase08_pyramid` 16 cisim (uyuduğu için 0 aktif temas), `phase08_ramp` 11/27, `phase08_ragdoll` 11/6, `phase08_hinge_motor` 6 cisim/0 temas (eklemli, beklenen).
- `clang-format --dry-run --Werror`: 115 proje kaynağında 0 ihlal.
- Ayrıntılı çalıştırma çıktıları `docs/ROADMAP.md` Faz 8 kanıt alanında ve `docs/benchmarks.md`'dedir.
