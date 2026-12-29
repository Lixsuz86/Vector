# ADR-006: 3D konveks çarpışma algılama ve temas manifoldu stratejisi

- **Durum:** Kabul edildi
- **Tarih:** 2026-12-25
- **Faz:** Faz 7
- **İlgili dosyalar:** `include/vectors/math/vec3.hpp`, `include/vectors/math/mat3.hpp`, `include/vectors/math/quat.hpp`, `include/vectors/math/transform3.hpp`, `include/vectors/math/aabb3.hpp`, `include/vectors/math/basis3.hpp`, `include/vectors/collision/shapes3d.hpp`, `include/vectors/collision/contact_manifold3d.hpp`, `include/vectors/collision/narrowphase3d.hpp`, `include/vectors/collision/broadphase3.hpp`, `include/vectors/collision/mass_properties3d.hpp`, `src/collision/shapes3d.cpp`, `src/collision/narrowphase3d.cpp`, `src/collision/broadphase3.cpp`, `src/collision/mass_properties3d.cpp`, `tests/unit/math/vec3_test.cpp`, `tests/unit/collision/shapes3d_test.cpp`, `tests/unit/collision/narrowphase3d_test.cpp`, `tests/unit/collision/broadphase3_test.cpp`, `tests/unit/collision/mass_properties3d_test.cpp`, `examples/phase07_collision_3d/main.cpp`

## Bağlam

Faz 7, 3D dinamik ve eklemlerden önce 3D matematiğin, şekillerin, geniş/dar fazın ve temas manifoldunun güvenilir temelini kurar. 2D API'si ve testleri korunurken 3D'ye özel tipler eklenir; 3D tipleri 2D tiplerle aynı ad alanında çakışmamalıdır (`Box3`, `Shape3`, `ContactManifold3` gibi). Çekirdek `Real = float` ve IEEE uyumlu aritmetikle sınırlıdır; hot path'te tahsis, exception, RTTI veya sanal çağrı yoktur.

Dar fazın karşılaması gereken sözleşme: normal daima A'dan B'ye bakar, penetrasyon negatif değildir, temas noktaları dünya uzayındadır, manifold en fazla dört nokta taşır, nokta sırası ve feature kimlikleri deterministiktir. A/B sırası değiştiğinde normal ters döner; derinlik, nokta konumları ve iterasyon tanılamaları korunur. Ayrıca genel konveks çiftler için GJK + EPA, yaygın çiftler için doğrulanmış analitik yollar ve derin iç içe geçmede sonlu/sıfır olmayan normal garantisi gerekir. Bu karar, hangi çiftlerin hangi yolla çözüldüğünü, manifold sınırlarını ve GJK/EPA'nın deterministik davranışını sabitler.

## Karar

### 1. 3D matematik ve uzay sözleşmeleri

- **Uzay:** Sağ el kuralı, +Y yukarı, metre/radyan. `Vec3` nokta ve vektör için ortak değer tipidir; `Cross` sağ el kuralını izler.
- **`Mat3`:** Sütun vektörü konvansiyonuyla üç sütun saklar; `matrix * vector` sütunların doğrusal bileşimidir. Eylemsizlik tensörleri de bu konvansiyonu kullanır.
- **`Quat`:** Birim kuaterniyon, Hamilton çarpım sırası (`(a * b)` önce `b` sonra `a`), pozitif açı sağ el kuralı. `FromAxisAngle` sıfır/sonlu olmayan eksende birim rotasyon döndürür; `FromRotationMatrix` ortonormal matristen rotasyonu geri kurar.
- **`Transform3`:** Önce rotasyon sonra öteleme; `TransformPoint` ve `TransformVector` ayrımı korunur. Bileşim `(a * b)` önce `b`'yi uygular. `Inverse()` birim kuaterniyonun eşleniğiyle tam tersi dönüşümü verir.
- **`AABB3`:** Kapsayıcı `min`/`max` köşeleri; `Contains` ve `Overlaps` dokunma sınırlarını içerir. 3D geniş faz ve 3D şekil dünya AABB'leri bu kapsayıcı sözleşmeye dayanır.
- **`OrthonormalBasis3` / `BuildOrthonormalBasis`:** `tangent x bitangent = normal` olacak şekilde sağ el kuralına uygun taban üretir; sıfır veya sonlu olmayan girdi kanonik +Z tabanına düşer.

### 2. Şekiller, destek fonksiyonu ve kütle özellikleri

- **Şekil tipleri:** `Shape3Type::{Sphere, Capsule, Box, ConvexHull}`. `Sphere` yerel orijinde merkezli; `Box3` eksen hizalı yarı-uzantılardan oluşan yönlendirilmiş kutu (OBB); `Capsule` yerel Y ekseninde `±halfHeight` merkez doğrusu ve `radius` ile şişirilmiş geometri; `ConvexHull` en fazla `kMaxHullVertices = 32` köşe ve `kMaxHullFaces = 64` üçgen yüz saklar.
- **Kurulum ve doğrulama:** `MakeSphere`, `MakeBox3`, `MakeCapsule`, `MakeConvexHull` geçersiz/sonlu olmayan/çok küçük ölçüleri ve dejenere hull'ları açık `Shape3Error` ile reddeder. `MakeConvexHull` kopya ve iç noktaları atar, eş düzlemli yüz noktalarını birleştirir; dışa bakan üçgen yönünü korur.
- **Destek fonksiyonu:** `SupportPoint(shape, direction)` en uç noktayı yerel uzayda, transformlu aşırı yükleme dünya uzayında döndürür. GJK/EPA, SAT (separating axis) testleri ve 3D geniş/dar faz yardımcıları bu tek arayüzü kullanır.
- **Kütle özellikleri:** `ComputeMassProperties(shape, density)` pozitif ve sonlu yoğunluk için `mass`, `inverseMass`, `centerOfMass`, `inertia`, `inverseInertia` üretir. Küre `2/5 m r²`, kutu `m/12` köşegen formülleri, kapsül silindir + iki yarım küre bileşimi ve paralel eksen teoremiyle hesaplanır. Konveks hull için hacim/merkez/atalet integralleri yüzey tetrahedronları üzerinden toplanıp merkez kütleye paralel eksenle taşınır. Negatif/sıfır/sonlu olmayan yoğunluk ve geçersiz şekiller hata döndürür.

### 3. Geniş faz: `Broadphase3`

- 3D geniş faz, 2D'nin deterministik Sweep-and-Prune tasarımının üç eksene uzantısıdır: proxy'ler X ekseninde taranır, Y ve Z aralıkları kapsayıcı biçimde sınanır. Ayrı bir BVH/ağaç seçilmedi; mevcut 2D yapısıyla aynı davranış ve düşük maliyet korunur.
- `AddProxy`, `UpdateProxy`, `RemoveProxy` geçersiz AABB veya bilinmeyen/tekrarlı kimlikte `false` döndürür. `Reserve` çalışma tamponlarını önceden ayırır.
- `ComputePairs` her örtüşen çifti bir kez, `PairKey{min,max}` biçiminde leksikografik sırada ve tekilleştirilmiş olarak `outPairs`'e ekler. Çıktı proxy ekleme sırasından bağımsızdır; brute-force oracle ile birebir aynıdır. Geniş faz dar faza elemeden önce çalışır.

### 4. Dar faz: kanonik çift sırası ve analitik hızlı yollar

`CollideDetailed` önce şekilleri doğrular, sonra iki şekli ve dönüşümlerini toplam sıraya göre kanonik sıraya getirir (`CompareShapeKeys`: şekil verisi, öteleme, ardından kuaterniyon bileşenleri). Hesaplama daima kanonik sırada bir kez yapılır; çağıran A/B sırası tersse manifold normali işaret değiştirir. Bu, A/B takas simetrisini kayan nokta yuvarlamasından bağımsız olarak birebir korur.

Kanonik sıradaki tip çiftlerine göre yollar:

| Çift | Yol | Not |
|---|---|---|
| Küre–küre | Analitik | Merkez doğrusu; küre iç içe geçmesinde derinlik toplam yarıçap eksi merkez uzaklığı. |
| Küre–kapsül | Analitik | Küre merkezinin kapsül merkez doğrusuna en yakın noktası. |
| Küre–kutu | Analitik | Küre merkezini kutunun yerel uzayına taşır; yüz, kenar, köşe ve kutu içinde kalma durumlarını kapsar. |
| Kapsül–kapsül | Analitik | İki merkez doğrusu arasındaki en kısa mesafe; paralel ve kesişen doğrular dahil. |
| Kapsül–kutu | Analitik (koşullu) | Kapsül merkez doğrusunun kutuya en yakın noktası; doğru kutu içine girerse GJK/EPA'ya düşer. |
| Kutu–kutu | Analitik SAT + yüz kırpma | 15 ayrıştırma ekseni (3+3 yüz, 9 kenar); yüz temasında insident yüzü referans yüzün 4 yan düzlemine kırpılır ve en fazla 4 noktaya indirgenir. |
| ConvexHull içeren tüm çiftler | GJK/EPA | Hull–hull, hull–küre, hull–kutu, hull–kapsül dahil. |

Analitik tek noktalı temaslar `FeatureKind3::Face` ve 0 indeksli paketlenmiş feature kimliği üretir. Kutu–kutu yüz temasında nokta feature'ı `Face` türüyle slot, insident eksen ve referans eksenini; kenar ekseni kazandığında `Edge` türüyle `a*3+b` eksen çiftini taşır. Genel GJK/EPA sonucu tek noktalıdır ve `Face`/0 feature'ı kullanır; genel hull çiftlerinde çok noktalı yüz kırpma v1.0 Faz 7 kapsamı dışındadır ve bilinçli sınır olarak kaydedilir.

### 5. GJK + EPA çekirdeği

- **CSO destek noktası:** `CsoSupport` A'nın `d` yönündeki destek noktasından B'nin `-d` yönündeki destek noktasını çıkarır; her destek noktası ayrıca A ve B tanık noktalarını taşır.
- **GJK:** Tek nokta/doğru/üçgen/dört yüzey indirgemesiyle orijine en yakın CSO simpleks noktasını bulur; `kGjkMaxIterations = 32`, ilerleme eşiği `kGjkProgressTolerance = 1.0e-7`. Aynı destek noktasının tekrarı (`kGjkDuplicateToleranceSquared = 1.0e-12 m²`) döngüyü keser ve EPA'ya devreder. Ayrık fakat `kContactTolerance = 1.0e-4 m` içindeki temaslar, ayrık GJK en yakın noktasından sıfır derinlikli dokunma manifoldu olarak raporlanır; böylece analitik ve genel yollar aynı temas sınıflandırmasını yapar.
- **EPA başlangıç politopu:** GJK simpleksi ve altı eksen destek noktasıyla (`±X, ±Y, ±Z`) tohumlanan nokta bulutu `BuildConvexHull3` ile üçgen kaplamaya çevrilir. Simpleks doğru veya üçgen kaldıysa düzlem normali/ortonormal taban yönlerinde ek desteklerle üç boyutlu hale getirilir. Orijin başlangıç politopunun dışında kalırsa, en çok ihlal edilen yüz yönünde destek eklenerek politop en fazla 8 denemeyle büyütülür.
- **EPA genişleme:** Her iterasyonda en küçük mesafeli yüz seçilir; o yönündeki destek noktasının yüz düzlemine göre iyileşmesi `kEpaDistanceTolerance = 5.0e-5 m` altındaysa yakınsar. Görünür yüzlerin ufuk kenarları toplanır, görünür yüzler atılıp ufuktan yeni yüzler üretilir. Tekrarlı destek noktası (`kEpaDuplicateToleranceSquared = 1.0e-12 m²`), görünür yüz yokluğu veya ilerleme durması yakınsama sayılır.
- **Sınırlar ve derin iç içe geçme:** `kEpaMaxIterations = 160`; iç mesh `kEpaMaxVertices = 192`, `kEpaMaxFaces = 384` ile sınırlıdır. İterasyon veya kapasite sınırına ulaşılsa bile `CollideDetailed` en küçük mesafeli geçerli yüzü kullanarak sonlu, birim uzunlukta ve sıfır olmayan bir normal ile negatif olmayan derinlik üretir; `epaHitIterationCap = true` bunu bildirir. Normal/depth sonlu değilse kanonik merkez farkı veya +X yedeği kullanılır. Bozuk/dejenere simplekste EPA başlatılamazsa sonuç boş manifolddur; geçerli 3D şekillerde başlangıç politopu garanti edilir.
- **Tanık noktası:** Yakınsayan en iyi yüzün (veya eş düzlemli yüzler içinde en içte kalan ağırlıklı yüzün) barysentrik ağırlıkları A ve B tanık noktalarına uygulanır; temas noktası bu iki tanığın orta noktasıdır. Bu, temas noktasını yüzeyler arasında dengeli tutar.
- **Toleranslar:** `kGjkEpaTolerance = 1.0e-5 m`, `kEpaDistanceTolerance = 5.0e-5 m`, `kEpaFaceTolerance = 1.0e-6 m`, `kEpaInsideTolerance = 1.0e-4 m`, `kGjkEpaTolerance` dışındaki sabitler `src/collision/narrowphase3d.cpp` içinde adlandırılmıştır. `kContactTolerance` 2D ile ortak 3D temas eşiğidir.

### 6. Determinizm, manifold ve API sınırları

- **Deterministik sıra:** GJK simpleks indirgemeleri sabit sıralı dizi indeksleriyle çalışır; EPA yüz/kenar döngüleri dizi sırasıyla ilerler; eşit mesafeli yüz seçiminde ilk indeks korunur. `std::unordered_*`, rastgelelik veya duvar saati kullanılmaz.
- **Manifold sınırı:** `ContactManifold3` en fazla `kMaxManifoldPoints3 = 4` nokta taşır. Nokta sırası üretim sırasına göre sabittir; A/B takasında nokta sırası ve konumları korunur. Tüm temas noktaları dünya uzayındadır ve penetrasyonlar sıfır veya pozitiftir.
- **API:** `Collide` sadece `ContactManifold3` döndürür; `CollideDetailed` ek olarak `NarrowphasePath3` (`None`, `Analytic`, `GjkEpa`), `gjkIterations`, `epaIterations` ve `epaHitIterationCap` sunar. Geçersiz şekil veya sonlu olmayan dönüşüm boş manifold (`None`) döndürür.
- **Kapsam dışı:** 3D dinamik, 3D çözücü/eklemler, 3D CCD, sandbox sahneleri ve statik üçgen mesh bu fazda yoktur; 2D algoritmaları ve testleri değiştirilmemiştir.

## Değerlendirilen alternatifler

- **Yalnızca GJK/EPA, analitik yollar olmadan:** Daha az kod ve tek davranış gibi görünür; ancak küre–küre, küre–kutu ve kapsül çiftlerinde analitik değerlere göre daha yavaş yakınsar, ince/tangent temaslarda sınıflandırma oynar ve kutu–kutu yüz temasında 4 noktalı manifold doğrudan elde edilmez. Analitik yollar fiziksel doğruluğu ve hızı doğrulanmış formüllerle garanti ettiği için seçildi.
- **Tüm çiftler için genel yüz kırpma/çok noktalı manifold:** Hull–hull gibi genel çiftlerde 4 noktalı manifold kalitesi artar; fakat referans yüz seçimi, çoklu temas noktası birleştirme ve feature kalıcılığı Faz 7 kapsamını büyütür ve 3D çözücü olmadan doğrulanması zordur. Faz 7'de genel GJK/EPA tek noktalı bırakıldı, kutu–kutu yüz kırpma 4 noktaya kadar uygulandı; genel çok noktalı manifold ileride ihtiyaç ve ADR ile genişletilebilir.
- **Dynamic AABB tree / BVH geniş faz:** Daha iyi asimptotik sorgu sunabilir; ancak mevcut 2D SAP tasarımının deterministik çıktısı, düşük kurulum maliyeti ve 3D'de de aynı davranışı koruma hedefi nedeniyle ertelendi. Brute-force oracle karşılaştırması SAP ile birebir doğrulandı.
- **EPA'yı sabit küçük tolerans/iterasyonla bırakmak:** Düşük iterasyon cap'i hızlıdır; ancak derin/köşe temaslarında yetersiz yakınsama veya float sliver yüzlerde bozulma riski taşır. 160 iterasyon, 5e-5 m mesafe toleransı, tekrar noktası koruması ve kap fallback'i birlikte seçildi; analytic oracle toleransı (2e-3 m derinlik, 0.995 normal nokta çarpımı) korunur.

## Sonuçlar

### Olumlu

- Küre, kutu, kapsül ve hull çiftleri için tek tip `Shape3` ve `Collide` API'si; destek fonksiyonu, AABB, kütle ve dar faz aynı geometriyi paylaşır.
- Yaygın çiftler analitik olarak hızlı ve doğru; genel konveks çiftler GJK/EPA ile kapsanır. Kutu–kutu yüz teması 4 noktaya kadar deterministik manifold üretir.
- Kanonik A/B sıralaması sayesinde takas simetrisi birebir korunur; rastgele testlerde NaN/sonsuz değer görülmez, iterasyonlar sınırlıdır.
- `Broadphase3` deterministik ve brute-force oracle ile aynı çıktıyı verir; 3D kütle/atalet özellikleri analitik formüllerle doğrulanmıştır.
- Hot path'te heap tahsisi yoktur; GJK/EPA sabit boyutlu `std::array` tamponları kullanır.

### Olumsuz / riskler

- **Genel hull manifold kalitesi:** Hull içeren çiftlerde tek temas noktası döndürülür. Dinamik aşamada yığın kararlılığı için gerekirse çok noktalı genel manifold ayrı bir ADR ile eklenmelidir; bu Faz 7 kapanışını engellemez.
- **EPA float sliver'ları:** 5e-5 m yakınsama eşiği, çok küçük iyileşmelerde oluşan sliver yüzlerin mesh'i bozmasını engeller; buna karşılık derinlik hatası analitik oracle toleransı içinde kalır. Daha sıkı tolerans istenirse double hesap veya daha dayanıklı yüz birleştirme ayrı bir karar gerektirir.
- **Kapsül–kutu iç içe geçmesi:** Merkez doğrusu kutunun içine girdiğinde analitik mesafe sıfırdır ve GJK/EPA yoluna düşülür; bu durumda tek noktalı manifold ve genel hull sınırlamaları geçerlidir.
- **Kanonik sıra maliyeti:** Her `CollideDetailed` çağrısı şekil/dönüşüm karşılaştırması yapar; sabit ve küçük maliyetlidir, ancak dinamik geniş sahnelerde ölçümle izlenmelidir.
- **3D geniş faz ölçeklenmesi:** SAP, çok büyük sahnelerde O(n log n + k) tarama yapar; Faz 8/9 performans bütçeleri ölçümle doğrulanacaktır. Bu fazda 3D dinamik olmadığı için 3D adım bütçesi yoktur.

### Gerçekçilik ve düşük güç etkisi

- SI birimleri, doğru kütle/atalet, destek fonksiyonu ve analitik geometri fiziksel doğruluğu doğrudan destekler; temas sözleşmesi 2D ile aynıdır.
- Analitik yollar en sık çiftlerde GJK/EPA maliyetini ortadan kaldırır; genel yollar sabit kapasiteli tamponlarla tahsis yapmaz. 3D dinamik/çözücü olmadığından bu fazda enerji/CPU bütçesi ölçümü kapsam dışıdır; Faz 8 bütçeleri için temel hazırdır.

## Kanıt

- `tests/unit/math/vec3_test.cpp`: `Vec3` aritmetiği ve sağ el çarpımı, `Mat3` sütun konvansiyonu, `Quat` sağ el kuralı ve tur dönüşü, `Transform3` bileşim/tersine çevirme, `OrthonormalBasis3` sağ el kuralı ve `AABB3` kapsayıcı yüklemleri.
- `tests/unit/collision/shapes3d_test.cpp`: Şekil fabrikalarının açık hata reddi, destek fonksiyonu ve dünya AABB'lerinin analitik geometriyle karşılaştırılması.
- `tests/unit/collision/narrowphase3d_test.cpp`: Küre–küre, küre–kutu, küre–kapsül, kapsül–kapsül, kapsül–kutu ve kutu–kutu analitik yolları; GJK/EPA'nın analitik kutu/küre oracle'larıyla karşılaştırılması; A/B takas simetrisi; rastgele konveks çiftlerde NaN/olmayan normal kontrolü; derin iç içe geçmede iterasyon cap'i ve geçerli normal.
- `tests/unit/collision/broadphase3_test.cpp`: Proxy doğrulama, dokunma sınırları, kanonik sıralı çift üretimi ve rastgele AABB'lerde brute-force oracle eşitliği.
- `tests/unit/collision/mass_properties3d_test.cpp`: Küre, kutu, kapsül ve hull kütle/atalet formülleri; hull'un eşdeğer kutuyla karşılaştırılması; geçersiz yoğunluk/şekil reddi.
- `examples/phase07_collision_3d/main.cpp`: Zorunlu 10 check: `vec3_quat_transform3_roundtrip`, `sphere_sphere_analytic_contact`, `sphere_box_and_capsule_analytic_contacts`, `box_box_face_contact_up_to_four_points`, `gjk_epa_matches_analytic_oracles`, `mass_properties_3d_match_formulas`, `pair_flip_symmetry_randomized_3d`, `broadphase3d_matches_bruteforce_oracle`, `randomized_convex_pairs_no_nan`, `epa_deep_overlap_respects_iteration_cap`.
- Çalıştırma, preset ve sayısal sonuçlar `docs/ROADMAP.md` Faz 7 kanıt alanına işlenir.
