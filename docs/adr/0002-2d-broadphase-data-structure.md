# ADR-002: 2D geniş faz veri yapısı

- **Durum:** Kabul edildi
- **Tarih:** 2026-12-22
- **Faz:** Faz 2
- **İlgili dosyalar:** `include/vectors/collision/broadphase.hpp`, `src/collision/broadphase.cpp`, `tests/unit/collision/broadphase_test.cpp`, `examples/phase02_collision_2d/main.cpp`

## Bağlam

Faz 2'de 2D geniş faz, dar faza aday çiftleri elemesi gerekir. Çıktı, brute-force oracle ile birebir aynı çift kümesini içermeli; her çift kanonik sırada bir kez yayımlanmalı ve aynı girdi için deterministik olmalıdır. Hedef, dinamik ve statik cisimlerin bulunduğu, temas yoğun olabilen ve 200–1000 cisim ölçeğine kadar ölçeklenecek bir 2D motordur. Ortam tek iş parçacıklıdır; hot path'te heap tahsisi, sırasız kapsayıcı ve rastgelelik yoktur. `World` ve dinamik henüz mevcut değildir; bu karar yalnızca geniş faz yapısını ve sözleşmesini bağlar.

Aday yapılar Sweep-and-Prune (SAP) ve dinamik AABB ağacıdır (ör. Box2D tarzı BVH). Her ikisi de başlangıçta temiz bir AABB listesi alır ve örtüşen çiftleri üretir.

## Karar

**Sweep-and-Prune (X ekseni üzerinde kalıcı sıralı uç noktalar)** kullanılır:

- `Broadphase`, `(id, AABB2)` proxy'lerini bitişik bir vektörde tutar. Kimlikler çağırandan gelir; bugünkü API `AddProxy`, `UpdateProxy`, `RemoveProxy`, `Clear` ve `Reserve` işlemlerini açıklar.
- `ComputePairs`, proxy'leri X eksenindeki başlangıç noktasına göre kararlı insertion sort ile sıralar; eşitlikte kimlik artan sırası belirleyicidir. Sıralı eksen boyunca tarama, `min.x` değeri mevcut `max.x` değerini geçtiğinde durur ve Y ekseninde kapsayıcı (dokunma dahil) örtüşme sınar.
- Her örtüşen çift `PairKey{first, second}` biçiminde `first < second` ve sıralı çıktı sağlanarak bir kez yayımlanır. Çift vektörü her hesaplamada temizlenir; çağıran tamponu yeniden kullanabilir.
- Kenar dokunması (`min.x <= other.max.x` ve `min.y <= other.max.y`) örtüşme sayılır; `AABB2::Overlaps` ile aynı kapsayıcı semantiktir.
- Sıralama için `order_` üye tamponu `Reserve` ile önceden ayrılır; `ComputePairs` sırasında yeni heap tahsisi yapılmaz (çağıranın `outPairs` kapasitesi yeterliyse).
- Geçersiz veya NaN içeren AABB'ler ve yinelenen kimlikler açık `false` dönüşüyle reddedilir.

Oracle, test ve check katmanında `O(n^2)` brute-force taramasıdır; üretim kodu bu oracle'ı kullanmaz. Oracle bağımsız bir doğrulama aracı olarak korunur.

## Değerlendirilen alternatifler

- **Dinamik AABB ağacı (BVH):** Güncelleme ve sorgu karmaşıklığı ortalama `O(log n)` olup büyük, seyrek ve çok sayıda hareketli proxy içeren sahnelerde SAP'ten daha öngörülebilir olabilir. Buna karşılık düğüm havuzu, yeniden düzenleme/dengelenme politikası, proxy taşıma maliyeti ve bellek ayak izi daha karmaşıktır; `World` ve güncelleme sıklığı ölçülmeden bu karmaşıklığı doğrulayacak veri yoktur. Determinizm için ağaç döngü sırası ve tahsis politikası ayrıca sabitlenmelidir. Bu nedenle Faz 2'de seçilmedi; ölçüm Faz 6'da SAP'in darboğaz olduğunu gösterirse yeni bir ADR ile değerlendirilebilir.
- **Brute-force üretim yapısı:** Basit ve oracle ile birebir aynıdır; ancak 200–1000 cisim ve temas yoğun sahnelerde `O(n^2)` çift denemesi düşük güç bütçesiyle çelişir. Yalnızca oracle olarak tutulur.

## Sonuçlar

### Olumlu

- Kısa, deterministik ve tek iş parçacıklı uygulama; sıralı çıktı ve dokunma semantiği `AABB2` ile tutarlıdır.
- `Reserve` sonrası sıralama tamponu için tahsis yapılmaz; proxy verisi bitişik tutulur.
- Brute-force oracle ile doğrudan karşılaştırma mümkündür; oracle check ve unit testlerde bağımsız referanstır.
- Gelecekteki `World` ve uyku filtreleri için proxy listesi ve çift üretimi ayrı bir katman olarak kalır.

### Olumsuz / riskler

- `UpdateProxy` ve `RemoveProxy` doğrusal kimlik taraması yapar; büyük sahnelerde güncelleme maliyeti belirginleşirse Faz 6'da profilleme sonrası indeksleme eklenmelidir.
- Tek eksenli SAP, X ekseninde tamamen ayrık ama Y'de yoğun sahnelerde verimlidir; her iki eksende büyük ve sürekli kayan sahnelerde tam yeniden sıralama maliyeti artabilir. Kalıcı sıralı uç noktalar ve hareketli boyut güncellemeleri Faz 3/6'da `World` entegrasyonuyla ölçülmelidir.
- Çağıranın `outPairs` kapasitesi yetersizse çıktı vektörü tahsis edebilir; sıfır tahsis garantisi çağıranın kapasiteyi önceden ayırmasına bağlıdır.

### Gerçekçilik ve düşük güç etkisi

Bu karar fiziksel doğruluğu değiştirmez; yalnızca aday çift kümesini üretir. Çıktı oracle ile birebir aynı olduğundan dar faza giren çiftler eksiksiz ve tekildir. Sıralı bitişik depolama ve önceden ayrılmış sıralama tamponu bellek trafiğini düşük tutar; tam yeniden sıralama maliyeti Faz 6 bütçe ölçümleriyle doğrulanacaktır.

## Kanıt

- `tests/unit/collision/broadphase_test.cpp`: proxy doğrulama, dokunma sınırları, kanonik tekrar yokluğu, 40 rastgele sahnede brute-force oracle karşılaştırması ve proxy kaldırma sonrası karşılaştırma.
- `examples/phase02_collision_2d/main.cpp`: `broadphase_matches_bruteforce_oracle` check'i 30 rastgele sahnede oracle eşitliğini, tekrar olmadığını, tekrar oynatımda determinizmi ve silme sonrası eşitliği doğrular.
- `CTest` hedefi `phase02.check`; ayrıntılı sonuçlar `docs/ROADMAP.md` Faz 2 kanıt alanındadır.
