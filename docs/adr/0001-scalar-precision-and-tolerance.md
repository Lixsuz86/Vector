# ADR-001: Scalar Precision and Tolerance Policy

- **Durum:** Kabul edildi
- **Tarih:** 2026-12-22
- **Faz:** Faz 1
- **İlgili dosyalar:** [`include/vectors/math/real.hpp`](../../include/vectors/math/real.hpp), [`docs/ROADMAP.md`](../ROADMAP.md)

## Bağlam

Vectors çekirdeği SI birimleriyle (metre, kilogram, saniye, radyan) çalışır ve 2D'den 3D'ye evrilecektir. Fiziksel doğruluk, kararlılık, determinizm ve düşük güç öncelik sırasına göre tek bir skaler türü ve bu türle yapılan karşılaştırmaların tolerans politikası baştan sabitlenmelidir. Aksi halde her modül kendi `double`/`float` karışımını veya gerekçesiz tolerans sayılarını üretir; determinizm ve test tutarlılığı bozulur.

Faz 1'de `Vec2`, `Rot2`, `Transform2`, `AABB2` ve açı sarma davranışı bu politikaya dayanır. Özellikle `±π` sınırı, float ULP davranışı ve testlerde kullanılan mutlak toleransların adlandırılması gerekir.

## Karar

1. **Tek skaler türü:** Çekirdekte `using Real = float;` kullanılır (`include/vectors/math/real.hpp`). Çekirdek public başlıklarında ve simülasyon hesaplarında `double` ile karışık hesap yapılmaz. Test ve doğrulama oracle'ları karşılaştırma amacıyla `double` kullanabilir.
2. **Matematik sabitleri:** `kPi`, `kTwoPi`, `kHalfPi` `Real` hassasiyetinde adlandırılmış sabitlerdir. Kodda çıplak `3.14159...` sabiti kullanılmaz.
3. **Mutlak tolerans sabitleri:** Toleranslar birimi ve gerekçesiyle adlandırılır:
   - `kMathTolerance = 1.0e-5F`: Birim ölçekli (boyutsuz veya birim büyüklüğünde) vektör, rotasyon ve dönüşüm karşılaştırmaları. 1.0 civarında float ULP yaklaşık `1.2e-7`'dir; `1e-5` kısa işlem zincirlerindeki yuvarlama birikimini (~80 ULP) emer, gerçek hataları gizlemez.
   - `kAngleTolerance = 1.0e-5F` rad (yaklaşık `0.00057°`): Açı sarma ve rotasyon açılarının eşdeğerlik karşılaştırmaları. `±π` sınırında iki açı mutlak farkla değil, `WrapAngle(a - b)` dairesel farkıyla karşılaştırılır.
   - `kPositionTolerance = 1.0e-4F` m: Dünya uzayındaki konum ve uzunluk karşılaştırmaları için politika sabiti. 100 m'de float ULP yaklaşık `7.6e-6` m'dir; `1e-4` m küçük bir marj bırakır. İlerleyen fazlarda çözücüye özel toleranslar gerekiyorsa ayrı adlandırılmış sabitler olarak eklenir; bu sabit sessizce yeniden kullanılmaz.
4. **Karşılaştırma yardımcıları:** `IsNearlyEqual(a, b, tolerance)` ve `IsNearlyZero(value, tolerance)` mutlak farkı karşılaştırır (`|a - b| <= tolerance`). Tolerans negatif olamaz; NaN karşılaştırmaları `false` döner. Kayan nokta değerleri `==` ile karşılaştırılmaz. Bağıl tolerans yalnızca ilgili modülde açıkça tanımlanır; genel varsayılan olarak kullanılmaz.
5. **Açı sarma:** `WrapAngle(radians)` sonucu `[-π, π)` aralığındadır. Tam `+π` değeri `-π`'ye eşlenir; `-π` korunur. Fonksiyon sonlu olmayan girdide (NaN/sonsuzluk) NaN döndürür. `Rot2`, birim karmaşık sayı çifti `(cos, sin)` olarak saklanır; `Rot2::Angle()` `atan2` ile `[-π, π)` aralığında eşdeğer açı döndürür ve `±π` sınırı dairesel karşılaştırmayla test edilir.
6. **Determinizm ve IEEE uyumu:** `-ffast-math`, `/fp:fast` ve IEEE-754 dışı hızlı matematik bayrakları kullanılmaz. Aynı derleme ve girdi için bit düzeyinde determinizm hedeflenir; toleranslar farklı platform/derleyici için eşdeğerlik payıdır.
7. **Tolerans değişikliği:** Adlandırılmış bir toleransı sıkılaştırmak serbesttir; gevşetmek kullanıcı onayı ve yeni bir ADR gerektirir.

## Değerlendirilen alternatifler

- **Çekirdekte `double` kullanmak:** Daha yüksek hassasiyet ve daha geniş koordinat aralığı sağlar; ancak bellek trafiğini ve CPU maliyetini artırır, düşük güç hedefiyle çelişir. Ayrıca ileride 3D/SIMD veri düzeninde tek skaler türü tutarlılığını zorlaştırır. Test oracle'ları `double` kalır.
- **Sabit noktalı aritmetik:** Determinizm güçlüdür; ancak dinamik aralık yetersizdir, trigonometri/kuvvet hesaplarını zorlaştırır ve standart fizik formüllerinden uzaklaşır.
- **Yalnızca bağıl tolerans:** Büyük değerlerde uygundur; sıfır ve sıfıra yakın değerlerde (açılar, duran cisim hızları, birim uzunluk) anlamsızlaşır. Geometrik karşılaştırmalar için adlandırılmış mutlak toleranslar tercih edildi.
- **Açıyı `Rot2` içinde depolamak:** `Angle()` bit düzeyinde daha doğrudan olurdu; fakat nokta dönüşümü ve bileşimde her seferinde `sin/cos` hesaplaması gerekirdi. Simülasyon döngüsü için `(cos, sin)` çifti daha düşük güç maliyetlidir.

## Sonuçlar

### Olumlu

- Tek skaler türü ve adlandırılmış toleranslar tüm modüller ve testler için ortak sözleşme sağlar.
- `Vec2`, `Rot2`, `Transform2`, `AABB2` trivially copyable değer türleri olarak kalır; heap tahsisi yoktur.
- `±π` sınırı ve dairesel karşılaştırma açıkça test edilir.
- Toleranslar birim ve gerekçeyle belgelendiği için "sihirli sayı" oluşmaz.

### Olumsuz / riskler

- `float` sınırlı hassasiyet ve koordinat aralığı sunar; çok büyük dünya koordinatlarında (yüzlerce kilometre) ULP büyür. Bu sınırlama ilerleyen fazlarda dünya ölçeği ve çözücü toleransları belirlenirken dikkate alınmalıdır.
- `Rot2` bileşimi birim uzunlukta küçük yuvarlama sürüklenmesi biriktirebilir; uzun simülasyonlarda gövde açısı `Rot2::FromAngle` ile yeniden kurulmalı veya açıkça yeniden normalize edilmelidir.
- Aşırı büyük açılarda `std::fmod` float hassasiyeti nedeniyle sarma doğruluğu sınırlıdır; makul fiziksel açı aralıkları ve kısa adım birikimi hedeflenir.
- `-0.0` ve `+0.0` gibi işaret farkları sarma sonucunda korunabilir; sayısal değer ve aralık karşılaştırmaları bu farkı ayırt etmez.

### Gerçekçilik ve düşük güç etkisi

Tek duyarlıklı skaler ve `(cos, sin)` rotasyon temsili, simülasyon döngüsünde trigonometri ve bellek trafiğini azaltır. Mutlak toleranslar testlerde ve kabul kapılarında açıkça tanımlandığından doğruluk gerilemeleri gizlenmez; performans için tolerans gevşetilmez.

## Kanıt

- Birim testleri: `tests/unit/math/real_test.cpp`, `vec2_test.cpp`, `rot2_test.cpp`, `transform2_test.cpp`, `aabb2_test.cpp`, `tests/unit/core/handle_test.cpp`.
- Faz doğrulama exe'si: `vectors_phase01_check` (`examples/phase01_math_core/`), 6 check ile `dev`, `release` ve `sanitize` presetlerinde geçti; ayrıntılı sonuçlar `docs/ROADMAP.md` Faz 1 kanıt alanındadır.
- Değer türü ve 3D tip yokluğu kontrolleri unit testlerde ve check exe'sinde `static_assert` ile; sınır testleri `±π` ve periyot girdileriyle doğrulanır.
