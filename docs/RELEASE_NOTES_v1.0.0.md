# Vectors v1.0.0 — Sürüm Notları

**Tarih:** 2026-12-29
**Kapsam:** 2D ve 3D katı cisim fiziği, headless C++20 kütüphanesi (`vectors`).
**Kilometre taşı:** M4 — 3D Production-Ready.

Vectors v1.0.0, Faz 0–9 boyunca inşa edilen 2D ve 3D çekirdeği tek kararlı
sürümde birleştirir. Çekirdek kütüphane yalnızca C++20 standart kütüphanesine
bağlıdır; render, pencere ve dosya G/Ç yardımcıları çekirdek dışındadır.

## Öne çıkanlar

- **3D sürekli çarpışma algılama (Faz 9, ADR-008):** `MotionQuality::Continuous`
  artık 3D'de de çalışır. Küre, kutu, kapsül ve konveks hull cisimleri, statik,
  kinematic ve dinamik hedeflere (döndürülmüş ince duvarlar dahil) karşı
  öteleme hareketinde tünellemeden çarpışır. `Body3Def::motionQuality`,
  `Body3::motionQuality` ve `World3::SetMotionQuality` public API'ye eklendi.
- **3D sağlamlaştırma:** 100 rastgele 3D sahne × 120 adım NaN/sonsuz/patlama
  fuzz'ı, sabit tohumlu deterministik replay hash'i, 10 kutuluk 3D yığının 30
  saniyelik kararlılığı ve ısınma sonrası 300 adımda sıfır heap tahsisi
  doğrulandı.
- **3D final bütçeleri:** Release'de 500 dinamik cisimli yoğun 3D sahne
  `<= 8.0 ms/adım`; uyuyan 3D sahne adımı aktif halinin `<= %20`'si ve
  `solvedContactConstraints == 0`, `awakeBodies == 0`.
- **Benchmark genişletmesi:** `vectors_bench` artık 3D yoğun (`dense_500_bodies_3d`),
  uyuyan (`resting_200_bodies_3d`) ve CCD (`ccd_bullets_3d`) senaryolarını da
  içerir; tüm sonuçlar `docs/benchmarks.md`'de kayıtlıdır.
- **Dokümantasyon:** [`docs/API_3D.md`](API_3D.md) 3D public API başvurusu,
  [`docs/adr/0008-3d-continuous-collision.md`](adr/0008-3d-continuous-collision.md)
  3D CCD kararı ve `examples/phase09_release_3d/README.md` faz check rehberi
  yayımlandı.

## 2D ve 3D yetenek özeti

- **2D:** `World`/`Body`, daire/kutu/konveks çokgen şekiller, Sweep-and-Prune
  geniş faz, SAT + kenar kırpma dar faz, sıralı impuls + sıcak başlangıç +
  Coulomb sürtünmesi + split impulse çözücü, `Distance`/`Revolute`/`Prismatic`/
  `Weld` eklemleri, filtre/sensör/olaylar, ada tabanlı uyku, `RayCast` ve
  `QueryAabb`, 2D öteleme CCD'si, sürümlü snapshot/replay (ADR-009), public
  `DebugDraw`, `Vectors::tools` snapshot dosya G/Ç'si.
- **3D:** `World3`/`Body3`, küre/kutu/kapsül/konveks hull şekilleri ve kütle
  özellikleri, 3D Sweep-and-Prune geniş faz, analitik yollar + GJK/EPA dar faz
  (4 noktaya kadar kutu–kutu manifoldu), iki teğetli Coulomb sürtünme piramidi
  ile 3D sıralı impuls çözücü (`kVelocityIterations3D = 40`),
  `BallSocket`/`Hinge`/`Slider`/`Distance`/`Fixed` eklemleri (limit, motor,
  `collideConnected`), `RayCast`/`QueryAabb`, `World3::DrawDebug`, 3D öteleme
  CCD'si.

## Bilinen sınırlamalar (v1.0)

- **Dönme kaynaklı CCD yoktur:** Hızlı dönen ince cisimlerin uçları bir adım
  içinde engelden geçebilir. Öteleme CCD'si dönüşü aynı kırpılmış fraksiyonla
  entegre eder, ancak sürekli açısal süpürme yapmaz. Tam dönmeli CCD v1.0
  sonrası adaydır.
- Genel GJK/EPA konveks çiftleri tek noktalı manifold üretebilir; kutu–kutu
  için 4 noktaya kadar manifold ve analitik küre/kutu/kapsül yolları mevcuttur.
- 3D eklemlerde ayrı konum çözücüsü yoktur; hız seviyesinde Baumgarte
  stabilizasyonu kullanılır.
- Statik üçgen mesh/heightfield, yumuşak cisim, sıvı, kumaş, dinamik konkav
  şekiller, çok iş parçacıklı çözücü ve SIMD'ye özel optimizasyonlar v1.0
  kapsamı dışındadır (`docs/ROADMAP.md` §6 ve §10).
- 3D snapshot/replay dosya formatı v1.0'da yoktur; snapshot API'si 2D içindir.

## Doğrulama

- `dev`, `release` ve `sanitize` presetlerinde tüm CTest paketi (`phase00..09`
  check'leri + birim/senaryo/fuzz testleri) yeşil.
- `vectors_phase09_check` zorunlu 9 check'i Release'de `9 passed, 0 failed,
  0 skipped`; `dev`/`sanitize`'da yalnızca iki `[perf]` süre eşiği `[SKIP]`
  (`7 passed, 0 failed, 2 skipped`).
- Ayrıntılı kanıt ve ölçümler `docs/ROADMAP.md` Faz 9 kanıt alanında ve
  `docs/benchmarks.md`'de kayıtlıdır.
