# ADR-009: 2D snapshot formatı, `DebugDraw` callback sınırı ve `tools/` dosya G/Ç katmanı

- **Durum:** Kabul edildi
- **Tarih:** 2026-12-24
- **Faz:** Faz 6
- **İlgili dosyalar:** `include/vectors/world/snapshot.hpp`, `include/vectors/world/debug_draw.hpp`, `include/vectors/world/world.hpp`, `src/world/snapshot_codec.hpp`, `src/world/world.cpp`, `tools/snapshot_io.hpp`, `tools/snapshot_io.cpp`, `tests/unit/dynamics/snapshot_test.cpp`, `tests/unit/dynamics/debug_draw_test.cpp`, `tests/unit/tools/snapshot_io_test.cpp`, `examples/phase06_performance_2d/main.cpp`, `sandbox/main.cpp`

> Not: ADR-006–008 tabloda Faz 7–9 için rezerve edilmiştir; bu nedenle Faz 6 kararı ADR-009 olarak numaralandırılmıştır.

## Bağlam

Faz 6, 2D motoru üretim kullanımına hazırlarken üç yeni sınır getirir: (1) dünyanın deterministik olarak kaydedilip geri yüklenebilmesi (snapshot/replay), (2) çekirdekten render bağımsız debug geometrisi yayınlanması (`DebugDraw`), (3) snapshot dosyalarının okunup yazılabilmesi. `AGENTS.md` §4 çekirdekte dosya G/Ç, render ve platform servislerini yasaklar; `vectors` yalnızca C++ standart kütüphanesine bağlı kalmalıdır. Snapshot'ın sıcak yolu etkilememesi, yüklemenin hatalı veride dünyayı bozmaması ve replay'in bit düzeyinde deterministik olması gerekir.

## Karar

### 1. Bellek içi snapshot (`World::SaveSnapshot` / `World::LoadSnapshot`)

- Snapshot, `kSnapshotFormatVersion = 1` sürümlü, little-endian, `VECTSNAP` magic'li (16 bayt header: magic + version + flags) ve sonunda 64-bit FNV-1a checksum bulunan ham bayt tamponudur.
- İçerik: yerçekimi, gövde slot tablosu (generation/freeHead/alive), canlı gövdelerin tüm alanları (şekil, malzeme, `Rot2` cos/sin bit deseni, hızlar, damping, kütle/eylemsizlik/COM, kuvvet/tork, filtre, tür, `motionQuality`, sensör, uyku ve aktiflik), uyku sayaçları, eklem slot tablosu ve tüm `JointRecord` alanları (birikmiş impulslar dahil), önceki temas çiftleri (`previousTouching`) ve sıcak başlangıç önbelleği (`previousCache`). Geçici temas görünümleri, olaylar, kısıtlar, geniş faz çiftleri ve istatistikler dahil edilmez.
- Serbest (pasif) gövde slotları yalnızca başlık alanlarıyla yazılır; varsayılan kurulmuş şekil/yoğunluk doğrulaması yapılmaz.
- `LoadSnapshot` önce yapıyı ayrıştırır (kesik veri `TruncatedData`), sonra checksum doğrular (`InvalidData`); geçici bir `Impl` üzerinde tüm doğrulamaları tamamlar ve ancak başarıda dünyaya taşır. Hata halinde mevcut dünya hiç değişmez. Yüklemede istatistikler yeniden hesaplanır, eklem görünümleri yenilenir ve rezervasyonlar yapılır.
- `Rot2::FromCosSin(cos, sin)` trigonometrik tur olmadan bit düzeyinde geri yükleme sağlar; `HandlePool` slot tablosuna erişim `World` dostluğu ile sınırlıdır.

### 2. `DebugDraw` callback sınırı

- `DebugColor` paketli `0xRRGGBBAA` değeridir; varsayılan renkler `kDebugColor*` sabitleridir. `DebugDrawOptions` seçim bayraklarını (şekil, AABB, temas, normal, eklem, hız, COM, uyku durumu) ve ölçekleri (metre cinsinden) taşır.
- `DebugDraw` iki fonksiyon işaretçisi (`line`, `point`) ve `userData` içerir. `World::DrawDebug` slot sırasıyla deterministik geometri yayınlar, callback dışında tahsis yapmaz; callback yoksa no-op olur. Çekirdek hiçbir render/pencere API'si çağırmaz.
- Sandbox'taki `DrawDebugOverlay`, şekil/AABB/eklem/temas çizimini bu public callback üzerinden yapar; renderer yalnızca callback'i tüketir.

### 3. Dosya G/Ç'si `tools/` katmanında

- `tools/` altında `vectors_tools` (`Vectors::tools`) statik kütüphanesi `snapshot_io.{hpp,cpp}` ile `SaveSnapshotFile` / `LoadSnapshotFile` sunar. Hata türü `SnapshotIoError` (`OpenFailed`, `ReadFailed`, `WriteFailed`, `FileTooLarge`, `InvalidSnapshot`) ve `SnapshotError` yönlendirmesidir; 64 MiB üst sınır uygulanır.
- Check exe'leri yalnızca `vectors` + `vectors_example_common` kullanabildiği için dosya G/Ç ayrı Catch2 birim testiyle (`tests/unit/tools/snapshot_io_test.cpp`) doğrulanır; `vectors` hedefi dosya sistemi bağımlılığı kazanmaz.
- `VECTORS_BUILD_TOOLS` seçeneği (varsayılan `ON`) ile kapatılabilir; root CMake `tools/` dizinini `tests/`'ten önce ekler.

### 4. Hot path optimizasyon ilkeleri

- Geniş fazda sıralı proxy kimliği (`sortedIds_`) ve `std::sort`; dar fazda public doğrulamayı koruyan, iç `detail::CollideTrusted`/`ComputeWorldAabbTrusted` hızlı yolu; `ReserveForCount` ile sınırlı çift/temas/cache rezervasyonu kullanılır. Optimizasyonlar yalnızca `World::Step` içindedir, public API sözleşmesini değiştirmez ve hash'lerle fiziksel çıktının korunduğu kanıtlanır.

## Değerlendirilen alternatifler

- **Snapshot'ı `#include <fstream>` ile çekirdeğe koymak:** En basit görünür, ancak §4 dosya G/Ç yasağını ihlal eder ve bağımlılık sınırını bozar. Reddedildi.
- **Metin/JSON snapshot:** İnsan tarafından okunabilir, fakat float bit desenlerini tam korumak, boyut ve parse determinizmini sağlamak için ek kütüphane/dil gerekir. İkili little-endian + checksum seçildi.
- **Tüm slotları şekil/yoğunlukla yazmak:** Pasif slotlar için sözleşme dışı varsayılan veriler taşır; yalnızca başlık yazımı daha kompakt ve doğrulama-temizdir.
- **Debug çizimini sandbox'ta doğrudan dünya verisinden üretmeye devam etmek:** Render bağımsız test edilemez ve başka tüketiciler public API üzerinden debug geometrisi alamaz. `DebugDraw` callback'i seçildi.
- **Snapshot dosya G/Ç'sini check exe'sine gömmek:** Check exe'si yalnızca public `vectors` + ortak harness kullanabilir; dosya işini `tools/` + unit test katmanına ayırmak sınırları korur.

## Sonuçlar

### Olumlu

- Snapshot bit düzeyinde round-trip yapar; yüklenen dünyanın devamı orijinalle aynı state hash'ini verir. Hata yolları dünyayı değiştirmez.
- Debug geometrisi render bağımsız, deterministik ve sıfır tahsislidir; sandbox public API'yi kullanır.
- Çekirdek bağımlılıksız kalır; dosya G/Ç'si izole `tools` hedefindedir.
- Hot path optimizasyonları fiziksel çıktıyı değiştirmeden 1000 cisimli sahnede 4.0 ms/adım bütçesini rahatça karşılar ve tahsis etmez.

### Olumsuz / riskler

- Snapshot formatı v1'dir; ileride alan eklenirse `kSnapshotFormatVersion` yükseltilmeli ve eski sürümler açıkça reddedilmelidir (şu anda yalnızca v1 desteklenir).
- Checksum bozulmaları yakalar; kötü niyetli girdiye karşı güvenlik doğrulaması değildir, ancak ayrıştırma tüm uzunluk/indeks/tür alanlarını sınırlar ve geçici `Impl` üzerinde çalışır.
- `ReserveForCount` büyük dünyalarda `count * 32` slot ayırır; tüm cisimlerin üst üste olduğu patolojik sahnede ilk adımda bir kez büyüyebilir (kod yorumunda belgeli).
- Snapshot, geçici son adım temas görünümlerini taşımaz; yüklemeden hemen sonra `Contacts()` boştur, ilk `Step` sonrası dolar.

### Gerçekçilik ve düşük güç etkisi

- Snapshot/replay çözücü durumunu (uyku sayaçları ve sıcak başlangıç impulsları dahil) tam koruduğu için devam simülasyonu bit düzeyinde aynıdır; fiziksel yaklaşımlar değişmez.
- Uyuyan dünyada erken çıkış korunur; snapshot ve debug draw adım yoluna girmez. 1000 cisimlik yoğun sahnede ısınma sonrası `Step` sıfır heap tahsisi yapar.

## Kanıt

- `tests/unit/dynamics/snapshot_test.cpp`: tam state round-trip ve 120 adım deterministik devam, slot yeniden kullanımı/generation korunumu, boş/yanlış magic/versiyon/flags/kesik/bozuk girdilerde hata ve dünyanın değişmemesi.
- `tests/unit/dynamics/debug_draw_test.cpp`: eksik callback no-op, slot sırası/şekil geometrisi/renkler, uyku rengi seçeneği, AABB/eklem/hız/COM çizimi ve temas nokta/normalleri.
- `tests/unit/tools/snapshot_io_test.cpp`: dosya round-trip + 60 adım hash eşitliği, eksik dosya, yazma/açma hatası, boş dosya, bozuk dosya ve boyut sınırı sabiti.
- `examples/phase06_performance_2d/main.cpp`: `snapshot_replay_deterministic` ve diğer beş zorunlu Faz 6 check'i.
- Sayısal sonuçlar `docs/benchmarks.md` ve `docs/ROADMAP.md` Faz 6 kanıt alanında kayıtlıdır.
