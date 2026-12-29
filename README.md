# Vectors

Vectors, C++20 ile yazılan, render bağımsız (headless), **2D'de başlayıp 3D'ye evrilen**, **gerçekçi fiziği düşük güç tüketimiyle** birleştirmeyi hedefleyen bir katı cisim fizik motorudur.

- Kurallar: [`AGENTS.md`](AGENTS.md)
- Yol haritası: [`docs/ROADMAP.md`](docs/ROADMAP.md)

## Mevcut durum

**Faz 9 — 3D CCD, sağlamlaştırma ve v1.0 (M4)** tamamlandı; sürüm **1.0.0**: 3D öteleme CCD'si (`MotionQuality::{Discrete, Continuous}`, `Body3Def::motionQuality`, `World3::SetMotionQuality`; destek fonksiyonuna dayalı Minkowski CSO üzerinde muhafazakâr ilerleme, ADR-008), 100 rastgele 3D sahne × 120 adım NaN/sonsuz fuzz'ı, deterministik replay hash'i, 30 saniyelik 10 kutuluk 3D yığın kararlılığı, ısınma sonrası 300 aktif adımda sıfır heap tahsisi, `vectors_bench` 3D senaryoları (`dense_500_bodies_3d`, `resting_200_bodies_3d`, `ccd_bullets_3d`) ve güncel `docs/benchmarks.md`; `docs/API_3D.md`, ADR-008, `docs/RELEASE_NOTES_v1.0.0.md` ve `examples/phase09_release_3d/README.md` yayımlandı. `vectors_phase09_check` 9 zorunlu check'i Release'de `9 passed, 0 failed, 0 skipped` (500 cisim 6.3173 ms/adım <= 8.0 ms, uyuyan 3D sahne %0.01 <= %20, 300 adımda 0 tahsis) ile geçer; `dev`/`release`/`sanitize` CTest 175/175 yeşildir. Dönme kaynaklı CCD tünellemesi v1.0'da kapsam dışıdır ve sürüm notlarında belgelenmiştir.

Faz 8 (M3) temeli korunur: `World3`/`Body3`, 3D sıralı impuls temas çözücüsü (sıcak başlangıç, iki dik teğetli Coulomb sürtünme piramidi, restitution, split impulse, `kVelocityIterations3D = 40`), ada tabanlı uyku ve `WorldStats`; `BallSocket`, `Hinge`, `Slider`, `Distance` ve `Fixed` 3D eklemleri (limit, motor, `collideConnected`, sıcak başlangıç); ışın (ray cast) ve AABB sorguları; `World3::DrawDebug`; `vectors_sandbox_3d` ve `Renderer3D`; ayrıntı `docs/ROADMAP.md` ve `docs/adr/`.

## Gereksinimler

- CMake >= 3.25
- Ninja
- C++20 destekleyen derleyici (GCC, Clang veya MSVC)
- Git ve ilk configure sırasında GitHub erişimi (Catch2 v3.8.1, GLFW 3.4 ve GLAD v2.0.8 `FetchContent` ile indirilir)
- Sandbox için OpenGL 3.3 Core sürücüsü; GLAD üretimi için Python + jinja2 (yalnızca configure zamanında)

`sanitize` preset'i ASan/UBSan için `clang++` kullanır. Farklı bir araç zinciriyle çalıştırmak için configure komutuna `-DCMAKE_CXX_COMPILER=<derleyici>` eklenebilir; MinGW GCC'de ASan çalışma zamanı bulunmadığından bu preset varsayılan olarak Clang seçer. Clang'ın Windows ASan çalışma zamanı DLL'i build sırasında `build/sanitize/bin/` yanına kopyalanır. MSVC debug CRT ile Clang ASan birlikte çıkışta yanlış pozitif üretebildiği için bu preset `RelWithDebInfo` kullanır.

## Build, test ve faz doğrulaması

```powershell
# Geliştirme (Debug)
cmake --preset dev
cmake --build --preset dev
ctest --preset dev --output-on-failure

# Release (performans bütçeleri burada zorunludur)
cmake --preset release
cmake --build --preset release
ctest --preset release --output-on-failure

# Sanitizerlar (Clang, RelWithDebInfo + ASan/UBSan)
cmake --preset sanitize
cmake --build --preset sanitize
ctest --preset sanitize --output-on-failure
```

Faz sonu kontrol exe'si (örnek: Faz 9):

```powershell
.\build\dev\bin\vectors_phase09_check.exe
.\build\dev\bin\vectors_phase09_check.exe --list
.\build\dev\bin\vectors_phase09_check.exe --seed 12345
.\build\release\bin\vectors_phase09_check.exe
```

Belirli bir fazın CTest testleri: `ctest --preset dev -L phase09 --output-on-failure`.

Benchmark (Release, ayrıntı [`docs/benchmarks.md`](docs/benchmarks.md)):

```powershell
cmake --build --preset release --target vectors_bench
.\build\release\bin\vectors_bench.exe
.\build\release\bin\vectors_bench.exe --list
.\build\release\bin\vectors_bench.exe --scenario dense_1000_bodies
.\build\release\bin\vectors_bench.exe --scenario dense_500_bodies_3d
.\build\release\bin\vectors_bench.exe --scenario resting_200_bodies_3d
.\build\release\bin\vectors_bench.exe --scenario ccd_bullets_3d
```

Belgeler: [`docs/API_2D.md`](docs/API_2D.md) ve [`docs/API_3D.md`](docs/API_3D.md) (İngilizce public API), [`docs/RELEASE_NOTES_v1.0.0.md`](docs/RELEASE_NOTES_v1.0.0.md), [`docs/benchmarks.md`](docs/benchmarks.md), [`docs/ROADMAP.md`](docs/ROADMAP.md), [`docs/adr/`](docs/adr/).

Görsel sandbox (yalnızca public API, OpenGL 3.3 Core + GLFW + GLAD; ayrıntı `sandbox/README.md`):

```powershell
cmake --build --preset dev --target vectors_sandbox vectors_sandbox_3d
.\build\dev\bin\vectors_sandbox.exe --scene phase03_stack
.\build\dev\bin\vectors_sandbox.exe --scene phase04_pendulum
.\build\dev\bin\vectors_sandbox.exe --scene phase05_bullets
.\build\dev\bin\vectors_sandbox.exe --scene phase06_2d_gallery
.\build\dev\bin\vectors_sandbox.exe --smoke
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_stack
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_pyramid
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_ragdoll
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_hinge_motor
.\build\dev\bin\vectors_sandbox_3d.exe --smoke
```

2D sandbox `vectors_sandbox`, 3D sandbox ise ayrı `vectors_sandbox_3d` exe'sidir. `VECTORS_BUILD_SANDBOX=OFF` ile iki sandbox hedefi birlikte kapatılabilir. Sandbox görsel demodur; resmi doğrulama headless check ve testlerdedir.

Tüm check exe'leri `build/<preset>/bin/` altına yazılır ve CTest'e `phaseNN.check` adıyla kaydolur. Check exe'si sözleşmesi `AGENTS.md` §9'da, her fazın zorunlu check listesi `docs/ROADMAP.md`'dedir.

## Lisans

Bu proje çift lisanslıdır: kullanıcı aşağıdaki lisanslardan birini seçebilir.

- [MIT Lisansı](LICENSE-MIT)
- [Apache Lisansı 2.0](LICENSE-APACHE)

SPDX kimliği: `MIT OR Apache-2.0`

## Çevrimdışı bağımlılıklar

Catch2 kaynağı `FetchContent` ile `v3.8.1`, GLFW `3.4` ve GLAD `v2.0.8` etiketlerinden çekilir. İnternet yoksa kaynaklar önceden indirilip configure sırasında `-DFETCHCONTENT_SOURCE_DIR_CATCH2=<yerel-yol>`, `-DFETCHCONTENT_SOURCE_DIR_GLFW=<yerel-yol>` ve `-DFETCHCONTENT_SOURCE_DIR_GLAD=<yerel-yol>` verilebilir; çekirdek kütüphane `vectors` yalnızca C++ standart kütüphanesini kullanır, render bağımlılıkları yalnızca sandbox katmanındadır.

## Depo düzeni

```text
include/vectors/     Public API başlıkları
src/                 Kütüphane uygulaması
cmake/               Ortak CMake yardımcıları
tests/               Catch2 birim, senaryo, fuzz ve destek dosyaları
examples/common/     Faz check exe'lerinin ortak harness'ı
examples/phaseNN_*/  Her fazın check exe'si ve README'si
docs/                Yol haritası ve ADR'ler
sandbox/             Görsel demo (Faz 3'ten itibaren)
benchmarks/          Benchmark hedefleri (Faz 6'dan itibaren)
tools/               Snapshot dosya G/Ç yardımcı kütüphanesi (Vectors::tools)
```
