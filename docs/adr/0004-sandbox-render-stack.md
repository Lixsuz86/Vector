# ADR-004: Sandbox 2D render yığını (OpenGL 3.3 Core + GLFW + GLAD)

- **Durum:** Kabul edildi
- **Tarih:** 2026-12-22
- **Faz:** Faz 3
- **İlgili dosyalar:** `sandbox/CMakeLists.txt`, `sandbox/main.cpp`, `sandbox/renderer.hpp`, `sandbox/renderer.cpp`, `sandbox/README.md`, `CMakeLists.txt`, `CMakePresets.json`

## Bağlam

Faz 3'te 2D dinamik sahnenin görsel olarak incelenebilmesi için `phase03_stack`, `phase03_ramp` ve `phase03_restitution` sahnelerini çizen, sabit adımlı bir sandbox gerekir. Çekirdek `vectors` kütüphanesi render bağımsız ve yalnızca C++ standart kütüphanesine bağlı kalmalıdır; pencere, OpenGL ve bağımlılıklar yalnızca `sandbox/` katmanında izole edilmelidir.

Roadmap'in bağımlılık onayı Catch2 ve ADR ile seçilen sandbox render kütüphanesini kapsar (AGENTS.md §3). Sandbox görsel demodur; resmi kanıt headless check exe'si ve testlerdir. Platform önceliği Windows, hedefler MSVC/Clang/GCC'dir. Hot path'te platform bağımlılığı ve gereksiz büyük kütüphaneler istenmez.

## Karar

Sandbox render yığını **OpenGL 3.3 Core + GLFW 3.4 + GLAD v2.0.8** olarak seçilir ve yalnızca `sandbox/` hedefinde kullanılır:

- **GLFW 3.4** pencereden bağımsız (headless) `--smoke` modu dahil olmak üzere OpenGL 3.3 Core bağlamı, giriş olayları ve zamanlama sağlar. `FetchContent` ile `3.4` etiketine pinlenir; doküman, test, örnek ve kurulum hedefleri kapatılır (`GLFW_BUILD_DOCS/TESTS/EXAMPLES/INSTALL/WAYLAND OFF`).
- **GLAD v2.0.8** OpenGL 3.3 Core için `glad_add_library(vectors_glad STATIC REPRODUCIBLE API gl:core=3.3)` ile üretilir. GLAD'in C kaynaklarını derlemek için CMake projesinde `C` dili etkinleştirilmiştir; bu yalnızca sandbox/GLAD tarafını etkiler. Python + jinja2 yalnızca yapılandırma zamanında generator olarak kullanılır.
- **`vectors_sandbox`** hedefi `Vectors::vectors` public API'sine, `glfw` hedefine ve `vectors_glad` hedefine bağlanır. `vectors` kütüphanesi bu bağımlılıkları görmez. `VECTORS_BUILD_SANDBOX` seçeneği (varsayılan `ON`) ile tamamen kapatılabilir.
- Sandbox yalnızca public API'yi kullanır; `renderer` sınıfı batched 2B debug çizimi (dolgulu şekiller, dış çizgiler, AABB, geniş faz çift çizgileri, temas noktası çarpıları ve normal okları) tek ortografik shader ile çizer.
- Zaman yönetimi sandbox'tadır: `glfwGetTime()` tabanlı accumulator sabit `1/60 s` adımlarını sürer (`kMaxFrameTime = 0.25 s`, `kMaxSubSteps = 8` ile kırpılır); çekirdek duvar saati okumaz.
- Sandbox üç sahneyi destekler: `phase03_stack`, `phase03_ramp`, `phase03_restitution`. `--scene <ad>` seçimi ve `--smoke` modu vardır; `--smoke` gizli pencere açar, her sahneyi 120 adım ilerletir, çizim yapar ve `glGetError() == GL_NO_ERROR` ile OpenGL 3.3 bağlamını doğrular.

## Değerlendirilen alternatifler

- **SDL2 + OpenGL:** SDL2 bu geliştirme ortamında MSYS2'de kurulu olarak bulunsa da depo bağımlılığı olarak sistem kurulumuna güvenmek deterministik değildir; ayrıca ses/girdi/IO gibi sandbox'ın ihtiyaç duymadığı geniş bir yüzey getirir. GLFW yalnızca pencere/OpenGL bağlamı/olaylara odaklanır, küçük ve zlib lisanslıdır; `FetchContent` ile pinlenebilir. Bu nedenle SDL2 seçilmedi.
- **GLFW + GLEW:** GLEW eski bir API yükleyicisidir ve OpenGL 3.3 Core için üretim/doğrulama esnekliği GLAD2'ye göre daha sınırlıdır. GLAD2 aynı depodan tek komutla üretime izin verir ve `REPRODUCIBLE` ile deterministik çıktı sağlar; GLEW seçilmedi.
- **Doğrudan Win32 + WGL:** Ek bağımlılık getirmez, ancak platforma özgüdür; MSVC/Clang/GCC ve Windows dışı hedeflerle uyumsuzdur ve pencere/olay kodu büyür. Reddedildi.
- **Yazılımsal (CPU) rasterizer:** GPU sürücüsü gerektirmez, fakat çizim kodunun çoğu yeniden yazılır; OpenGL 3.3 Core hedefiyle gerçek bir GPU debug yolu sağlanmaz. Reddedildi.
- **Dear ImGui gibi UI katmanı:** Temel debug çizimi ve klavye kontrolleri için gereksiz ek bağımlılık ve karmaşıklık getirir. İhtiyaç doğarsa ayrı ADR ile değerlendirilebilir; reddedildi.

## Sonuçlar

### Olumlu

- Çekirdek `vectors` hedefi bağımlılıksız kalır; OpenGL/GLFW/GLAD yalnızca `sandbox/` altında izole edilir.
- GLFW 3.4 ve GLAD v2.0.8 sürüm etiketleriyle pinlidir; sistem genelindeki kurulumlara bağımlılık yoktur.
- `--smoke` modu görünür pencere açmadan OpenGL 3.3 Core bağlamı, yeniden üretilebilir çizim ve üç sahnenin adım/sonluluk kontrollerini otomatik doğrular.
- Debug çizimi tek vertex formatı ve iki GPU tamponuyla (çizgi/üçgen) sınırlıdır; sahne başına ekstra render bağımlılığı yoktur.

### Olumsuz / riskler

- İlk yapılandırma GLFW, GLAD ve GLAD generator bağımlılığı için ağ erişimi gerektirir; çevrimdışı ortamlarda `FetchContent` önbelleği gerekir.
- GLAD generator Python + jinja2 ister; bu yalnızca yapılandırma zamanı gereksinimidir, çalışma zamanı bağımlılığı değildir.
- `--smoke` dahil OpenGL 3.3 Core bağlamı gerektirir; sürücüsüz/başsız sunucularda görsel sandbox çalışmayabilir. Resmi doğrulama headless check ve testlerdedir.
- Sanitizer presetinde C derleyicisi de clang olarak ayarlanmıştır; sanbox hedefi `VECTORS_BUILD_SANDBOX=OFF` ile devre dışı bırakılabilir.

### Gerçekçilik ve düşük güç etkisi

Render katmanı simülasyon çekirdeğine bağlı değildir ve fiziksel doğruluğu etkilemez. Sandbox'ta sabit adımlı accumulator ve tek batched çizim çağrısı düşük CPU/GPU yükü hedefler; asıl düşük güç bütçeleri headless `World::Step` üzerinden ölçülür.

## Kanıt

- `sandbox/main.cpp`, `sandbox/renderer.{hpp,cpp}`, `sandbox/CMakeLists.txt`: üç sahne, debug çizimi, `--scene`, `--smoke`.
- `sandbox/README.md`: sahneler, kontroller ve çalıştırma komutları.
- `vectors_sandbox.exe --smoke` çıktısı `docs/ROADMAP.md` Faz 3 kanıt alanında kayıtlıdır.
