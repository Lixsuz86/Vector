# Vectors Sandbox — Faz 8 görsel demo (2D + 3D)

Sandbox iki ayrı exe olarak derlenir:

- `vectors_sandbox`, Faz 3–6'daki 2D dünya, eklem, CCD ve debug çizimi özelliklerini (`World`) OpenGL 3.3 Core ile çizen 2D demosudur.
- `vectors_sandbox_3d`, Faz 8'in 3D dinamik, eklem ve sorgu özelliklerini (`World3`) OpenGL 3.3 Core ile çizen 3D demosudur.

Simülasyon yalnızca `vectors` public API'siyle çalışır; render bağımlılıkları (GLFW 3.4, GLAD v2.0.8) yalnızca bu katmandadır (ADR-004, ADR-007). Debug geometrisi 2D'de `World::DrawDebug`, 3D'de `World3::DrawDebug` callback'leri üzerinden çizilir. 3D sahnelerde yeni bir render bağımlılığı eklenmemiş, aynı OpenGL/GLFW/GLAD yığını üzerine batch'lenmiş `Renderer3D` yazılmıştır.

## Derleme ve çalıştırma

Depo kökünden:

```powershell
cmake --preset dev
cmake --build --preset dev --target vectors_sandbox vectors_sandbox_3d
.\build\dev\bin\vectors_sandbox.exe
.\build\dev\bin\vectors_sandbox_3d.exe
```

Belirli bir 2D sahneyle başlatmak için:

```powershell
.\build\dev\bin\vectors_sandbox.exe --scene phase03_stack
.\build\dev\bin\vectors_sandbox.exe --scene phase03_ramp
.\build\dev\bin\vectors_sandbox.exe --scene phase03_restitution
.\build\dev\bin\vectors_sandbox.exe --scene phase04_pendulum
.\build\dev\bin\vectors_sandbox.exe --scene phase04_chain
.\build\dev\bin\vectors_sandbox.exe --scene phase04_slider
.\build\dev\bin\vectors_sandbox.exe --scene phase05_bullets
.\build\dev\bin\vectors_sandbox.exe --scene phase06_2d_gallery
```

Belirli bir 3D sahneyle başlatmak için (Faz 8):

```powershell
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_stack
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_pyramid
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_ramp
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_ragdoll
.\build\dev\bin\vectors_sandbox_3d.exe --scene phase08_hinge_motor
```

Görünür pencere açmadan OpenGL 3.3 Core başlamasını, sahnelerin adım/sonluluk durumunu ve çizim hatalarını doğrulamak için:

```powershell
.\build\dev\bin\vectors_sandbox.exe --smoke
.\build\dev\bin\vectors_sandbox_3d.exe --smoke
```

`vectors_sandbox --smoke` sekiz 2D sahneyi, `vectors_sandbox_3d --smoke` beş 3D sahneyi sırayla 120 adım (`1/60 s`) ilerletir, iki kare çizer, tüm cisimlerin sonlu kaldığını ve `glGetError() == GL_NO_ERROR` olduğunu kontrol eder. Sahne uykuya oturduysa (ör. `phase03_stack`, `phase08_pyramid`) erken çıkış nedeniyle o adımdaki aktif temas/solver sayacı `0` raporlanır; bu beklenen davranıştır.

`--help` kullanım bilgisini yazar. Bilinmeyen argüman veya o exe'ye ait olmayan sahne adı çıkış kodu `2` döndürür (ör. `vectors_sandbox.exe --scene phase08_stack` 2D exe'de geçersizdir). `VECTORS_BUILD_SANDBOX=OFF` ile iki sandbox hedefi birlikte kapatılabilir.

## Sahneler

### 2D sahneler (`vectors_sandbox`, Faz 3–6)

| Sahne | İçerik |
|---|---|
| `phase03_stack` | Statik zemin ve yan duvarlar arasında 10 kutuluk dikey yığın; kararlılık, uyku ve temas noktaları gözlenir. |
| `phase03_ramp` | Eğimli statik rampa üzerinde kare ve daire karışımı 8 dinamik cisim; sürtünme ve kayma davranışı gözlenir. |
| `phase03_restitution` | Zemine düşen, restitution değerleri 0.0–0.95 arasında değişen 5 daire; sekme yüksekliği ve hız eğimi davranışı gözlenir. |
| `phase04_pendulum` | Statik çapaya `Revolute` eklemle bağlı 2 kg daire sarkaç; bağlantı uzunluğu ve salınım gözlenir. |
| `phase04_chain` | Statik çapadan `Distance` eklemleriyle sarkan 6 halkalı zincir; bağlantıların kopmaması ve sınırlanan salınım gözlenir. |
| `phase04_slider` | `Prismatic` eklemli, `[-2, 2] m` limitli ve motorlu sürgü; motorun sürgüyü üst limite taşıyıp durdurması gözlenir. |
| `phase05_bullets` | Çok şeritte ince statik bölmeye (`0.04 m` kalın) doğru `60 m/s` hızla ilerleyen continuous ve discrete mermi çiftleri; continuous mermiler bölmede durur, discrete eşleri bölmeyi tüneller ve kalın sağ yakalayıcıda durur. |
| `phase06_2d_gallery` | Tüm 2D özellikleri birleştiren diorama: kutu yığını, karma şekilli rampa, restitution sırası, `Revolute` sarkaç, `Distance` zinciri, motorlu `Prismatic` sürgü, sensör pedi ve ince bölmeli continuous CCD şeridi. Debug çizimi `World::DrawDebug` callback'iyle yapılır. |

### 3D sahneler (`vectors_sandbox_3d`, Faz 8)

| Sahne | İçerik |
|---|---|
| `phase08_stack` | Statik zemin üzerinde 10 kutuluk dikey 3D yığın; 4 noktalı kutu–kutu temasları, sürtünme, penetrasyon ve uyku davranışı gözlenir. |
| `phase08_pyramid` | 5–4–3–2–1 dizilimli 15 kutuluk 3D piramit; çoklu temas ve yük paylaşımı gözlenir. |
| `phase08_ramp` | Eğimli 3D statik rampa üzerinde 9 kutu/küre karışımı cisim; 3D sürtünme, dönme ve düşme davranışı gözlenir. |
| `phase08_ragdoll` | `BallSocket` eklemleriyle bağlı gövde, kafa, kol ve bacaklardan oluşan 11 cisimli 3D ragdoll; eklem bağlantılarının kopmaması ve zemine yığılma gözlenir. |
| `phase08_hinge_motor` | Moturlu `Hinge` kolu (Z ekseni etrafında döner) ve limitli `Hinge` kolu + asılı kutu; 3D menteşe motoru ve açı limiti gözlenir. |

## Görsel kodlama

- **2D:** Dinamik cisimlerin dolgusu restitution değerine göre değişir (düşük restitution mavi, yüksek restitution kırmızıya yakın). Statik cisimler gri, kinematic cisimler mor çizilir. `MotionQuality::Continuous` dinamik cisimlerin dış çizgisi yeşildir. Eklem çapaları açık sarı çarpı ve bağlantı çizgisiyle gösterilir; AABB'ler, geniş faz çiftleri, temas noktaları ve normaller `World::DrawDebug` üzerinden gelir.
- **3D:** `Renderer3D` perspektif yörünge kamerasıyla yarı saydam dolgu (`alpha = 0.28`) ve tel kafes/çizgi geometrisi çizer. Statik cisimler gri, dinamik cisimler mavi, kinematic cisimler mor tonlarındadır; uyuyan cisimler ayırt edilir. Eklem bağlantıları açık sarı çizgi/çarpı, AABB'ler ve temas noktaları/normalleri istek üzerine `World3::DrawDebug` üzerinden çizilir. **Derinlik testi bilinçli olarak kapalıdır** (ADR-007): böylece temas noktaları, normaller ve eklem çizgileri yüzeylerin arkasında kaybolmaz; yörünge kamerası ve tel kafes geometrisi mekânsal okunabilirlik sağlar.

## Kontroller

### 2D (`vectors_sandbox`)

| Tuş | İşlev |
|---|---|
| `1` / `2` / `3` | `phase03_stack` / `phase03_ramp` / `phase03_restitution` sahnesine geç |
| `4` / `5` / `6` | `phase04_pendulum` / `phase04_chain` / `phase04_slider` sahnesine geç |
| `7` | `phase05_bullets` sahnesine geç |
| `8` | `phase06_2d_gallery` sahnesine geç |
| `R` | Sahneyi sıfırla (dünyayı yeniden kurar) |
| `Space` | Duraklat / devam et |
| `B` | AABB çizimini aç/kapat (`DebugDrawOptions::aabbs`) |
| `P` | Geniş faz aday çifti çizgilerini aç/kapat |
| `C` | Temas noktaları ve normallerini aç/kapat (`DebugDrawOptions::contacts`) |
| `Esc` | Çıkış |

### 3D (`vectors_sandbox_3d`)

| Tuş | İşlev |
|---|---|
| `F1` / `F2` / `F3` | `phase08_stack` / `phase08_pyramid` / `phase08_ramp` sahnesine geç |
| `F4` / `F5` | `phase08_ragdoll` / `phase08_hinge_motor` sahnesine geç |
| `R` | Sahneyi sıfırla (dünyayı yeniden kurar) |
| `Space` | Duraklat / devam et |
| `B` | AABB çizimini aç/kapat (`DebugDrawOptions3::aabbs`) |
| `C` | Temas noktaları ve normallerini aç/kapat (`DebugDrawOptions3::contacts`) |
| `Esc` | Çıkış |

`vectors_sandbox_3d` ayrı `Run3DInteractive` döngüsünü kullanır; 2D ve 3D sahneler aynı pencerede karışmaz ve birbirinin tuşlarını etkilemez.

## Görsel doğrulama notu

Sandbox bir görsel inceleme aracıdır; faz kapanışının resmi kanıtı `vectors_phase08_check`, `tests/unit/dynamics/world3_test.cpp` birim testleri, önceki faz check'leri ve CTest paketidir. `--smoke` çıktısı her sahnenin OpenGL 3.3 bağlamında çizildiğini ve sonlu kaldığını otomatik olarak doğrular; gözle makul görünüm kullanıcı tarafından kontrol edilmelidir. Faz 8 check README'si `examples/phase08_dynamics_3d/README.md`, mimari karar `docs/adr/0007-3d-dynamics-joints-and-sandbox.md` içindedir.
