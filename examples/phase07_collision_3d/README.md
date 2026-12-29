# Faz 7 — 3D matematik ve çarpışma algılama check exe'si

`vectors_phase07_check`, 3D matematik tiplerini, şekil/destek/kütle özelliklerini, analitik dar faz yollarını, GJK/EPA çekirdeğini, kutu–kutu yüz temasını, A/B takas simetrisini, 3D geniş fazı ve rastgele konveks çiftlerin sonluluğunu headless olarak doğrular. Yalnızca `vectors` public API'si ve `vectors_example_common` kullanılır; iç başlıklara erişilmez. 3D dinamik, eklemler, 3D CCD ve sandbox sahneleri bu fazın kapsamı dışındadır.

## Amaç

- `Vec3`, `Mat3`, `Quat`, `Transform3`, `OrthonormalBasis3` ve `AABB3` sözleşmelerini (sağ el kuralı, sütun matrisi, dönüşüm bileşimi, kapsayıcı AABB) rastgele örneklerle doğrulamak.
- Küre–küre, küre–kutu, küre–kapsül, kapsül–kapsül, kapsül–kutu ve kutu–kutu çiftlerinde analitik hızlı yolların normal, derinlik ve temas noktasını analitik hesaplarla karşılaştırmak.
- Kutu–kutu yüz temasının 1–4 nokta ürettiğini, hizalı/döndürülmüş yığınlarda 4 noktaya ulaştığını ve nokta sırasının A/B takasında korunduğunu doğrulamak.
- Genel GJK/EPA yolunu hull–küre için analitik küre–kutu oracle'ına, hull–hull için bağımsız 15 eksenli SAT oracle'ına karşı derinlik ve normal açısından sınamak.
- Küre, kutu, kapsül ve konveks hull kütle/merkez/3x3 eylemsizlik tensörlerini analitik formüllerle karşılaştırmak; geçersiz yoğunluk ve şekillerin açıkça reddedildiğini doğrulamak.
- Rastgele 3D çiftlerde A/B takasında normalin ters dönmesini, derinlik/nokta/feature/iterasyon tanılamalarının korunmasını doğrulamak.
- `Broadphase3` çıktısını 120 proxy üzerinde brute-force oracle ile birebir karşılaştırmak; ekleme sırası bağımsızlığını, güncelleme/silme sonrası eşitliği ve kanonik tekil çift sırasını doğrulamak.
- 260 rastgele konveks çiftte NaN/sonsuz değer olmamasını, normalin birim uzunlukta olmasını, iterasyon cap'lerine uyulmasını ve tekrarlı çağrıların deterministik olmasını doğrulamak.
- Derin iç içe geçen 60 konveks çift ve eş merkezli hull–hull örneğinde EPA'nın iterasyon cap'ine uyduğunu, sonlu ve sıfır olmayan normal ile pozitif derinlik ürettiğini doğrulamak.

## Derleme ve çalıştırma

Depo kökünden:

```powershell
cmake --preset dev
cmake --build --preset dev --target vectors_phase07_check
.\build\dev\bin\vectors_phase07_check.exe

# Yalnızca check adlarını listele
.\build\dev\bin\vectors_phase07_check.exe --list

# Farklı bir determinizm tohumuyla çalıştır
.\build\dev\bin\vectors_phase07_check.exe --seed 12345
```

Release ile:

```powershell
cmake --preset release
cmake --build --preset release --target vectors_phase07_check
.\build\release\bin\vectors_phase07_check.exe
```

CTest ile: `ctest --preset dev -L phase07 --output-on-failure` (test adı `phase07.check`, etiketi `phase07`, zaman aşımı 60 s).

Çıkış kodu `0` = FAIL yok, `1` = en az bir FAIL, `2` = geçersiz komut satırı (bilinmeyen argüman veya eksik/geçersiz `--seed` değeri dahil). Varsayılan tohum `6840227782638526189`'dur; tüm rastgele kontroller bu tohum ve sabit türev tohumlarla deterministiktir.

Bu fazda süre bütçesi check'i yoktur; bu nedenle Debug, Release ve sanitize derlemelerinde tüm 10 check çalışır ve hiçbir check `[SKIP]` olmaz.

## Kapsam

| Check | Ne doğrular? |
|---|---|
| `vec3_quat_transform3_roundtrip` | 48 rastgele rotasyon/dönüşümde kuaterniyon–matris dönüşümü, `q*q^-1`, ortonormal sağ el matrisi, `BuildOrthonormalBasis`, `Transform3` tersine çevirme ve bileşim sırası, dünya destek noktası; `AABB3` sınır dokunma/kapsama/birleşme/genişletme. Tolerans `kRoundTripTolerance = 2.0e-4`. |
| `sphere_sphere_analytic_contact` | Analitik küre–küre normali, derinliği ve orta noktası; `kContactTolerance` kadar boşlukta sıfır derinlikli temas, ayrık durumda boş manifold, eş merkezli sonsuz normal; 120 rastgele çiftte sınıflandırma ve derinlik hatası `<= 1.0e-4 m`. |
| `sphere_box_and_capsule_analytic_contacts` | Döndürülmüş kutu ile küre yüzeyi/keneti/köşesi ve kutu içinde kalma; küre–kapsül yan/kapak; paralel ve kesişen kapsül–kapsül; kapsül–kutu ve ters sıra; 40 rastgele küre–kapsül çifti segment mesafesi oracle'ıyla `<= 1.0e-4 m` derinlik hatası. |
| `box_box_face_contact_up_to_four_points` | Yığın ve döndürülmüş yüz temasında 4 nokta; noktaların temas düzleminde ve örtüşme dikdörtgeninde olması; eş merkezli kutularda 4 nokta ve 2.0 m derinlik; 100 rastgele örtüşen kutu çiftinde 1–4 nokta, A/B takas simetrisi ve `<= 2.0e-3 m` derinlik karşılaştırması. |
| `gjk_epa_matches_analytic_oracles` | 36 hull–küre çiftinde GJK/EPA derinliği analitik küre–kutu derinliğine `<= 2.0e-3 m`, normal nokta çarpımı `>= 0.995`; 36 hull–hull çiftinde derinlik bağımsız 15 eksenli SAT oracle'ının minimum örtüşmesine `<= 2.0e-3 m`, normal aday SAT eksenlerinden birine `>= 0.995` uyumlu; tetra–okta çiftinde GJK/EPA yolu ve pozitif sonlu derinlik. |
| `mass_properties_3d_match_formulas` | Küre, kutu, kapsül ve eşdeğer kutu hull'u için kütle, merkez kütle ve 3x3 eylemsizlik tensörü analitik formüllerle (göreli `2.0e-3`; hull–kutu ataleti `1.0e-2`); `inertia * inverseInertia = I`; sıfır/negatif/NaN yoğunluk reddi. |
| `pair_flip_symmetry_randomized_3d` | 160 rastgele çiftte (küre/kutu/kapsül/hull) A/B takası: temas sınıflandırması, yol, GJK/EPA iterasyonları ve cap bayrağı aynı; normal ters (`dot <= -0.999`), derinlik farkı `<= 1.0e-4 m`, nokta konumu farkı `<= 5.0e-4 m`, feature kimliği ve nokta sayısı korunur. |
| `broadphase3d_matches_bruteforce_oracle` | 120 rastgele AABB proxy'sinde `ComputePairs` çıktısı brute-force oracle ile sayı ve içerik olarak birebir aynı; çiftler kanonik ve tekil; her beşinci proxy silinip her yedinci güncellendikten sonra tekrar eşit; ters ekleme sırasında çıktı aynı. |
| `randomized_convex_pairs_no_nan` | 260 rastgele çiftte (7 rastgele hull + tetra, okta, küre, kutu, kapsül) tüm alanlar sonlu, normal birim, iterasyonlar cap içinde; tekrarlı `Collide` çağrısı birebir aynı; en az 60 temas ve 20 ayrık örnek. |
| `epa_deep_overlap_respects_iteration_cap` | 60 derin iç içe geçen çiftte GJK/EPA yolu, `gjkIterations <= 32`, `epaIterations <= 160`, derinlik `> 100 * kContactTolerance = 0.01 m`, normal birim/sonlu, temas noktası sonlu; eş merkezli hull–hull çiftinde de geçerli sonuç. |

## Beklenen çıktı

Varsayılan tohumla `dev` veya `release` (sayısal alanlar platform/derleyiciye göre küçük farklılık gösterebilir; fonksiyonel sonuçlar aynıdır):

```text
Vectors - Phase 07 check (3D math and convex collision)
Seed: 6840227782638526189
[RUN ] vec3_quat_transform3_roundtrip
[PASS] vec3_quat_transform3_roundtrip — 48 random rotations/transforms round-tripped (max rotation error 0.000002, max transform error 0.000004, max basis error 0.000000, seed=6840227782638526189)
...
[RUN ] box_box_face_contact_up_to_four_points
[PASS] box_box_face_contact_up_to_four_points — aligned and rotated box-box faces produced up to 4 contact points (4 points for stacked/rotated faces, 100 randomized overlapping pairs kept deterministic symmetry, seed=6840227782638526189)
[RUN ] gjk_epa_matches_analytic_oracles
[PASS] gjk_epa_matches_analytic_oracles — GJK/EPA matched analytic sphere-box and SAT box-box oracles (max sphere depth error 0.000037 m, max box depth error 0.000001 m, min normal dots 0.999940/1.000000, seed=6840227782638526189)
...
[RUN ] epa_deep_overlap_respects_iteration_cap
[PASS] epa_deep_overlap_respects_iteration_cap — 60 deep-overlap convex pairs respected the GJK/EPA iteration caps and kept finite non-zero normals (max GJK iterations 3/32, max EPA iterations 24/160, cap reached 0 times, seed=6840227782638526189)
Summary: 10 passed, 0 failed, 0 skipped
```

## Tolerans politikası ve sözleşmeler

Tüm toleranslar `examples/phase07_collision_3d/main.cpp` içinde adlandırılmış sabitlerdir:

| Sabit | Değer | Gerekçe |
|---|---|---|
| `kRoundTripTolerance` | `2.0e-4` | Kuaterniyon/matris/dönüşüm bileşim zincirlerinde float yuvarlama payı. |
| `kAnalyticTolerance` | `1.0e-4 m` | Analitik dar faz derinlik/normal/nokta karşılaştırmaları; `kContactTolerance` ile aynı ölçek. |
| `kFlipPositionTolerance` | `5.0e-4 m` | A/B takası sonrası temas noktası yuvarlama payı. |
| `kFlipPenetrationTolerance` | `1.0e-4 m` | A/B takası sonrası derinlik korunumu. |
| `kFlipNormalDotTolerance` | `-0.999` | Ters normalin birim uzunluk ve zıt yön kontrolü. |
| `kGjkEpaDepthTolerance` | `2.0e-3 m` | GJK/EPA yakınsama toleransı ve SAT eksen eşleşmesi için genel derinlik payı. |
| `kGjkEpaNormalDotTolerance` | `0.995` | Normalin analitik/SAT oracle normaliyle açısal uyumu. |
| `kMassRelativeTolerance` | `2.0e-3` | Kütle ve eylemsizlikte göreli float tolerans. |
| `kHullBoxInertiaTolerance` | `1.0e-2` | Hull tetrahedron integrali ile eşdeğer kutu ataleti arasındaki göreli tolerans. |
| `kDeepOverlapMinimumDepth` | `100 * kContactTolerance = 0.01 m` | Derin iç içe geçme örneklerinin gerçekten derin olduğunu garanti eder. |

Çekirdek sabitleri: `kContactTolerance = 1.0e-4 m`, `kGjkMaxIterations = 32`, `kEpaMaxIterations = 160`, `kGjkEpaTolerance = 1.0e-5 m`. Normal daima A'dan B'ye bakar; penetrasyon negatif değildir, sıfır veya pozitiftir; manifold en fazla `kMaxManifoldPoints3 = 4` nokta taşır. Genel GJK/EPA çiftleri tek noktalı manifold üretir; kutu–kutu yüz kırpma 4 noktaya kadar çıkar.

Ayrıntılı karar ve desteklenen/desteklenmeyen çift listesi `docs/adr/0006-3d-convex-collision-and-manifolds.md` içindedir.

## İlgili sandbox sahnesi

Faz 7 için zorunlu görsel sandbox sahnesi yoktur; 3D sandbox Faz 8'de gelir. Bu check exe'sinin kendisi headless doğrulama aracıdır.
