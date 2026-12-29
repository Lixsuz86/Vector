# Faz 2 — 2D çarpışma algılama check exe'si

`vectors_phase02_check`, 2D şekilleri, kütle/eylemsizlik hesabını, geniş fazı ve dar faz temas manifoldunu dinamik çözücüden bağımsız olarak doğrular. Render veya sandbox sahnesi yoktur.

## Amaç

- `Circle`, `Box` (OBB) ve `ConvexPolygon` şekillerini doğrulamak; geçersiz yarıçap, yarım boyut, dejenere/konkav çokgen ve negatif yoğunluğu açık hatayla reddetmek.
- Yoğunluktan kütle, ağırlık merkezi ve 2D kutupsal eylemsizlik momentini analitik formüllerle karşılaştırmak.
- Dünya-uzayı AABB üretimini ve Sweep-and-Prune geniş fazının çıktısını brute-force oracle ile birebir doğrulamak.
- Daire-daire, daire-çokgen ve çokgen-çokgen çarpışmalarında SAT + referans/olay kenarı kırpma sonucunu; normal yönü, pozitif derinlik, en fazla iki temas noktası, feature kimlikleri ve A/B ters çevirme simetrisini denetlemek.
- Sabit tohumlu 500 rastgele çiftte NaN/sonsuz değer bulunmadığını göstermek.

## Derleme ve çalıştırma

Depo kökünden:

```powershell
cmake --preset dev
cmake --build --preset dev --target vectors_phase02_check
.\build\dev\bin\vectors_phase02_check.exe

# Yalnızca check adlarını listele
.\build\dev\bin\vectors_phase02_check.exe --list

# Farklı bir rastgelelik tohumuyla çalıştır
.\build\dev\bin\vectors_phase02_check.exe --seed 12345
```

Release ile:

```powershell
cmake --build --preset release --target vectors_phase02_check
.\build\release\bin\vectors_phase02_check.exe
```

CTest ile: `ctest --preset dev -L phase02 --output-on-failure`.

## Kapsam

| Check | Ne doğrular? |
|---|---|
| `circle_circle_analytic_contact` | Örtüşme, dokunma, ayrık ve eş merkezli dairelerde normal, penetrasyon ve temas noktası; A/B ters çevirme. |
| `circle_polygon_face_and_vertex_contacts` | `Box` ve `ConvexPolygon` karşısında yüz ve köşe temasları; normal, derinlik, `Edge`/`Vertex` feature türü. |
| `polygon_polygon_box_face_two_points` | Kutu-kutu yüz temasında iki sıralı nokta, derinlik, farklı feature kimlikleri ve flip simetrisi. |
| `polygon_polygon_rotated_edge_case` | Döndürülmüş kutu ve üçgen kırpma durumunda sonlu/geçerli manifold, flip simetrisi ve ayrık çift. |
| `deep_containment_normal_and_depth` | Bir kutunun içine tamamen gömülü kutu ve dairede birim normal ile pozitif derinlik. |
| `pair_flip_symmetry_randomized` | CLI tohumundan türetilen 120 rastgele çiftte normalin ters dönmesi, derinlik/nokta/feature korunumu ve sonluluk. |
| `mass_properties_match_analytic_formulas` | Daire, kutu, dikdörtgen ve ötelenmiş çokgen için kütle, ters kütle, eylemsizlik, ağırlık merkezi; geçersiz yoğunluk reddi. |
| `broadphase_matches_bruteforce_oracle` | 30 rastgele sahnede çift kümesinin oracle ile birebir aynı, tekilsiz, deterministik olması ve silme sonrası tutarlılık. |
| `randomized_500_pairs_no_nan` | 500 rastgele şekil çiftinde NaN/sonsuz değer olmaması, geçerli normal/derinlik/nokta sayısı ve feature indeksi. |
| `invalid_shapes_and_density_rejected` | Negatif/zero yarıçap, geçersiz yarım boyut, az/dejenere/konkav çokgen, negatif yoğunluk ve non-finite girdi hataları. |

## Beklenen çıktı

Varsayılan tohumla:

```text
Vectors - Phase 02 check (2D collision detection)
Seed: 6840227782638526189
[RUN ] circle_circle_analytic_contact
[PASS] circle_circle_analytic_contact — circle-circle normal, depth and midpoint match analytic values
[RUN ] circle_polygon_face_and_vertex_contacts
[PASS] circle_polygon_face_and_vertex_contacts — face and vertex contacts report correct normal, depth and feature
[RUN ] polygon_polygon_box_face_two_points
[PASS] polygon_polygon_box_face_two_points — box face contact generates two ordered contact points
[RUN ] polygon_polygon_rotated_edge_case
[PASS] polygon_polygon_rotated_edge_case — rotated box/polygon contacts stay finite, clipped and flip-symmetric
[RUN ] deep_containment_normal_and_depth
[PASS] deep_containment_normal_and_depth — deep containment reports unit normal and positive penetration
[RUN ] pair_flip_symmetry_randomized
[PASS] pair_flip_symmetry_randomized — 120 randomized pairs preserve flip symmetry with seed=6840227782638526189
[RUN ] mass_properties_match_analytic_formulas
[PASS] mass_properties_match_analytic_formulas — circle, box and polygon mass/inertia match analytic formulas
[RUN ] broadphase_matches_bruteforce_oracle
[PASS] broadphase_matches_bruteforce_oracle — 30 randomized scenes match brute-force oracle exactly, seed=6840227782638526189
[RUN ] randomized_500_pairs_no_nan
[PASS] randomized_500_pairs_no_nan — 500 randomized shape pairs produced no NaN/infinite values, seed=6840227782638526189
[RUN ] invalid_shapes_and_density_rejected
[PASS] invalid_shapes_and_density_rejected — invalid shapes and densities are rejected with explicit errors
Summary: 10 passed, 0 failed, 0 skipped
```

Çıkış kodu `0`'dır. `--list` her satırda bir check adı yazar; bu fazda `[perf]` etiketli check yoktur. Zorunlu 9 check'e ek olarak `invalid_shapes_and_density_rejected` check'i şekil/yoğunluk doğrulamasını ayrıca raporlar.

## Tolerans politikası ve sözleşmeler

- Temas karşılaştırmaları `kContactTolerance` ve `kContactAxisTieTolerance` (`include/vectors/collision/contact_manifold.hpp`), konum/derinlik karşılaştırmaları `kPositionTolerance` (`include/vectors/math/real.hpp`) kullanır.
- `ContactManifold::normal` daima A'dan B'ye birim vektördür; penetrasyon pozitif veya sıfırdır; 2D'de en fazla 2 temas noktası vardır. `Collide` şekil/dönüşüm çiftini kanonik anahtarla sıralar; A/B değişimi normali ters çevirir, nokta/derinlik/feature kimliklerini korur.
- Feature kimliği üst 2 bitte tür (`None`, `Vertex`, `Edge`), alt 30 bitte kararlı indeks taşır. Çokgen-çokgen temaslarında referans/olay kenarı ve nokta sırası koda gömülü deterministik indeksle paketlenir.
- Geniş faz kararı `docs/adr/0002-2d-broadphase-data-structure.md` içindedir (Sweep-and-Prune; brute-force yalnızca oracle).

## İlgili dosyalar

- `include/vectors/collision/{shapes,mass_properties,contact_manifold,broadphase,narrowphase}.hpp`
- `src/collision/{shapes,mass_properties,broadphase,narrowphase}.cpp`
- `tests/unit/collision/`
- `docs/adr/0002-2d-broadphase-data-structure.md`
