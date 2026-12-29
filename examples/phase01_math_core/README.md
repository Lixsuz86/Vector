# Faz 1 — 2D matematik ve çekirdek check exe'si

`vectors_phase01_check`, Faz 1'in 2D matematik ve kimlik temelini headless bir konsol uygulamasıyla doğrular. Render veya sandbox sahnesi yoktur.

## Amaç

- `Real = float`, adlandırılmış tolerans sabitleri ve yardımcılarının davranışını göstermek.
- `Vec2`, `Rot2`, `Transform2`, `AABB2` değer türlerinin analitik sonuçlarla uyumunu doğrulamak.
- Açı sarma sınırlarını (`[-pi, pi)`), bileşim/ters dönüşümleri ve AABB kapsama/örtüşme kurallarını denetlemek.
- Jenerasyonlu `Handle<Tag>` / `HandlePool<Tag>` altyapısının slot yeniden kullanımında eski handle'ı reddettiğini göstermek.
- `examples/common/deterministic_rng.hpp` üretecinin bilinen SplitMix64 dizisini ve CLI tohumuyla tekrarlanabilirliğini doğrulamak.

## Derleme ve çalıştırma

Depo kökünden:

```powershell
cmake --preset dev
cmake --build --preset dev --target vectors_phase01_check
.\build\dev\bin\vectors_phase01_check.exe

# Yalnızca check adlarını listele
.\build\dev\bin\vectors_phase01_check.exe --list

# Farklı bir rastgelelik tohumuyla çalıştır
.\build\dev\bin\vectors_phase01_check.exe --seed 12345
```

Release ile:

```powershell
cmake --build --preset release --target vectors_phase01_check
.\build\release\bin\vectors_phase01_check.exe
```

CTest ile: `ctest --preset dev -L phase01 --output-on-failure`.

## Kapsam

| Check | Ne doğrular? |
|---|---|
| `vec2_operations_match_analytic_values` | Toplama/çıkarma/ölçekleme, nokta ve çapraz çarpım, uzunluk ve 3-4-5 birim vektörü analitik değerlerle uyumlu. |
| `rot2_angle_wrap_and_inverse` | `WrapAngle` ve `Rot2::Angle()` `[-pi, pi)` aralığında; ±pi sınırları, periyotlar, birim uzunluk ve ters dönüşüm. |
| `transform2_compose_inverse_roundtrip` | Nokta dönüşümü, bileşim sırası/ilişkilendirme, ters dönüşüm ve ileri-geri tur. |
| `aabb2_overlap_merge_contains` | Kenar teması dahil örtüşme, birleştirme ve nokta/kutu içerme sınırları. |
| `handle_generation_rejects_stale_after_slot_reuse` | Slot yeniden kullanımında jenerasyon artışı; eski handle'ın canlılık ve bırakma denetimlerinde reddedilmesi; `BodyId`/`ShapeId` tür ayrımı. |
| `seeded_rng_known_sequence_reproducible` | SplitMix64 tohum 0 referans dizisi; aynı tohumla `NextU64`, `NextBelow` ve `NextUnitDouble` tekrarı; farklı tohumun farklı dizi üretmesi. |

## Beklenen çıktı

Varsayılan tohumla:

```text
Vectors - Phase 01 check (math core)
Seed: 6840227782638526189
[RUN ] vec2_operations_match_analytic_values
[PASS] vec2_operations_match_analytic_values — dot, cross, length and normalization match analytic values
[RUN ] rot2_angle_wrap_and_inverse
[PASS] rot2_angle_wrap_and_inverse — angle wrapping covers +/-pi and rotations invert/unit-length
[RUN ] transform2_compose_inverse_roundtrip
[PASS] transform2_compose_inverse_roundtrip — composition, inverse and point transform round trips agree
[RUN ] aabb2_overlap_merge_contains
[PASS] aabb2_overlap_merge_contains — overlap, merge and contains agree with inclusive interval rules
[RUN ] handle_generation_rejects_stale_after_slot_reuse
[PASS] handle_generation_rejects_stale_after_slot_reuse — slot reuse increments generation and rejects stale handles
[RUN ] seeded_rng_known_sequence_reproducible
[PASS] seeded_rng_known_sequence_reproducible — SplitMix64 reference vector and seed=6840227782638526189 replay verified
Summary: 6 passed, 0 failed, 0 skipped
```

Çıkış kodu `0`'dır. `--list` her satırda bir check adı yazar; bu fazda `[perf]` etiketli check yoktur.

## Tolerans politikası

Tüm karşılaştırmalar `include/vectors/math/real.hpp` içindeki adlandırılmış sabitleri kullanır: birim ölçekli matematik için `kMathTolerance`, açılar için `kAngleTolerance`, dünya ölçeği için `kPositionTolerance`. Gerekçeler `docs/adr/0001-scalar-precision-and-tolerance.md` içindedir.

## İlgili dosyalar

- `include/vectors/math/real.hpp`, `vec2.hpp`, `rot2.hpp`, `transform2.hpp`, `aabb2.hpp`
- `include/vectors/core/handle.hpp`, `ids.hpp`
- `docs/adr/0001-scalar-precision-and-tolerance.md`
- `tests/unit/math/`, `tests/unit/core/handle_test.cpp`
