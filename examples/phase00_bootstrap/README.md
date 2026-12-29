# Faz 0 — Bootstrap check exe'si

`vectors_phase00_check`, Faz 0'ın mühendislik temelini çalışan bir örnekle doğrular. Headless bir konsol uygulamasıdır; render veya sandbox sahnesi yoktur.

## Amaç

- `vectors` kütüphanesinin public API üzerinden linklendiğini ve sürümünü bildirdiğini göstermek.
- Derlemenin gerçekten C++20 olduğunu doğrulamak.
- Ortak check harness'ının pass/fail/skip sınıflandırmasını, `--list` çıktısını ve çıkış kodlarını öz-test etmek.
- `examples/common/deterministic_rng.hpp` içindeki SplitMix64 üretecinin bilinen referans dizisini ve aynı tohumla tekrarlanabilirliğini doğrulamak.

## Derleme ve çalıştırma

Depo kökünden:

```powershell
cmake --preset dev
cmake --build --preset dev --target vectors_phase00_check
.\build\dev\bin\vectors_phase00_check.exe

# Yalnızca check adlarını listele
.\build\dev\bin\vectors_phase00_check.exe --list

# Farklı bir rastgelelik tohumuyla çalıştır
.\build\dev\bin\vectors_phase00_check.exe --seed 12345
```

Release ile:

```powershell
cmake --build --preset release --target vectors_phase00_check
.\build\release\bin\vectors_phase00_check.exe
```

CTest ile: `ctest --preset dev -L phase00 --output-on-failure`.

## Kapsam

| Check | Ne doğrular? |
|---|---|
| `library_links_and_reports_version` | `vectors::VersionString()` ve derleme zamanı sürüm sabitleri tutarlı. |
| `cpp20_standard_active` | Derleme standardı en az C++20. |
| `check_harness_detects_success_and_failure` | Harness pass/fail/skip sayımı, rapor satırları, `--list`, bilinmeyen argümanda çıkış kodu 2. |
| `deterministic_rng_known_sequence` | SplitMix64 tohum 0 referans vektörü, aynı tohumla tekrar, `NextBelow` sınırı. |

## Beklenen çıktı

```text
Vectors - Phase 00 check (bootstrap)
Seed: 6840227782638526189
[RUN ] library_links_and_reports_version
[PASS] library_links_and_reports_version — Vectors 1.0.0
[RUN ] cpp20_standard_active
[PASS] cpp20_standard_active — C++ standard macro 202002
[RUN ] check_harness_detects_success_and_failure
[PASS] check_harness_detects_success_and_failure — pass/fail/skip classification, --list and exit codes verified
[RUN ] deterministic_rng_known_sequence
[PASS] deterministic_rng_known_sequence — SplitMix64 seed-0 vector and repeated-seed sequence verified
Summary: 4 passed, 0 failed, 0 skipped
```

Çıkış kodu `0`'dır. `--list` çıktısı her satırda bir check adı verir; performans check'leri varsa adın ardından sekme ile `[perf]` etiketi gelir (bu fazda performans check'i yoktur).

## İlgili dosyalar

- `examples/phase00_bootstrap/main.cpp`
- `examples/common/check_harness.hpp`, `examples/common/check_harness.cpp`
- `examples/common/deterministic_rng.hpp`
- `include/vectors/version.hpp`, `src/version.cpp`
