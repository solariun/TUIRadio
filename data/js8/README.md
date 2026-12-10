# The JS8 (JSC) dictionary

`jsc_words.txt` and `jsc_index.txt` are JS8Call's JSC dictionary: the 262,144
words JS8 data frames are compressed with (`src/decoders/Js8Message.cpp`).
`make` builds them into `libtuiradio-decoders` (through `tools/js8-jscgen.cpp`,
as `build/gen/Js8JscData.cpp`), so the program needs no files at run time.

| | |
|---|---|
| Source | [JS8Call](https://github.com/js8call/js8call) master, commit `a7ff1be` (2025-12-05): `jsc_map.cpp` (sha256 `63dcea03…`), `jsc_list.cpp` (`677b6a87…`) |
| License | GPL-3.0-or-later, (C) 2018 Jordan Sherer KN4CRD; only the table data is taken |
| `jsc_words.txt` | `JSC::map`: one word per line, line N = JSC index N-1; Latin-1 bytes written as ASCII (`\\`, `\xHH` for bytes under 0x20, 0x7F and above); a tab then `M<n>` / `L<n>` where `JSC::map` / `JSC::list` store a size that is not the word's length (`@ALLCALL` 7, `ROSIDS` 1). 1,913,993 bytes (sha256 `38844f7e…`) |
| `jsc_index.txt` | `prefix C COUNT INDEX`: `JSC::prefix`, in order (103); `list POS INDEX`: the 37 `JSC::list` entries out of the rule below. 2,631 bytes (`ff7ff9c3…`) |

`JSC::list` (the order `JSC::lookup` searches) is every word in descending
byte order, with the `list` lines inserted at their positions in ascending
order; the extractor checks that this gives JS8Call's list exactly before it
writes anything.

## Making it again

```bash
tools/js8-jsc-extract.py path/to/js8call data/js8
```

It reads the two `.cpp` files as text (nothing from JS8Call is compiled or
run).
