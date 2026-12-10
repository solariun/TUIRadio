# Codec 2's codebooks

`src/codecs/Codec2Codebooks.cpp` holds the vector-quantiser tables of the Codec 2 port
(`src/codecs/Codec2*`). It is generated, and checked in so that `src/codecs/*.cpp` builds on its
own; nothing is read at run time.

| | |
|---|---|
| Source | [codec2](https://github.com/drowe67/codec2) commit `310777b1c6f1af0bc7c72f5b32f80f6fd9136962` (2026-03-17), `src/codebook/` |
| Licence | LGPL-2.1, David Rowe and contributors (`licenses/codec2`) |
| Made by | `tools/codec2-cbgen.cpp` |
| Output | `src/codecs/Codec2Codebooks.cpp`, sha256 `12ca4edfce41fd6f19acb462d1aafe2cd9cee0dffc6fc783dcb98224c46b8383` |

The files used, and their sha256:

| File | Used as | sha256 |
|---|---|---|
| `lsp1.txt` | `kLspCb[0]` (scalar LSP, 3200/2400/1400/1300) | `6feb0b076460c6051d66cb82f343d267864f0ea8ace3f886fc050789fed45fce` |
| `lsp2.txt` | `kLspCb[1]` | `dc2a8709fc28de2f3cabdde6e058e8600d57838d30f4cb8ae1e0ba041873e77f` |
| `lsp3.txt` | `kLspCb[2]` | `64206ab42fb89b13ec55b6ae61388e2b4666d1ad223bec8319b5b15b2d3fe02c` |
| `lsp4.txt` | `kLspCb[3]` | `9ad4e2d51bb8a41ab2988493de4b5f3dc72a9553745e16b573cc53ff2dbb9b70` |
| `lsp5.txt` | `kLspCb[4]` | `cf4997c3217ae598d3c693f2e6d04fa71cc74cffb7b9f20a0fe0a639585e5514` |
| `lsp6.txt` | `kLspCb[5]` | `9b837705cc9d68b6a46f8b9173364ff492aa7c3489167bc659d3a14c6085e99d` |
| `lsp7.txt` | `kLspCb[6]` | `3d5440ea4968707d85bb7e95448ea1a1895ee0eca50782419e8033204747c3a0` |
| `lsp8.txt` | `kLspCb[7]` | `41194ca29791d2b366d4f824fc5ba5371dbfc7fac05c60745759b277096830ae` |
| `lsp9.txt` | `kLspCb[8]` | `5e1cb8f7e346aaf887563f13f129c91810aa6ba9f87ebc770f86af31b77e287b` |
| `lsp10.txt` | `kLspCb[9]` | `4ab1c65f196ad9baca9833a249504ad7280939b1a22702a298948e0d3441a594` |
| `dlsp1..3.txt`, `dlsp7..10.txt` | `kLspCbd[...]` (delta LSP, 3200) | `6c8563ad9adedadeed06acae4dd0fed981981cd75953de54c71a262a15768334` (all seven identical) |
| `dlsp4..6.txt` | `kLspCbd[3..5]` | `4ea3cc664caa017150f9bdf4d75a67db67abd7b9b2745baa577ed4a6604776ad` (all three identical) |
| `gecb.txt` | `kGeCb` (joint Wo/energy, 2400/1600/1400) | `4d26411af11662ab86e4fbe2630653548998dee5d4fdcf5feecdc2982857eb46` |
| `train_120_1.txt` | `kNewamp1VqCb[0]` (700C stage 1) | `a3aa8da88db8b4a9168023c2269a4f4f9555aec20ed81a44752cce86c9d1d6f4` |
| `train_120_2.txt` | `kNewamp1VqCb[1]` (700C stage 2) | `2e57e1f514d9e1ff165f3a6dd1f689af2565de6195300ce0d468af9b7f2120b3` |
| `newamp1_energy_q.txt` | `kNewamp1EnergyCb` (700C energy) | `ae75dc2e0fbd38bd2341795f00162a677251ec66deff6015015e19168d7bfee2` |

The values are those codec2's build uses, not the `.txt` text: codec2's `generate_codebook.c`
reads each number into a float and prints it with `"%g"` (six significant digits) as a double
literal, and the tool does the same (so `2.709998` becomes `2.71`). Checked: every literal of the
generated file is textually identical to codec2's own generated `codebook.c`, `codebookd.c`,
`codebookge.c`, `codebooknewamp1.c` and `codebooknewamp1_energy.c` (21,460 numbers).

1200's `lspjmv` tables (about 95 kB of text) are not included: the port does not have mode 1200.

## Making it again

```bash
git clone https://github.com/drowe67/codec2 && git -C codec2 checkout 310777b1c6f1af0bc7c72f5b32f80f6fd9136962
make UPDATE=0 bin/codec2-cbgen
bin/codec2-cbgen codec2/src/codebook > src/codecs/Codec2Codebooks.cpp
```

The tool only reads the `.txt` files as numbers (nothing of codec2 is compiled or run); the
output above should come out byte for byte.
