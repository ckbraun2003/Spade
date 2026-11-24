# stb_truetype (vendored, one header, unmodified)

Spade's HUD text (`engine/render/hud_text.hpp`, H2) turns a TrueType font the HOST supplies into a coverage atlas. The rasteriser is Sean Barrett's `stb_truetype.h`, one public-domain header, kept here byte for byte as upstream published it.

| | |
| --- | --- |
| Upstream | https://github.com/nothings/stb |
| File | `stb_truetype.h` |
| Pinned commit | `9f755b604db3492df2cbeb39bf84b81e3e3932e3` (the latest commit touching the file; committed 2026-11-12T17:33:26Z) |
| Fetched from | `https://raw.githubusercontent.com/nothings/stb/9f755b604db3492df2cbeb39bf84b81e3e3932e3/stb_truetype.h` |
| Version | the header's own first line: `stb_truetype.h - v1.28 - public domain` |
| Size | 209182 bytes, plain ASCII, LF line endings |
| sha256 | `428cfe93520f2aed5e413a220b0db5bba5b17e2ebe5a64e4a8efa9eeeb67ec5f` |
| Checked with | two tools on the downloaded file, which agreed: `sha256sum` and PowerShell `Get-FileHash -Algorithm SHA256` |
| Fetched | 2026-11-24 (the owner's word relayed by the lead; exactly two requests: the commit lookup that named the SHA, then this file at that SHA; no token, a generic client name) |

## Licence

Public domain (Unlicense) or MIT, at the user's choice. Both texts are at the end of the header (`ALTERNATIVE A - MIT License`, `ALTERNATIVE B - Public Domain (www.unlicense.org)`) and stay there whole: do not trim the header.

## Rules

- **The file is not edited.** `tests/test_vendor_stb_truetype.cpp` hashes the committed bytes and fails when they differ from the digest above (and checks this README names the same digest). `.gitattributes` marks the file `-text` so a checkout on Windows does not rewrite its line endings.
- **Spade's changes live outside it.** The libm-free wrapper (`engine/render/hud_text_stb.cpp`: `STBTT_sqrt`, `STBTT_pow`, `STBTT_fmod`, `STBTT_cos`, `STBTT_acos`, `STBTT_ifloor`, `STBTT_iceil`, `STBTT_fabs` defined to the engine's own functions before the include) is the only place the header is included.
- **Fonts: host-supplied, trusted files only.** The engine bakes the bytes a host passes to `bake_hud_font`. No font is ever fetched, found on the machine or loaded from a path the engine chooses; a font that fails to parse is refused by name.
- **Updating the pin** is a new commit SHA, a new fetch on the owner's word, both digests recomputed, this README, and the constants in the test, all in one change.
