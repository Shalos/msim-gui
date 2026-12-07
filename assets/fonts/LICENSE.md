# Fonts

The fonts of the user interface. They are compiled into the programs (`cmake/embedfiles.cmake`,
`engine/src/app/uifont.cpp`, `editor/src/ui/theme.cpp`): nothing is read from this directory at run time, and nothing
is downloaded when the project is built. Every file is used as it was published: no glyph, table or name is changed,
so the reserved font names stay with the original fonts.

| File | Use | In | Source | License |
|---|---|---|---|---|
| `Inter-Regular.ttf` | the user interface's text | the engine: the editor and every exported program | Inter 4.1 (https://github.com/rsms/inter), the file `extras/ttf/Inter-Regular.ttf` of the release archive https://github.com/rsms/inter/releases/download/v4.1/Inter-4.1.zip (SHA-256 `9883fdd4a49d4fb66bd8177ba6625ef9a64aa45899767dde3d36aa425756b11e`), unchanged (411640 bytes, SHA-256 `40d692fce188e4471e2b3cba937be967878f631ad3ebbbdcd587687c7ebe0c82`) | SIL Open Font License 1.1: `LICENSE-Inter.txt` (the archive's `LICENSE.txt`) |
| `Inter-SemiBold.ttf` | headers, node titles | the editor only | the same archive's `extras/ttf/Inter-SemiBold.ttf`, unchanged (419744 bytes, SHA-256 `78a843fade9d4612a5567302fb595b56976eb5fcebf4fea5a5912d638bafcde3`) | SIL Open Font License 1.1: `LICENSE-Inter.txt` |
| `LiberationMono-Regular.ttf` | the console and other text in columns | the engine | Liberation Fonts 2.1.5 (https://github.com/liberationfonts/liberation-fonts), the file of the Ubuntu package `fonts-liberation` 1:2.1.5-3build1, unchanged (319624 bytes, SHA-256 `d18235f1e874771f4eaec3ddd6ddb4db849d334bdc6930c5c2185d9344834e62`) | SIL Open Font License 1.1: `LICENSE-Liberation.txt` |
| `lucide.ttf` | the icons of the editor (toolbars, menus, panels) | the editor only | Lucide 1.68.0 (https://lucide.dev), the file `package/font/lucide.ttf` of the npm package https://registry.npmjs.org/lucide-static/-/lucide-static-1.68.0.tgz (SHA-256 `62e0cdd6158bbb81877a95b757d739c60339dbb286153c074664f2b1ec8b2e94`), unchanged (980804 bytes, SHA-256 `76967aa77be97351cec68e5a9e6fe36bc64ce53bf848f61390e3a3e1526e7540`); the code points of the icons the editor uses are in `editor/src/ui/icons.cpp`, from the package's `font/codepoints.json` | ISC, and MIT for the icons derived from Feather: `LICENSE-Lucide.txt` (the package's `LICENSE`) |

Copyright:

    Inter: Copyright (c) 2016 The Inter Project Authors (https://github.com/rsms/inter)
    Liberation: Digitized data copyright (c) 2010 Google Corporation with Reserved Font Arimo, Tinos and Cousine.
                Copyright (c) 2012 Red Hat, Inc. with Reserved Font Name Liberation.
    Lucide: Copyright (c) 2026 Lucide Icons and Contributors; the icons derived from Feather:
            Copyright (c) 2013-present Cole Bemis

The license texts are in the files the table names, each as its source ships it. They are separate files so that the
notices of an exported program (`cmake/msenotices.cmake`, `docs/third-party.md`) carry the licenses of the fonts that
program contains - Inter and Liberation Mono - and not Lucide's, which is in the editor only.
