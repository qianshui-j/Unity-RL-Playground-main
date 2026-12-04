# Operator UI icons

The application uses 22 Lucide icons from the pinned revision recorded in
`Lucide/manifest.json`. Original SVG bytes and the upstream ISC/MIT notices are
retained in `Lucide/`. The complete notice is also copied into the Player's
`StreamingAssets/ThirdPartyNotices/Lucide.txt`.

Install development-only dependencies `Pillow` and `resvg-py==0.5.0`, then run:

```sh
python unity/Tools/Presentation/generate_icon_atlas.py
```

This command works offline and rebuilds `Resources/OperatorUi/LucideAtlas.png`.
`--fetch` explicitly refreshes sources from the pinned GitHub revision. The
manifest records source hashes and the generated atlas hash.

Keep `CompetitionUiGlyph.Symbol` in the same order as the manifest. The atlas
contains 128-pixel cells in an 8×4 grid; the UI samples a single cell and applies
its normal/hover/pressed tint. Runtime use does not require SVG parsing, extra
Unity packages, network access, or Python.
