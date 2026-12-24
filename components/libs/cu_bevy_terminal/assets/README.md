# Bundled Fonts

`cu-bevy-terminal` keeps a small generated CopperMono set for the Bevy windowed Ratatui backend:

- `CopperMono-Light.ttf`
- `CopperMono-SemiBold.ttf`
- `CopperMono-LightItalic.ttf`

These files are generated from local system JetBrains Mono Nerd Font Mono faces and patched with
monitor icon glyphs from local Iosevka Fixed SS10 faces so the Bevy monitor does not depend on
runtime font fallback.

The drone ✣ and queen ♛ outlines come from [DejaVu Sans](fonts/DejaVu-LICENSE.txt).
The 😼 mascot uses a two-cell [Noto Color Emoji](fonts/NotoColorEmoji-LICENSE.txt)
PNG strike in the OpenType sbix table with a DejaVu Sans outline fallback.

Run `python3 fonts/generate_copper_mono.py --symbols-only` here to refresh those
glyphs in the existing fonts. This requires Python fontTools, DejaVuSans.ttf and
NotoColorEmoji.ttf. A full rebuild also requires FontForge and the base fonts.
