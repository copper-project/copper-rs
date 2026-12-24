import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent
SYSTEM_FONTS = pathlib.Path("/usr/share/fonts")
IOSEVKA_FIXED_INDEX = 2
PATCH_CODEPOINTS = (
    0x2699,
    0x274C,
    0x29D6,
    0x29D7,
    0x2B06,
    0x2B07,
    0x2B73,
    0x21C6,
)


def resolve_font_path(font_name: str) -> pathlib.Path:
    for path in SYSTEM_FONTS.rglob(font_name):
        if path.is_file():
            return path
    raise FileNotFoundError(f"unable to find system font {font_name!r} under {SYSTEM_FONTS}")


def open_font(path: pathlib.Path, index: int | None = None):
    import fontforge

    if index is None:
        return fontforge.open(str(path))
    return fontforge.open(f"{path}({index})")


def patch_font(
    *,
    base_font_name: str,
    source_font_name: str,
    output_font_name: str,
    family_name: str,
    full_name: str,
):
    import psMat

    base_path = resolve_font_path(base_font_name)
    source_path = resolve_font_path(source_font_name)
    output_path = ROOT / output_font_name

    base = open_font(base_path)
    source = open_font(source_path, IOSEVKA_FIXED_INDEX)

    cell_width = base[ord("M")].width

    for codepoint in PATCH_CODEPOINTS:
        source.selection.select(codepoint)
        source.copy()
        base.selection.select(codepoint)
        base.paste()

        glyph = base[codepoint]
        delta = cell_width - glyph.width
        if delta:
            glyph.transform(psMat.translate(delta / 2.0, 0))
            glyph.width = cell_width

    base.familyname = family_name
    base.fontname = family_name.replace(" ", "") + "-" + full_name.split()[-1]
    base.fullname = full_name
    base.generate(str(output_path))


def patch_symbols():
    from fontTools.pens.boundsPen import BoundsPen
    from fontTools.pens.transformPen import TransformPen
    from fontTools.pens.ttGlyphPen import TTGlyphPen
    from fontTools.ttLib import TTFont, newTable
    from fontTools.ttLib.tables.sbixGlyph import Glyph
    from fontTools.ttLib.tables.sbixStrike import Strike

    # Keep the original Unicode characters, including an outline fallback for
    # renderers without OpenType bitmap support.
    with TTFont(resolve_font_path("NotoColorEmoji.ttf")) as emoji:
        mascot = emoji.getBestCmap()[0x1F63C]
        bitmap = emoji["CBDT"].strikeData[0][mascot].imageData
        ppem = emoji["CBLC"].strikes[0].bitmapSizeTable.ppemY

    with TTFont(resolve_font_path("DejaVuSans.ttf")) as source:
        for path in sorted(ROOT.glob("CopperMono-*.ttf")):
            with TTFont(path, recalcTimestamp=False) as font:
                cell = font["hmtx"][font.getBestCmap()[ord("M")]][0]
                for char, name, width in [
                    ("✣", "copperDrone", cell),
                    ("♛", "copperQueen", cell),
                    ("😼", "copperMascot", 2 * cell),
                ]:
                    glyph = source.getGlyphSet()[source.getBestCmap()[ord(char)]]
                    bounds = BoundsPen(source.getGlyphSet())
                    glyph.draw(bounds)
                    xmin, ymin, xmax, ymax = bounds.bounds
                    scale = width * 0.96 / max(xmax - xmin, ymax - ymin)
                    x = (width - (xmax - xmin) * scale) / 2
                    y = (font["OS/2"].sCapHeight - (ymax - ymin) * scale) / 2
                    pen = TTGlyphPen(None)
                    glyph.draw(TransformPen(pen, (scale, 0, 0, scale, x - xmin * scale, y - ymin * scale)))
                    if name not in font.getGlyphOrder():
                        font.setGlyphOrder([*font.getGlyphOrder(), name])
                    font["glyf"][name] = pen.glyph()
                    font["hmtx"][name] = (width, round(x))
                    for table in font["cmap"].tables:
                        if table.isUnicode() and (ord(char) <= 0xFFFF or table.format in (12, 13)):
                            table.cmap[ord(char)] = name

                strike = Strike(ppem=ppem)
                strike.glyphs["copperMascot"] = Glyph(
                    glyphName="copperMascot", graphicType="png ", imageData=bitmap
                )
                font["sbix"] = newTable("sbix")
                font["sbix"].strikes[ppem] = strike
                font.save(path)


def main() -> int:
    if sys.argv[1:] == ["--symbols-only"]:
        patch_symbols()
        return 0

    patch_font(
        base_font_name="JetBrainsMonoNerdFontMono-Light.ttf",
        source_font_name="IosevkaSS10-Light.ttc",
        output_font_name="CopperMono-Light.ttf",
        family_name="CopperMono",
        full_name="CopperMono Light",
    )
    patch_font(
        base_font_name="JetBrainsMonoNerdFontMono-SemiBold.ttf",
        source_font_name="IosevkaSS10-SemiBold.ttc",
        output_font_name="CopperMono-SemiBold.ttf",
        family_name="CopperMono",
        full_name="CopperMono SemiBold",
    )
    patch_font(
        base_font_name="JetBrainsMonoNerdFontMono-LightItalic.ttf",
        source_font_name="IosevkaSS10-Light.ttc",
        output_font_name="CopperMono-LightItalic.ttf",
        family_name="CopperMono",
        full_name="CopperMono LightItalic",
    )
    patch_symbols()
    return 0


if __name__ == "__main__":
    sys.exit(main())
