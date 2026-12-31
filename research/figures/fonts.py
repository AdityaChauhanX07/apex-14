"""Inter as a TrueType font. It is usually installed with the other kind of outlines, and matplotlib puts those into a PDF in
a way that some viewers cannot read. Only the letters the figures need are converted."""
import tempfile
from pathlib import Path

from fontTools import subset
from fontTools.pens.cu2quPen import Cu2QuPen
from fontTools.pens.ttGlyphPen import TTGlyphPen
from fontTools.ttLib import TTFont, newTable
from matplotlib import font_manager

LETTERS = [*range(0x20, 0x7F), *range(0xA0, 0x100), 0x2212, 0x2013, 0x2019, 0x201C, 0x201D, 0xD7]


def truetype(path, name, to):
    font = TTFont(path)
    small = subset.Subsetter(subset.Options(layout_features=["*"], name_IDs=["*"], notdef_outline=True))
    small.populate(unicodes=LETTERS)
    small.subset(font)
    order, shapes, glyphs = font.getGlyphOrder(), font.getGlyphSet(), {}
    for g in order:
        pen = TTGlyphPen(shapes)
        shapes[g].draw(Cu2QuPen(pen, max_err=font["head"].unitsPerEm / 2000, reverse_direction=True))
        glyphs[g] = pen.glyph()
    font["loca"], font["glyf"] = newTable("loca"), newTable("glyf")
    font["glyf"].glyphOrder, font["glyf"].glyphs = order, glyphs
    del font["CFF "]
    font["glyf"].compile(font)
    font["maxp"].tableVersion = 0x00010000
    for k in "maxZones maxTwilightPoints maxStorage maxFunctionDefs maxInstructionDefs maxStackElements maxSizeOfInstructions maxComponentElements".split():
        setattr(font["maxp"], k, int(k == "maxZones"))
    font["maxp"].compile(font)
    font["post"].formatType, font["post"].extraNames, font["post"].mapping, font["post"].glyphOrder = 2.0, [], {}, order
    font.sfntVersion = "\000\001\000\000"
    for r in font["name"].names:
        if r.nameID in (1, 16):
            r.string = str(r).replace("Inter", name)
    font.save(to)


def inter(name="Inter TT"):
    """register the two weights the figures use and give back the name to ask for"""
    to = Path(tempfile.mkdtemp())
    for weight in ("regular", "semibold"):
        path = font_manager.findfont(font_manager.FontProperties(family="Inter", weight=weight), fallback_to_default=False)
        if not path.endswith(".otf"):
            return "Inter"
        truetype(path, name, to / f"{weight}.ttf")
        font_manager.fontManager.addfont(to / f"{weight}.ttf")
    return name
