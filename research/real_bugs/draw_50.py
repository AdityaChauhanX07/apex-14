"""Draw the 50 entries the author sorts and write an empty sheet for them: python draw_50.py <sheet.xlsx>

The draw is plain random from all entries, whatever their source. Which ones came out goes into author_50.csv. The rules on
the sheet are those of the log in ../03-design.md. Needs openpyxl.
"""
import csv, random, sys
from pathlib import Path

from openpyxl import Workbook
from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
from openpyxl.worksheet.datavalidation import DataValidation

HERE = Path(__file__).resolve().parent
KINDS = {
    "does not count": "No calculated number was wrong, or the text does not say so. Crashes, error messages, plots, documentation, installation and wrong labels go here.",
    "wrong sign": "A plus where a minus should be, or the other way round.",
    "missing term": "A part of an equation was left out: something added, subtracted or multiplied, or a limit such as \"not below zero\".",
    "wrong number": "A fixed number in an equation had the wrong value, powers and physical constants included.",
    "unit mix-up": "A value was used in the wrong unit: degrees for radians, km/h for m/s, hours for seconds.",
    "something else": "A calculated number was wrong for another reason, or the text does not say what the mistake was. Wrong variable, shifted time steps, a value never set, a wrong condition.",
}
entries = list(csv.DictReader(open(HERE / "entries.csv")))
drawn = random.Random(20261231).sample(entries, 50)
with open(HERE / "author_50.csv", "w", newline="") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(["row", "source", "version", "number"])
    w.writerows([n, r["source"], r["version"], r["number"]] for n, r in enumerate(drawn, 1))

book = Workbook()
sheet, rules = book.active, book.create_sheet("Rules")
sheet.title = "Entries"
font = lambda **k: Font(name="Arial", size=10, **k)
wrap, thin = Alignment(wrap_text=True, vertical="top", horizontal="left"), Side(style="thin", color="D9D9D9")
yellow, grey = PatternFill("solid", fgColor="FFF9D6"), PatternFill("solid", fgColor="EFEFEF")

sheet["A1"] = "Pick an answer in each yellow cell of column E. The meaning of the six answers is on the sheet Rules."
sheet["A1"].font = font(bold=True)
sheet["A2"] = "Judge by the text alone, without looking anything up. The note is optional."
sheet["A2"].font = font()
sheet["D3"], sheet["E3"] = "Answers given so far", "=COUNTA(E6:E55)"
sheet["D3"].font, sheet["E3"].font = font(), font(bold=True)
sheet["D3"].alignment, sheet["E3"].alignment = Alignment(horizontal="right"), Alignment(horizontal="left")
rows = [["Row", "Source", "Version", "Entry", "Your answer", "Note"],
        ["example", "made up", "", "Fixed the wind speed, which was read in km/h and used as m/s.", "unit mix-up", "this row is not one of the 50"],
        *([n, r["source"], r["version"], r["entry"], None, None] for n, r in enumerate(drawn, 1))]
for y, row in enumerate(rows, 4):
    for x, value in enumerate(row, 1):
        c = sheet.cell(y, x, value)
        c.font, c.alignment, c.border = font(bold=y == 4, italic=y == 5, color="7F7F7F" if y == 5 else "000000"), wrap, Border(bottom=thin)
        if y == 4:
            c.fill = grey
        elif y > 5 and x == 5:
            c.fill = yellow
    if y > 4:
        sheet.row_dimensions[y].height = 14 * max(1, -(-len(row[3]) // 82)) + 4
for column, width in zip("ABCDEF", (9, 9, 10, 85, 18, 34)):
    sheet.column_dimensions[column].width = width
sheet.freeze_panes = "A5"
pick = DataValidation(type="list", formula1='"' + ",".join(KINDS) + '"', allow_blank=True, showErrorMessage=True,
                      errorTitle="Not one of the six answers", error="Please pick an answer from the list.")
sheet.add_data_validation(pick)
pick.add("E6:E55")
sheet.page_setup.orientation, sheet.page_setup.fitToWidth, sheet.page_setup.fitToHeight = "landscape", 1, 0
sheet.sheet_properties.pageSetUpPr.fitToPage = True

lines = [("Answer", "When"), *KINDS.items(), ("", ""),
         ("Several mistakes in one entry", "The first one that made a calculated number wrong decides."),
         ("Not sure if it counts", "It counts only if the text says or clearly implies that a calculated number was wrong.")]
for y, (a, b) in enumerate(lines, 1):
    for x, value in ((1, a), (2, b)):
        c = rules.cell(y, x, value)
        c.font, c.alignment = font(bold=x == 1 or y == 1), wrap
rules.column_dimensions["A"].width, rules.column_dimensions["B"].width = 30, 95
book.save(sys.argv[1])
print({s: sum(r["source"] == s for r in drawn) for s in ("pvlib", "airGR", "VIC")}, "drawn from", len(entries))
