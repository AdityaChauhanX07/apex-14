"""The looks to choose from. One of them becomes `paper` and is used for the paper and the slides."""
base = {"ink": "#191919", "soft": "#5c5c5c", "line": "#e2e2e2", "none": "#ececec", "fill": "#d9d9d9", "quiet": "#8a8a8a", "font": ["Inter"], "dark_from": 1, "dark_on_again": False}
STYLES = {
    # blue for straight away, orange for after re-tuning
    "a": base | {"first": "#257de0", "again": "#f47230", "dark_on_again": True, "steps": ["#84b9f3", "#519ced", "#257de0", "#1b64be", "#0f4a96", "#0b2d5c"], "shade": ["#fdf1ea", "#f47230", "#7a2d08"]},
    # everything grey, one red for the number that counts
    "b": base | {"first": "#6b6b6b", "again": "#d2232a", "quiet": "#a3a3a3", "steps": ["#b4b4b4", "#999999", "#7d7d7d", "#616161", "#464646", "#2b2b2b"], "shade": ["#fbeeee", "#d2232a", "#5c0a0e"]},
    # book look: letters like the text of the paper, teal and violet
    "c": base | {"font": ["Liberation Serif"], "first": "#00897b", "again": "#6a4ce2", "steps": ["#68bfb3", "#3aa99a", "#00897b", "#006f63", "#00554c", "#003a34"], "shade": ["#f1eefc", "#6a4ce2", "#2a1673"]},
}
STYLES["paper"] = STYLES["a"]
