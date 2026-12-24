"""Generate bcm.bob, the Phoebus screen of the LINAC beam charge monitors.

Macros: P = iocprefix, R = device name. System PVs are $(P):$(R):<PV>, those of a
monitor $(P):$(R)<monitor>:<PV>, e.g. LINAC:DIAG:BCMTM001:Charge.

    python opi/make_bob.py        # rewrites opi/bcm.bob
"""

from pathlib import Path
from xml.sax.saxutils import escape

MONITORS = "TE001 TP001 TT002 TL001 TR001 TT001 TB002 TE002 TM001".split()     # ADC channels
STATES = "LSP LBT LAC AMR".split()
SYS = "$(P):$(R):"
TEAL, GREY, DARK = (111, 154, 154), (200, 200, 200), (150, 170, 170)
YELLOW, BLACK, WHITE = (255, 255, 200), (0, 0, 0), (255, 255, 255)
GREEN, RED, ORANGE = (60, 200, 60), (230, 40, 40), (240, 160, 60)
TRACES = [(255, 220, 0), (0, 200, 255), (255, 120, 120), (120, 255, 120), (255, 140, 0),
          (190, 140, 255), (255, 255, 255), (120, 160, 255), (255, 60, 200)]


def color(tag, rgb):
    return '<{0}><color red="{1}" green="{2}" blue="{3}"/></{0}>'.format(tag, *rgb)


def font(size=14, bold=False):
    style = "BOLD" if bold else "REGULAR"
    return f'<font><font family="Liberation Sans" style="{style}" size="{size:.1f}"/></font>'


def widget(kind, name, x, y, w, h, body, version="2.0.0"):
    return (f'<widget type="{kind}" version="{version}"><name>{escape(name)}</name>'
            f"<x>{x}</x><y>{y}</y><width>{w}</width><height>{h}</height>{body}</widget>")


def pv(name):
    return f"<pv_name>{name}</pv_name>"


def rect(name, x, y, w, h, rgb):
    return widget("rectangle", name, x, y, w, h, f'<line_width>0</line_width>{color("background_color", rgb)}')


def label(text, x, y, w, h=24, size=13, bold=False, align=0, fg=BLACK):
    return widget("label", text, x, y, w, h,
                  f'<text>{escape(text)}</text>{font(size, bold)}{color("foreground_color", fg)}'
                  f"<horizontal_alignment>{align}</horizontal_alignment><vertical_alignment>1</vertical_alignment>")


def update(name, x, y, w, h=24, size=13, prec=-1, fmt=0, units=False, bg=YELLOW, align=2):
    return widget("textupdate", name, x, y, w, h,
                  f'{pv(name)}{font(size)}{color("background_color", bg)}<transparent>false</transparent>'
                  f"<format>{fmt}</format><precision>{prec}</precision><show_units>{str(units).lower()}</show_units>"
                  f"<horizontal_alignment>{align}</horizontal_alignment><vertical_alignment>1</vertical_alignment>")


def led(name, x, y, size=20, on=GREEN, off=RED):
    return widget("led", name, x, y, size, size, f'{pv(name)}{color("off_color", off)}{color("on_color", on)}')


def combo(name, x, y, w, h=24):
    return widget("combo", name, x, y, w, h, f"{pv(name)}{font(13)}")


def toggle(name, x, y, w, h=24, on=ORANGE):
    return widget("bool_button", name, x, y, w, h,
                  f'{pv(name)}<labels_from_pv>true</labels_from_pv>{font(13)}{color("off_color", GREY)}'
                  f'{color("on_color", on)}', "2.0.0")


def button(text, name, x, y, w, h=26, confirm=None):
    ask = (f"<confirm_message>{escape(confirm)}</confirm_message><show_confirm_dialog>true</show_confirm_dialog>"
           if confirm else "")
    return widget("action_button", text, x, y, w, h,
                  f'<actions><action type="write_pv"><pv_name>{name}</pv_name><value>1</value>'
                  f"<description>{escape(text)}</description></action></actions>{pv(name)}"
                  f"<text>{escape(text)}</text>{font(13)}{ask}", "3.0.0")


def plot(name, x, y, w, h, title, traces):
    def axis(tag, text, extra=""):
        return (f"<{tag}><title>{text}</title><autoscale>true</autoscale><log_scale>false</log_scale>"
                f"<show_grid>true</show_grid><visible>true</visible>{extra}</{tag}>")
    ts = "".join(f"<trace><name>{n}</name><x_pv/><y_pv>{y_pv}</y_pv><err_pv/><axis>0</axis><trace_type>1</trace_type>"
                 f'{color("color", rgb)}<line_width>1</line_width><point_type>0</point_type><visible>true</visible></trace>'
                 for n, y_pv, rgb in traces)
    return widget("xyplot", name, x, y, w, h,
                  f'<title>{title}</title><show_legend>true</show_legend>{color("foreground_color", WHITE)}'
                  f'{color("background_color", BLACK)}{axis("x_axis", "event (last on the right)")}'
                  f'<y_axes>{axis("y_axis", "Charge [nC]", color("color", WHITE))}</y_axes><traces>{ts}</traces>',
                  "3.0.0")


def screen():
    w = [rect("title_bar", 0, 0, 1240, 46, TEAL),
         label("LINAC Beam Charge Monitors  $(P):$(R)", 12, 8, 480, 30, 19, True, fg=WHITE)]
    for i, (text, name) in enumerate((("Timing", "TswOnline"), ("ADC", "AdcOnline"),
                                      ("Gain lines", "LinesOnline"), ("Calibration", "CalLoaded"),
                                      ("Clock", "ClockSync"))):
        x = 508 + 100 * i
        w += [led(SYS + name, x, 13), label(text, x + 23, 11, 76, fg=WHITE)]
    w += [update(SYS + "Simulated", 1010, 11, 90, align=1), toggle(SYS + "Enable", 1130, 9, 90, 28, GREEN)]

    # machine state and counters
    y = 54
    x = 12
    for text, name, lw, vw, kw in (("State", "State", 40, 80, {"align": 1}), ("", "Mode", 0, 85, {"align": 1}),
                                   ("TSW", "TSW", 35, 70, {"fmt": 4}), ("Events", "Updates", 50, 80, {}),
                                   ("Rate", "Rate", 35, 70, {"units": True}), ("Age", "DataAge", 32, 60, {"units": True}),
                                   ("Overruns e / p", "OverrunsE", 95, 60, {}), ("", "OverrunsP", 0, 60, {}),
                                   ("Mixed cycles e / p", "MismatchesE", 135, 60, {}), ("", "MismatchesP", 0, 60, {})):
        if text:
            w.append(label(text, x, y, lw))
        w.append(update(SYS + name, x + lw, y, vw, **kw))
        x += lw + vw + (4 if name in ("State", "OverrunsE", "MismatchesE") else 10)
    w.append(update(SYS + "Message", 12, 84, 1216, 22, 12, fmt=6, bg=GREY, align=0))

    # one row for each monitor
    y = 114
    head = [("Monitor", 12, 70), ("Charge [nC]", 86, 90), ("Electrons, last by state [nC]", 184, 264),
            ("Positrons, last by state [nC]", 456, 264), ("Gain", 728, 80), ("read", 812, 50),
            ("Invert", 868, 55), ("CAL", 929, 55), ("V/nC", 990, 55), ("Signal [V]", 1051, 75),
            ("Cal. [V]", 1130, 60), ("factor", 1192, 45)]
    w.append(rect("table_head", 0, y, 1240, 46, DARK))
    w += [label(t, hx, y + 1, hw, 22, 12, True, 1) for t, hx, hw in head]
    for i, s in enumerate(STATES):
        w += [label(s, 184 + 66 * i, y + 23, 64, 20, 11, align=1), label(s, 456 + 66 * i, y + 23, 64, 20, 11, align=1)]
    for row, m in enumerate(MONITORS):
        yy, p = y + 50 + 27 * row, f"$(P):$(R){m}:"
        w += [label(m, 12, yy, 70, bold=True), update(p + "Charge", 86, yy, 90, prec=3, size=14)]
        for i in range(4):
            w += [update(f"{p}ChargeE[{i}]", 184 + 66 * i, yy, 64, prec=3, fmt=1, size=12),
                  update(f"{p}ChargeP[{i}]", 456 + 66 * i, yy, 64, prec=3, fmt=1, size=12)]
        w += [combo(p + "Gain", 728, yy, 80), update(p + "GainRB", 812, yy, 50), toggle(p + "Invert", 868, yy, 55),
              toggle(p + "CalLine", 929, yy, 55), update(p + "Factor", 990, yy, 55),
              update(p + "Volts", 1051, yy, 75, prec=4), update(p + "CalVolts", 1130, yy, 58, prec=3),
              update(p + "CalFactor", 1192, yy, 45, prec=2)]

    # commands
    y = 416
    w += [rect("commands", 0, y, 1240, 72, DARK),
          button("Initialize", SYS + "Init", 12, y + 6, 110,
                 confirm="Set up ADCs and gain lines again? Inversion and CAL go off."),
          button("Load calibration", SYS + "CalLoad", 130, y + 6, 130),
          button("Calibrate", SYS + "Calibrate", 268, y + 6, 100), update(SYS + "CalBusy", 372, y + 7, 70, align=1),
          label("Apply factors", 456, y + 7, 90), toggle(SYS + "CalApply", 546, y + 7, 60),
          button("Reset sums", SYS + "SumReset", 640, y + 6, 100, confirm="Clear the charge sums?"),
          update(SYS + "SumsPaused", 746, y + 7, 80, align=1),
          label("Test only:", 12, y + 40, 70, bold=True), label("force state", 86, y + 40, 75),
          combo(SYS + "ForceState", 162, y + 40, 80), combo(SYS + "ForceMode", 248, y + 40, 100),
          label("fixed ADC values", 372, y + 40, 110), toggle(SYS + "TestPattern", 484, y + 40, 122, on=RED),
          label("timing word", 640, y + 40, 100), toggle(SYS + "TswAt", 746, y + 40, 100),
          label("Clock error", 862, y + 7, 80), update(SYS + "ClockError", 944, y + 7, 90, units=True),
          label("CPU counter fast by", 1044, y + 7, 125), update(SYS + "ClockFast", 1168, y + 7, 66, prec=2),
          label("Late polls", 862, y + 40, 80), update(SYS + "LatePolls", 944, y + 40, 90)]

    # last events and sums
    events, sums = [], []
    for i, (title, k) in enumerate((("Electrons", "E"), ("Positrons", "P"))):
        events.append(plot(title, 2 + 612 * i, 2, 608, 288, title,
                           [(m, f"$(P):$(R){m}:History{k}", TRACES[n]) for n, m in enumerate(MONITORS)]))
        x = 90 + 560 * i
        sums.append(label(f"{title}, sum by state [nC]", x, 2, 520, 22, 13, True, 1))
        for c, state in enumerate(STATES):
            sums += [label(state, x + 130 * c, 24, 125, 20, 12, align=1),
                     update(f"{SYS}Events{k}[{c}]", x + 130 * c, 45, 125, 22, 12, prec=0, fmt=1)]
            sums += [update(f"$(P):$(R){m}:Sum{k}[{c}]", x + 130 * c, 72 + 24 * n, 125, 22, 12, prec=1, fmt=1)
                     for n, m in enumerate(MONITORS)]
    sums += [label("Events", 10, 45, 75, 22, bold=True)]
    sums += [label(m, 10, 72 + 24 * n, 75, 22, bold=True) for n, m in enumerate(MONITORS)]
    tabs = "".join(f"<tab><name>{t}</name><children>{''.join(c)}</children></tab>"
                   for t, c in (("Last events", events), ("Sums", sums)))
    w.append(widget("tabs", "tabs", 4, 494, 1232, 326, f"<tabs>{tabs}</tabs><tab_height>28</tab_height>"))
    body = "\n  ".join(w)
    return (f'<?xml version="1.0" encoding="UTF-8"?>\n<display version="2.0.0">\n'
            f"  <name>LINAC Beam Charge Monitors $(P):$(R)</name>\n  <width>1240</width>\n  <height>820</height>\n"
            f'  {color("background_color", GREY)}\n  <macros><P>LINAC:DIAG</P><R>BCM</R></macros>\n  {body}\n</display>\n')


if __name__ == "__main__":
    out = Path(__file__).with_name("bcm.bob")
    out.write_text(screen())
    print(out)
