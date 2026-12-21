# -*- coding: utf-8 -*-
"""生成课堂展示 PPTX（python-pptx）

输出：docs/桌宠四足机器人_课堂展示.pptx
素材：docs/展示材料/figures/fig00–fig06、sim 输出图表、硬件设计/figures/fig65
"""
from pathlib import Path

from PIL import Image
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt
from lxml import etree

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / "docs"
FIG = DOCS / "展示材料" / "figures"
SIM_EMB = ROOT / "sim" / "embedded" / "out"
SIM_PET = ROOT / "sim" / "pet"
HW_FIG = ROOT / "硬件设计" / "figures"
OUT = DOCS / "桌宠四足机器人_课堂展示.pptx"

SW, SH = 13.333, 7.5
ML, MR = 0.6, 0.6
CW = SW - ML - MR

NAVY = "0F2742"
BLUE = "1F4E79"
INK = "1F2937"
MUTED = "64748B"
BG = "F6F8FB"
WHITE = "FFFFFF"
BORDER = "DFE6EF"
ICE = "CADCFC"
ORANGE = "E67E22"
GREEN = "2E7D32"
RED = "C0392B"
PURPLE = "6B3FA0"
CODE_BG = "0F2233"
CODE_TXT = "E2E8F0"
CODE_DIM = "7C93AA"

FONT_T = "STZhongsong"
FONT_B = "Microsoft YaHei"
FONT_M = "Consolas"
FONT_N = "Georgia"

A_LEFT = PP_ALIGN.LEFT
A_CENTER = PP_ALIGN.CENTER
A_RIGHT = PP_ALIGN.RIGHT


def rgb(h):
    return RGBColor.from_string(h)


def style_run(run, size=12, bold=False, color=INK, font=FONT_B, italic=False, spc=None):
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.italic = italic
    run.font.color.rgb = rgb(color)
    run.font.name = font
    rPr = run._r.get_or_add_rPr()
    for tag in ("a:ea", "a:cs"):
        el = rPr.find(qn(tag))
        if el is None:
            el = etree.SubElement(rPr, qn(tag))
        el.set("typeface", font)
    if spc is not None:
        rPr.set("spc", str(int(spc * 100)))


def add_text(slide, x, y, w, h, paras, anchor="top", wrap=True):
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame
    tf.word_wrap = wrap
    tf.margin_left = Inches(0)
    tf.margin_right = Inches(0)
    tf.margin_top = Inches(0)
    tf.margin_bottom = Inches(0)
    tf.vertical_anchor = {"top": MSO_ANCHOR.TOP, "middle": MSO_ANCHOR.MIDDLE,
                          "bottom": MSO_ANCHOR.BOTTOM}[anchor]
    for i, para in enumerate(paras):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = para.get("align", A_LEFT)
        if "line" in para:
            p.line_spacing = para["line"]
        if "before" in para:
            p.space_before = Pt(para["before"])
        if "after" in para:
            p.space_after = Pt(para["after"])
        for txt, st in para["runs"]:
            r = p.add_run()
            r.text = txt
            style_run(r, **st)
    return tb


def P(runs, **kw):
    d = {"runs": runs}
    d.update(kw)
    return d


def R(text, **st):
    return (text, st)


def add_rect(slide, x, y, w, h, fill=None, line=None, lw=0.75, radius=None):
    shp = slide.shapes.add_shape(
        MSO_SHAPE.ROUNDED_RECTANGLE if radius is not None else MSO_SHAPE.RECTANGLE,
        Inches(x), Inches(y), Inches(w), Inches(h))
    if radius is not None:
        shp.adjustments[0] = radius
    if fill:
        shp.fill.solid()
        shp.fill.fore_color.rgb = rgb(fill)
    else:
        shp.fill.background()
    if line:
        shp.line.color.rgb = rgb(line)
        shp.line.width = Pt(lw)
    else:
        shp.line.fill.background()
    shp.shadow.inherit = False
    return shp


def add_oval(slide, x, y, d, fill=None, line=None, lw=1.0):
    shp = slide.shapes.add_shape(MSO_SHAPE.OVAL, Inches(x), Inches(y), Inches(d), Inches(d))
    if fill:
        shp.fill.solid()
        shp.fill.fore_color.rgb = rgb(fill)
    else:
        shp.fill.background()
    if line:
        shp.line.color.rgb = rgb(line)
        shp.line.width = Pt(lw)
    else:
        shp.line.fill.background()
    shp.shadow.inherit = False
    return shp


def add_pic_fit(slide, path, x, y, w, h):
    im = Image.open(path)
    iw, ih = im.size
    s = min(w / iw, h / ih)
    nw, nh = iw * s, ih * s
    px, py = x + (w - nw) / 2, y + (h - nh) / 2
    slide.shapes.add_picture(str(path), Inches(px), Inches(py), Inches(nw), Inches(nh))
    return px, py, nw, nh


def set_notes(slide, text):
    slide.notes_slide.notes_text_frame.text = text


prs = Presentation()
prs.slide_width = Inches(SW)
prs.slide_height = Inches(SH)
BLANK = prs.slide_layouts[6]
TOTAL = 22
_page = 0


def new_slide(bg=BG):
    global _page
    _page += 1
    s = prs.slides.add_slide(BLANK)
    if bg:
        s.background.fill.solid()
        s.background.fill.fore_color.rgb = rgb(bg)
    return s


def footer(slide):
    c = "94A3B8"
    add_rect(slide, ML, 7.16, 0.07, 0.14, fill=ORANGE)
    add_text(slide, ML + 0.16, 7.11, 6.0, 0.24,
             [P([R("DeskPet V5.2 · 桌宠四足机器人 · 嵌入式系统大作业", size=8, color=c)])])
    add_text(slide, SW - MR - 1.2, 7.11, 1.2, 0.24,
             [P([R(f"{_page:02d} / {TOTAL:02d}", size=8.5, color=c, font=FONT_M)], align=A_RIGHT)])


def header(slide, tag, title, subtitle=None):
    add_text(slide, ML, 0.24, 11.0, 0.24,
             [P([R(tag, size=8.5, bold=True, color=ORANGE, spc=1.4)])])
    add_text(slide, ML, 0.46, CW, 0.58,
             [P([R(title, size=24, bold=True, color=NAVY, font=FONT_T, spc=1.2)])])
    if subtitle:
        add_text(slide, ML, 1.05, CW, 0.30,
                 [P([R(subtitle, size=10.5, color=MUTED)])])


def image_slide(img, notes=""):
    s = new_slide(BG)
    s.shapes.add_picture(str(img), 0, 0, Inches(SW), Inches(SH))
    if notes:
        set_notes(s, notes)
    return s


def card(slide, x, y, w, h, fill=WHITE, line=BORDER, radius=0.055):
    return add_rect(slide, x, y, w, h, fill=fill, line=line, radius=radius)


def code_card(slide, x, y, w, h, fname, lines, size=8.9):
    add_rect(slide, x, y, w, h, fill=CODE_BG, radius=0.05)
    for i, col in enumerate((ORANGE, "F6C177", "93C5FD")):
        add_oval(slide, x + 0.20 + i * 0.20, y + 0.16, 0.09, fill=col)
    add_text(slide, x + 0.86, y + 0.09, w - 1.0, 0.24,
             [P([R(fname, size=8.3, color=CODE_DIM, font=FONT_M)])])
    paras = []
    for item in lines:
        if isinstance(item, tuple):
            text, kind = item
        else:
            text, kind = item, "code"
        col = CODE_DIM if kind == "c" else CODE_TXT
        paras.append(P([R(text, size=size, color=col, font=FONT_M)], line=1.12, after=0))
    add_text(slide, x + 0.22, y + 0.42, w - 0.38, h - 0.52, paras)


def kpi_card(slide, x, y, w, h, value, unit, label, accent=ORANGE):
    card(slide, x, y, w, h)
    add_rect(slide, x, y + 0.16, 0.06, h - 0.32, fill=accent)
    runs = [R(value, size=21, bold=True, color=NAVY, font=FONT_N)]
    if unit:
        runs.append(R(" " + unit, size=9.2, color=MUTED))
    add_text(slide, x + 0.22, y + 0.12, w - 0.32, 0.44, [P(runs)])
    add_text(slide, x + 0.22, y + 0.62, w - 0.32, 0.42,
             [P([R(label, size=8.4, color=MUTED)], line=1.02)])


def stripe(slide, x, y, w, h, text, fill="EAF2FB", accent=ORANGE, size=10.0, color=NAVY, bold=False):
    add_rect(slide, x, y, w, h, fill=fill, radius=0.12)
    add_rect(slide, x, y + 0.12, 0.08, h - 0.24, fill=accent)
    add_text(slide, x + 0.28, y + 0.05, w - 0.42, h - 0.10,
             [P([R(text, size=size, color=color, bold=bold)], line=1.12)], anchor="middle")


def add_table(slide, x, y, w, h, col_w, rows, fs=9.0, hfs=9.0, row_h=None,
              header_fill=BLUE, zebra="F1F5F9"):
    nr, nc = len(rows), len(rows[0])
    shp = slide.shapes.add_table(nr, nc, Inches(x), Inches(y), Inches(w), Inches(h))
    tbl = shp.table
    tbl.first_row = True
    tbl.horz_banding = False
    for i, cw in enumerate(col_w):
        tbl.columns[i].width = Inches(cw)
    if row_h:
        for i, rh in enumerate(row_h):
            tbl.rows[i].height = Inches(rh)
    for r_i, row in enumerate(rows):
        for c_i, val in enumerate(row):
            cell = tbl.cell(r_i, c_i)
            cell.margin_left = Inches(0.09)
            cell.margin_right = Inches(0.07)
            cell.margin_top = Inches(0.04)
            cell.margin_bottom = Inches(0.04)
            cell.vertical_anchor = MSO_ANCHOR.MIDDLE
            cell.fill.solid()
            if r_i == 0:
                cell.fill.fore_color.rgb = rgb(header_fill)
            else:
                cell.fill.fore_color.rgb = rgb(WHITE if r_i % 2 == 1 else zebra)
            tf = cell.text_frame
            tf.word_wrap = True
            p = tf.paragraphs[0]
            p.alignment = A_LEFT
            run = p.add_run()
            run.text = str(val)
            if r_i == 0:
                style_run(run, size=hfs, bold=True, color=WHITE)
            else:
                style_run(run, size=fs, bold=(c_i == 0), color=NAVY if c_i == 0 else INK)
    return tbl


def code_slide(tag, title, subtitle, fname, code_lines, formula_lines, kpis,
               chart_img, chart_cap, insight, notes, code_size=8.9):
    s = new_slide(BG)
    header(s, tag, title, subtitle)
    code_card(s, 0.55, 1.5, 5.55, 3.3, fname, code_lines, size=code_size)
    card(s, 0.55, 4.95, 5.55, 1.05)
    add_text(s, 0.78, 5.06, 5.15, 0.86,
             [P([R(formula_lines[0], size=9.0, color=NAVY, bold=True)], line=1.15),
              P([R(formula_lines[1], size=8.8, color=MUTED)], line=1.15)])
    for i, (v, u, lab, ac) in enumerate(kpis):
        kpi_card(s, 6.35 + i * 2.2, 1.5, 2.03, 1.05, v, u, lab, accent=ac)
    card(s, 6.35, 2.72, 6.43, 3.28)
    add_pic_fit(s, chart_img, 6.49, 2.84, 6.15, 2.62)
    add_text(s, 6.5, 5.5, 6.15, 0.36,
             [P([R(chart_cap, size=8.1, color=MUTED)], line=1.05)])
    stripe(s, 0.55, 6.18, 12.23, 0.72, insight, size=9.6)
    footer(s)
    set_notes(s, notes)
    return s

def divider(num, title, desc, pages, active, notes):
    s = new_slide(NAVY)
    add_rect(s, 0, 0, SW, 0.09, fill=ORANGE)
    add_rect(s, 0.78, 2.05, 0.08, 2.35, fill=ORANGE)
    add_text(s, 1.1, 2.15, 2.2, 1.3,
             [P([R(num, size=88, bold=True, color=ORANGE, font=FONT_N)])])
    add_text(s, 1.1, 3.55, 2.2, 0.4,
             [P([R("PART " + num, size=11, bold=True, color=ICE, font=FONT_M, spc=2.0)])])
    add_text(s, 3.55, 2.25, 8.2, 0.8,
             [P([R(title, size=42, bold=True, color=WHITE, font=FONT_T, spc=2.0)])])
    add_text(s, 3.6, 3.25, 8.4, 0.7,
             [P([R(desc, size=14.5, color=ICE)], line=1.3)])
    add_text(s, 3.6, 3.98, 4.0, 0.3,
             [P([R(pages, size=10.5, color="7F93AA", font=FONT_M)])])
    names = ["01 项目总述", "02 硬件连接与实现", "03 软件设计", "04 总结"]
    widths = [1.55, 2.25, 1.65, 1.1]
    x = 0.8
    for i, (nm, w) in enumerate(zip(names, widths)):
        col = ORANGE if i == active else "5B7188"
        add_text(s, x, 6.25, w, 0.3,
                 [P([R(nm, size=9.5, bold=(i == active), color=col)])])
        if i < 3:
            add_text(s, x + w + 0.12, 6.25, 0.3, 0.3,
                     [P([R("→", size=9.5, color="41566B")])])
        x += w + 0.45
    footer(s)
    set_notes(s, notes)
    return s


# ============================================================ 01 封面
s = new_slide(NAVY)
add_rect(s, 0, 0, SW, 0.09, fill=ORANGE)
add_rect(s, ML + 0.02, 1.62, 0.08, 2.2, fill=ORANGE)
add_text(s, ML + 0.3, 1.15, 6.4, 0.3,
         [P([R("嵌入式系统大作业 · 2026", size=10, bold=True, color=ORANGE, spc=2.0)])])
add_text(s, ML + 0.3, 1.75, 6.6, 0.95,
         [P([R("桌宠四足机器人", size=50, bold=True, color=WHITE, font=FONT_T, spc=2.5)])])
add_text(s, ML + 0.3, 2.78, 6.6, 0.5,
         [P([R("DeskPet V5.2 · 2S 轻量版 + 膝 2:1 连杆", size=18, color=ICE, font=FONT_T, spc=0.8)])])
add_text(s, ML + 0.3, 3.48, 6.5, 0.72,
         [P([R("STM32F411 ｜ PCA9685 ｜ 13 路舵机 ｜ 分层固件 ｜ 四层仿真验证",
               size=11.5, color="A9BBD0")], line=1.3)])
add_text(s, ML + 0.3, 4.95, 6.5, 0.34,
         [P([R("0.982 kg", size=15, bold=True, color=WHITE, font=FONT_N),
             R("  ·  4×MG996R 俯仰 + 9×MG90S  ·  100 Hz 步态  ·  47.1 mm/s 爬行", size=10.0, color=ICE)])])
add_text(s, ML + 0.3, 6.35, 6.5, 0.3,
         [P([R("wyaaog · 2026.12", size=10.5, color=ICE)])])
add_text(s, ML + 0.3, 6.68, 6.5, 0.26,
         [P([R("github.com/wyaaog/deskpet-quadruped", size=8.8, color="7F93AA", font=FONT_M)])])
card(s, 7.72, 1.08, 4.98, 4.36, fill=WHITE, line=None, radius=0.04)
add_pic_fit(s, HW_FIG / "fig65_全零件爆炸图.png", 7.92, 1.26, 4.58, 4.0)
add_text(s, 7.72, 5.55, 4.98, 0.55,
         [P([R("V5.1 整机爆炸图 · 37 件打印件 + 13 路舵机", size=8.8, color="A9BBD0")], align=A_CENTER),
          P([R("0.982 kg（2S 电池 + 膝 2:1 连杆）· 140 × 130 × 50 mm", size=8.8, color="7F93AA")], align=A_CENTER)])
set_notes(s, "各位老师、同学好。我们做的是桌宠四足机器人 DeskPet V5.2：受 3S 电池政策限制，回到 2S 18650 轻量版——俯仰 4 路 MG996R，外展/膝/尾 9 路 MG90S；膝四连杆改为 2:1（曲柄1 16→7.6 mm、连杆 24.1→28.6 mm），步态取候选 C 中间档（0.85Hz/0.82/23mm/11mm），主控 STM32F411，整机 0.982 kg。"
             "今天按四个部分汇报：先总述目标和验证体系；第二部分讲硬件连接与实现，直接对照我们重画的背板原理图；"
             "第三部分讲软件，结合关键代码和仿真/实测数据；最后总结结论、风险与现场演示。")

# ============================================================ 02 目录
s = new_slide(BG)
header(s, "CONTENTS · 汇报路线", "总述 → 硬件连接与实现 → 软件设计 → 总结",
       "硬件部分结合原理图展开；软件部分结合代码与仿真数据展开")
rows = [
    ("01", "项目总述", "目标与验收指标 · 系统总览 · 四层验证体系", "P4 – P6"),
    ("02", "硬件连接与实现", "背板原理图 · 电源与采样 · 主控引脚 · 舵机驱动 · 外设接口 · 电路校核", "P8 – P13"),
    ("03", "软件设计", "分层架构与参数链 · 运动控制 · 表情与通信 · 实时调度与验证", "P15 – P18"),
    ("04", "总结", "结论与风险 · Wokwi 现场演示 · Q&A 备份", "P20 – P22"),
]
y = 1.52
for num, t, d, pg in rows:
    card(s, ML, y, 7.55, 1.03)
    add_text(s, ML + 0.22, y + 0.19, 0.85, 0.6,
             [P([R(num, size=23, bold=True, color=ORANGE, font=FONT_N)])])
    add_text(s, ML + 1.15, y + 0.15, 5.2, 0.38,
             [P([R(t, size=14.5, bold=True, color=NAVY, font=FONT_T)])])
    add_text(s, ML + 1.15, y + 0.56, 5.75, 0.36,
             [P([R(d, size=9.0, color=MUTED)], line=1.05)])
    add_text(s, ML + 6.7, y + 0.34, 0.72, 0.32,
             [P([R(pg, size=9.0, color=MUTED, font=FONT_M)], align=A_RIGHT)])
    y += 1.17

add_rect(s, 8.45, 1.52, 4.28, 4.54, fill=NAVY, radius=0.05)
add_text(s, 8.75, 1.78, 3.7, 0.3,
         [P([R("汇报主线", size=9.5, bold=True, color=ORANGE, spc=2.0)])])
add_text(s, 8.75, 2.2, 3.72, 2.85,
         [P([R("一台 0.982 kg 的 3-DOF 桌宠", size=17.5, color=WHITE, font=FONT_T, spc=1.0)], line=1.42),
          P([R("原理图 → 代码 → 仿真数据，一条线讲清硬件与软件。",
               size=16.5, color=WHITE, font=FONT_T, spc=1.0)], line=1.42, before=8)])
add_text(s, 8.75, 5.32, 3.72, 0.3,
         [P([R("4 个部分 · 2 张原理图页 · 13 路舵机 · 22 页", size=9.5, color=ICE, font=FONT_M)])])
footer(s)
set_notes(s, "汇报分四部分：第一部分总述目标、指标、系统总览与验证体系；第二部分是硬件连接与实现，对照重新设计的实线版原理图，"
             "依次讲电源、主控引脚、舵机驱动链、外设接口与电路校核；第三部分是软件设计，结合代码讲架构、运动控制、交互通信和实时调度；"
             "最后总结结论与风险，并做 Wokwi 现场演示。")

# ============================================================ 分隔 01
divider("01", "项目总述",
        "目标与验收指标 · 系统总览 · 四层验证体系",
        "P4 – P6", 0,
        "进入第一部分，项目总述。先用三页把目标与验收指标、系统总览和四层验证体系讲清楚，再进入硬件。")

# ============================================================ 03 目标与指标
s = new_slide(BG)
header(s, "01 · 项目总述", "目标：一台放在桌面上“活着”的四足桌宠",
       "会走、会看人、会摇尾，能被手机 / 语音指挥，并留出扩展接口")
kpis = [
    ("0.982", "kg", "整机质量 · 2S 电池（政策限制）"),
    ("13", "路", "舵机：4×MG996R + 9×MG90S"),
    ("47.1", "mm/s", "四拍爬行（中间档 0.85Hz，达标 ≥45）"),
    ("100", "Hz", "步态控制频率 · 10 ms 节拍"),
]
for i, (v, u, lab) in enumerate(kpis):
    kpi_card(s, ML + i * (2.87 + 0.2), 1.5, 2.87, 1.2, v, u, lab)

card(s, ML, 2.95, 5.3, 3.78)
add_text(s, ML + 0.28, 3.12, 4.8, 0.32,
         [P([R("目标能力", size=12, bold=True, color=NAVY, font=FONT_T)])])
caps = [
    ("四拍爬行", "8 s 前进 369 mm，横向漂移 2.5 mm（0.7%）"),
    ("原地转向", "左 19.4°/s、右 19.7°/s，约 98% 指令（外展转向仍触限）"),
    ("OLED 表情", "7 种表情，分页刷新 12.5 fps，CPU 59.3%"),
    ("交互协议", "0xAA 帧 + CRC8；HC-05 115200；SU-03T 语音预留"),
    ("扩展接口", "3 路预留舵机，UART / ADC / I2C 排针"),
]
cy = 3.53
for t, d in caps:
    add_rect(s, ML + 0.32, cy + 0.12, 0.09, 0.09, fill=ORANGE)
    add_text(s, ML + 0.55, cy, 4.45, 0.58,
             [P([R(t, size=9.6, bold=True, color=NAVY)]),
              P([R(d, size=8.6, color=MUTED)], line=1.05)])
    cy += 0.62

add_table(s, 6.15, 2.95, 6.58, 3.78,
          [1.45, 1.72, 3.41],
          [["验收指标", "要求", "当前结果"],
           ["姿态 RMS", "roll ≤ 4° / pitch ≤ 5°", "1.31° / 0.91°"],
           ["原地转向", "±20 °/s", "左 19.4、右 19.7 °/s（约 98%）"],
           ["表情", "≥ 6 种", "7 种 @ 12.5 fps"],
           ["舵机指令", "13 路在限位内", "膝 β 142.8°–168.2°（行程 25.4°）"],
           ["实时性", "步态 100 Hz", "100 Hz · CPU 59.3%"],
           ["参数一致性", "改动零手工同步", "params_v4.json → gen_params.py → pet_params.h"]],
          fs=8.8, hfs=9.0, row_h=[0.5, 0.54, 0.54, 0.54, 0.54, 0.54, 0.58])
footer(s)
set_notes(s, "先看目标：V5.2 因 3S 电池政策限制，回到 2S 18650 轻量版：俯仰 4 路 MG996R，外展/膝/尾 9 路 MG90S，整机 0.982 kg；"
             "膝四连杆改为约 2:1（曲柄1 16→7.6 mm，连杆 24.1→28.6 mm），步态取中间档（0.85 Hz、占空比 0.82、步幅 23 mm、抬腿 11 mm）。"
             "上方四个数字是 0.982 kg、13 路舵机、47.1 mm/s 爬行速度、100 Hz 步态；速度回到 45 mm/s 以上，直行三关节全程不饱和。"
             "右边表格里姿态 RMS 1.31°/0.91°、原地转向 19.4/19.7 °/s（约 98%），但转向和后退动作时外展/膝关节仍会触到限幅，风险页会讲。")

# ============================================================ 04 系统总览
image_slide(FIG / "fig00_系统总览.png",
            "这一页是系统总览。V5.2 是 2S 政策限制版：俯仰 4 路 MG996R、外展/膝/尾 9 路 MG90S，整机 0.982 kg；膝四连杆改为 2:1，步态取候选 C 中间档（0.85Hz/0.82/23mm/11mm）。"
            "电源回到 2S 18650 → 6V/8A 舵机轨 + 5V/1A 逻辑轨 + TP5100 2S 充电；6V 轨峰值约 6.5A，8A 模块余量 1.5A；2600mAh 电池最低 6.50V，3000mAh 最低 6.92V。"
            "主控通过 I2C1 挂三颗器件：PCA9685(0x40) 出 13 路 PWM、SSD1306(0x3C) 做表情、MPU6050(0x68) 预留姿态；"
            "USART1 115200 接蓝牙 HC-05，USART2 9600 接 SU-03T 语音，DFPlayer 预留。"
            "请留意：MPU6050 与语音目前是硬件预留，正式固件未接入，Wokwi 演示版补上了 MPU6050 读取与保护逻辑。")

# ============================================================ 05 四层验证
s = new_slide(BG)
header(s, "01 · 项目总述", "四层验证：每层都回答一个问题，也说明没证明什么",
       "打样前回答四件事：电路算得对吗？固件跑得起来吗？时序/总线够用吗？整机会不会倒？")
layers = [
    ("01", "电路校核", "sim_circuit.py（解析）",
     ["分压 0.2481、ADC 误差 < ±2 mV", "PCA9685 50.03 Hz / 0.44°", "电源轨余量与 I2C 单事务"],
     "未做 SPICE 瞬态 / 纹波"),
    ("02", "固件级验证", "Renode 1.17.1",
     ["F411 加载 ELF、启动与向量表", "SysTick 1 ms、10 ms 节拍", "USART1 心跳 3 次、0 故障 PASS"],
     "I2C 外设 stub，未验证"),
    ("03", "嵌入式系统仿真", "sim/embedded（四项）",
     ["循环 56.1 → 100 Hz、CPU 59.3%", "I2C 44%、协议重试、电池压降", "欠压与 NACK 影响量化"],
     "参数表估算，需示波器标定"),
    ("04", "动力学 + 固件在环", "MuJoCo pet_v5 + HIL",
     ["10 场景不跌倒、47.1 mm/s", "转向约 98%、膝峰值 91%", "真实化 27 组、τ 敏感度"],
     "未建模电源跌落 / 足端柔顺"),
]
for i, (num, t, tool, proves, limits) in enumerate(layers):
    lx = ML + i * (2.87 + 0.2)
    card(s, lx, 1.55, 2.87, 4.28)
    add_text(s, lx + 0.22, 1.7, 0.8, 0.4,
             [P([R(num, size=20, bold=True, color=ORANGE, font=FONT_N)])])
    add_text(s, lx + 0.22, 2.14, 2.47, 0.34,
             [P([R(t, size=12.5, bold=True, color=NAVY, font=FONT_T)])])
    add_text(s, lx + 0.22, 2.5, 2.47, 0.26,
             [P([R(tool, size=8.0, color=BLUE, font=FONT_M)])])
    add_text(s, lx + 0.22, 2.88, 2.47, 0.24,
             [P([R("✓ 证明了什么", size=8.6, bold=True, color=GREEN)])])
    add_text(s, lx + 0.22, 3.16, 2.49, 1.62,
             [P([R("· " + p, size=8.3, color=INK)], line=1.08, after=4) for p in proves])
    add_text(s, lx + 0.22, 4.9, 2.47, 0.24,
             [P([R("— 没证明什么", size=8.6, bold=True, color=MUTED)])])
    add_text(s, lx + 0.22, 5.17, 2.49, 0.55,
             [P([R(limits, size=8.2, color=MUTED)], line=1.05)])

stripe(s, ML, 6.05, CW, 0.78,
       "不是“只跑了个模型”：电路给数值依据，Renode 给固件证据，系统仿真给时序余量，MuJoCo 给物理可行性。",
       size=10.5, bold=True)
footer(s)
set_notes(s, "这一页回答“怎么证明”。我们的验证分四层：第一层用解析脚本校核电路参数，比如分压、ADC、PCA9685 映射；"
             "第二层用 Renode 把 F411 固件真正跑起来，看到 USART1 心跳 PASS；第三层是嵌入式系统仿真，覆盖调度、I2C 总线、协议误码和功耗；"
             "第四层是 MuJoCo 动力学加固件在环。每一层都写清楚没证明什么——比如电源瞬态、足端柔顺留给实物标定。")

# ============================================================ 分隔 02
divider("02", "硬件连接与实现",
        "背板原理图 · 电源与采样 · 主控引脚 · 舵机驱动 · 外设接口 · 电路校核",
        "P8 – P13", 1,
        "进入第二部分，硬件连接与实现。这一部分直接对照重新设计的实线版背板原理图，按电源与采样、主控引脚、舵机驱动链、外设接口和电路校核依次展开。")

# ============================================================ 06 硬件 · 背板原理图（实线版）
SCH_FULL = ROOT / "硬件设计" / "pcb" / "deskpet_backplane_v5_wired_sch.png"
s = new_slide(WHITE)
add_pic_fit(s, SCH_FULL, 0.55, 0.08, SW - 1.1, SH - 0.16)
set_notes(s, "这是 V5.2 的背板原理图（实线版 P2）。整张图分三块：左边是外设接口 J1 OLED、J7 PCA9685、J9 MPU6050、J10 HC-05、J3 DFPlayer、J4 SWD 和 I2C 上拉 R1/R2；"
             "中间是主控 U1 STM32F411 Black Pill；右上角是电源输入与变换，回到 2S 配置：J5 接 2S 电池、J13 接 TP5100 2S 充电、J6→U6→J8 为 6V/8A 舵机轨、J11→U5→J12 为 5V/1A 逻辑轨、C1–C3 退耦和 R3/R4 电池分压，"
             "右下角 SW1 是 PB0 按键、J2 是 SU-03T 语音。信号在图上用实线直接连到 U1；连接器 BOM 标注已同步为 BAT 2S、6V IN/OUT、5V IN/OUT、TP5100；右边表格和后面几页会分别展开。")

# ============================================================ 07 硬件 · 电源与采样
s = new_slide(BG)
header(s, "02 · 硬件连接与实现 / 电源与采样",
       "电源与电池采样：2S 18650 → 6V/8A 舵机轨 + 5V/1A 逻辑轨",
       "对应原理图：J5 电池、J13 TP5100 充电、J6→U6→J8（6V）、J11→U5→J12（5V）、R3/R4 分压、C1–C3 退耦")
card(s, 0.55, 1.5, 4.95, 4.62)
add_pic_fit(s, FIG / "fig_sch_power.png", 0.72, 1.62, 4.6, 4.02)
add_text(s, 0.75, 5.68, 4.5, 0.3,
         [P([R("原理图局部：电源输入与变换（实线版 P2 / V5.2）", size=8.2, color=MUTED)])])
pk = [
    ("6.50", "V", "2S 2600mAh 最低电压（阈值 6.6 V）", RED),
    ("<±2", "mV", "电池采样误差 · 0.806 mV/LSB", BLUE),
    ("1.5", "A", "6V 轨峰值 6.5A · 8A 模块余量 1.5A", GREEN),
]
for i, (v, u, lab, ac) in enumerate(pk):
    kpi_card(s, 5.7 + i * 2.37, 1.5, 2.22, 1.05, v, u, lab, accent=ac)
card(s, 5.7, 2.7, 7.03, 3.42)
add_text(s, 5.95, 2.84, 6.5, 0.3,
         [P([R("连接与设计要点", size=11.5, bold=True, color=NAVY, font=FONT_T)])])
power_bullets = [
    "电池：J5 接 2S 18650（6.0–8.4 V，约 95 g）；J13 接 TP5100 2S 充电模块（Type-C，B+/B−）",
    "6V 舵机轨：U6 6V/8A Buck，IN+ 接 J6，OUT+ → J8 → PCA9685 V+",
    "5V 逻辑轨：U5 5V/1A Buck，IN+ 接 J11，OUT+ → J12 → STM32 / OLED / HC-05 / PCA VCC",
    "3V3：U1 板载 LDO（5V→3V3），供 MPU6050、I2C 上拉 R1/R2、SWD",
    "电池采样：R3 100k / R4 33k → PA1，分压比 0.2481；6.6 V 告警对应 1.638 V",
    "6V 轨退耦：C1 2200µF/25V + C2 0.1µF/50V（入口）+ C3 1000µF/16V（就近 PCA V+），功率地与逻辑地单点共地",
]
add_text(s, 5.95, 3.22, 6.55, 2.78,
         [P([R("· " + b, size=8.4, color=INK)], line=1.08, after=5) for b in power_bullets])
stripe(s, 0.55, 6.25, 12.23, 0.68,
       "结论：保留 TP5100 2S 充电 + 6V/8A 舵机轨；峰值 6.5A、余量 1.5A；2600mAh 最低 6.50V（短时跌破 6.6V），建议 3000mAh 低内阻（6.92V，续航约 35min）。",
       size=9.3)
footer(s)
set_notes(s, "对照 V5.2 原理图：因 3S 电池受政策限制，电源回到 2S 18650（6.0–8.4V，约 95g），J13 接 TP5100 2S 充电模块（Type-C）。"
             "6V 舵机轨由 U6 6V/8A 模块产生，经 J8 给 PCA9685 V+；5V 逻辑轨由 U5 5V/1A 模块产生；3.3V 由 Black Pill 板载 LDO 提供。"
             "电池采样 R3 100k / R4 33k 送 PA1，分压比 0.2481，6.6V 告警对应 1.638V。"
             "按 V5.2 舵机组合（俯仰 4×MG996R + 外展/膝/尾 9×MG90S）和中间档步态重跑 sim_power：6V 轨均值/峰值约 5.57/6.5A，8A 模块余量 1.5A；"
             "2600mAh/0.15Ω 电池最低 6.50V，约 7.2 秒低于 6.6V 阈值；3000mAh/0.08Ω 最低 6.92V，安全，续航约 30/35 分钟。建议正式电池选 3000mAh 低内阻动力芯 + 低压迟滞。"
             "原理图 J5/J6/J8/J11/J12/J13 的 BOM 标注已恢复为 BAT 2S、6V IN/OUT、5V IN/OUT、TP5100。")

# ============================================================ 08 硬件 · 主控与引脚分配
s = new_slide(BG)
header(s, "02 · 硬件连接与实现 / 主控",
       "主控最小系统与引脚分配：STM32F411 Black Pill",
       "25 MHz HSE → PLL → 100 MHz；SWD 调试；关键引脚按功能分配到 I2C / 三路串口 / ADC / 按键")
card(s, 0.55, 1.5, 4.95, 4.62)
add_pic_fit(s, FIG / "fig_sch_mcu.png", 0.72, 1.62, 4.6, 4.02)
add_text(s, 0.75, 5.68, 4.5, 0.3,
         [P([R("原理图局部：U1 引脚与外围连线（实线版 P2）", size=8.2, color=MUTED)])])
mcu_rows = [
    ["关键引脚", "网络 / 信号", "连接对象与说明"],
    ["PA13 / PA14", "SWDIO / SWCLK", "J4 SWD 4P（ST-Link 下载调试）"],
    ["PB6 / PB7", "SCL / SDA", "I2C1 400 kHz：J1 OLED(0x3C)、J7 PCA9685(0x40)、J9 MPU6050(0x68)；R1/R2 4.7k 上拉"],
    ["PB5", "PCA_OE", "J7-5 PCA9685 输出使能（低有效）"],
    ["PA9 / PA10", "BT_RX / BT_TX", "J10 HC-05 蓝牙（USART1 115200）"],
    ["PA2 / PA3", "VOICE_RX / VOICE_TX", "J2 SU-03T 语音（USART2 9600，预留）"],
    ["PB8 / PB9 / PA4", "DFP_RX / DFP_TX / DFP_BUSY", "J3 DFPlayer Mini（软串口，预留）"],
    ["PA1", "VBAT_ADC", "电池分压 R3 100k / R4 33k → ADC1_IN1"],
    ["PB0", "KEY", "SW1 按键到 GND（内部上拉）"],
    ["5V / 3V3 / VBAT", "电源", "J11/J12 5V 轨；板载 LDO 出 3V3；VBAT 引脚接 3V3"],
]
add_table(s, 5.7, 1.5, 7.03, 4.9, [1.5, 1.72, 3.81], mcu_rows,
          fs=8.2, hfs=8.8, row_h=[0.42, 0.46, 0.66, 0.48, 0.48, 0.48, 0.46, 0.46, 0.46, 0.58])
footer(s)
set_notes(s, "主控是 STM32F411 Black Pill，25 MHz 外部晶振经 PLL 倍频到 100 MHz。原理图上 U1 引出了 40 个引脚，我们只用了其中需要的："
             "PA13/PA14 接 J4 SWD；PB6/PB7 是 I2C1，400 kHz，挂 OLED、PCA9685、MPU6050，并由 R1/R2 上拉到 3.3V；"
             "PA9/PA10 接 HC-05 蓝牙，PA2/PA3 预留语音，PB8/PB9/PA4 预留 DFPlayer；PA1 采电池电压，PB0 接按键 SW1。"
             "注意 Black Pill 的 VBAT 引脚在原理图里接到 3V3。")

# ============================================================ 09 硬件 · 舵机驱动链
image_slide(FIG / "fig03_模块三_舵机驱动.png",
            "模块三舵机驱动链。STM32 的 PB6/PB7 组成 I2C1 400 kHz，R1/R2 4.7k 上拉到 3.3 V，接 PCA9685 模块（地址 0x40，A0–A5 全 0）。"
            "PB5 控制 OE 低有效；PCA 逻辑 VCC=5 V，舵机 V+=6 V。内部 25 MHz 振荡器 PRESCALE=121，得到 50.03 Hz、12 bit PWM。"
            "输出分四组：CH0–3 外展 MG90S、CH4–7 俯仰 MG996R、CH8–11 膝 MG90S（2:1 连杆）、CH12 尾 MG90S，CH13–15 预留；这 16 路 3P 排针在 PCA9685 模块本体上。")

# ============================================================ 10 硬件 · 外设与通信接口
s = new_slide(BG)
header(s, "02 · 硬件连接与实现 / 外设接口",
       "外设接口与通信连接：I2C 总线 + 三路串口",
       "全部通过连接器接入背板：J1 OLED、J7 PCA9685、J9 MPU6050、J10 HC-05、J2 SU-03T、J3 DFPlayer、J4 SWD、SW1")
card(s, 0.55, 1.5, 5.0, 4.62)
add_pic_fit(s, FIG / "fig_sch_periph.png", 0.72, 1.62, 4.66, 4.02)
add_text(s, 0.75, 5.68, 4.6, 0.3,
         [P([R("原理图局部：外设接口列与 I2C 主干（实线版 P2）", size=8.2, color=MUTED)])])
dev_rows = [
    ["接口", "型号 / 地址", "引脚连接（1→n）", "供电"],
    ["J1", "OLED SSD1306 · 0x3C", "1:5V  2:GND  3:SCL  4:SDA", "5V"],
    ["J7", "PCA9685 · 0x40", "1:5V 2:GND 3:SCL 4:SDA 5:OE 6:INT(NC)", "5V + 6V"],
    ["J9", "MPU6050 · 0x68", "1:3V3 2:GND 3:SCL 4:SDA；5–8: XDA/XCL/AD0/INT 未用", "3V3"],
    ["J10", "HC-05 蓝牙", "1:5V 2:GND 3:TXD→PA10 4:RXD←PA9；5–6 未用", "5V"],
    ["J2", "SU-03T 语音", "1:5V 2:GND 3:TX→PA3 4:RX←PA2", "5V"],
    ["J3", "DFPlayer Mini（预留）", "1:5V 2:GND 3:RX←PB8 4:TX→PB9 5:BUSY→PA4", "5V"],
    ["J4", "SWD 调试", "1:3V3 2:SWDIO 3:SWCLK 4:GND", "3V3"],
    ["SW1", "按键 KEY", "PB0 ↔ GND（内部上拉）", "—"],
]
add_table(s, 5.75, 1.5, 6.98, 4.8, [0.68, 1.72, 3.38, 1.2], dev_rows,
          fs=8.0, hfs=8.6, row_h=[0.42, 0.52, 0.62, 0.62, 0.62, 0.52, 0.48, 0.48, 0.5])
footer(s)
set_notes(s, "这一页对应原理图左边这一列外设接口和中间的 I2C 主干。J1 是 OLED，四针：5V、GND、SCL、SDA；J7 是 PCA9685 接口，六针，第 6 脚 INT 没用；"
             "J9 是 MPU6050 八针，只用前四针，供电 3.3V；J10 是 HC-05 六针，TXD 接 PA10、RXD 接 PA9；J2 是 SU-03T 语音；J3 是 DFPlayer，预留；"
             "J4 是 SWD；SW1 按键接 PB0 到地。需要说明的是 MPU6050 和语音、DFPlayer 目前是硬件预留，正式固件没有完全接入，Wokwi 演示版补了 MPU6050 读取。")

# ============================================================ 11 硬件 · 电路校核与仿真数据
s = new_slide(BG)
header(s, "02 · 硬件连接与实现 / 电路校核",
       "电路参数校核：采样、PWM 映射与电源余量",
       "sim_circuit.py / sim_power.py 对原理图关键参数做数值验证，在打样前给出余量结论")
card(s, 0.55, 1.5, 6.55, 4.62)
add_pic_fit(s, SIM_EMB / "fig_circuit.png", 0.7, 1.6, 6.25, 1.92)
add_text(s, 0.75, 3.52, 6.1, 0.24,
         [P([R("图 sim_circuit.py：100k/33k 分压与 PCA9685 线性映射", size=8.0, color=MUTED)])])
add_pic_fit(s, SIM_EMB / "fig_power.png", 0.7, 3.84, 6.25, 1.9)
add_text(s, 0.75, 5.74, 6.1, 0.24,
         [P([R("图 sim_power.py：四拍步态电流与峰值压降（2S 2600 / 3000 mAh 对比）", size=8.0, color=MUTED)])])
ck = [
    ("0.806", "mV/LSB", "采样分辨率 · @PA1（12 bit）", BLUE),
    ("50.03", "Hz", "PCA9685 PWM · PRESCALE=121", ORANGE),
    ("9.91", "%", "I2C 占用 · 13 路 1.98 ms", GREEN),
]
for i, (v, u, lab, ac) in enumerate(ck):
    kpi_card(s, 7.35 + i * 1.85, 1.5, 1.68, 1.05, v, u, lab, accent=ac)
card(s, 7.35, 2.7, 5.38, 3.42)
add_text(s, 7.6, 2.84, 4.9, 0.3,
         [P([R("校核结论", size=11.5, bold=True, color=NAVY, font=FONT_T)])])
check_bullets = [
    "分压：33/133 = 0.2481；6.0–8.4 V 换算误差 < ±2 mV；6.6 V 告警对应 1.638 V",
    "PWM：1 LSB = 4.88 µs ≈ 0.44°；中位 1500 µs → OFF 307；限幅 500–2500 µs",
    "I2C：13 路舵机每 20 ms 发 5 B/路，共 1.98 ms（9.9%）；OLED 分页刷新后 44%",
    "电源：6V 轨峰值 6.5 A（8 A 余量 1.5 A）；5V 轨 0.23 A（1 A 余量 0.77 A）",
    "电池：2S 2600 mAh 最低 6.50 V（约 7.2 s 低于 6.6 V）；3000 mAh 最低 6.92 V，续航约 30 / 35 min",
]
add_text(s, 7.6, 3.22, 4.95, 2.78,
         [P([R("· " + b, size=8.4, color=INK)], line=1.1, after=6) for b in check_bullets])
stripe(s, 0.55, 6.25, 12.23, 0.68,
       "结论：2S 政策限制版回到 6V/8A：6V 轨峰值 6.5 A、余量 1.5 A，采样误差 <±2 mV、PWM 无重叠；2600 mAh 最低 6.50 V 偏紧，正式建议 3000 mAh 低内阻（6.92 V）。",
       size=9.3)
footer(s)
set_notes(s, "这一页把原理图参数和仿真脚本对上。分压比 33/133 等于 0.2481，ADC 12 位分辨率约 0.806 mV/LSB，6.0–8.4V 换算误差小于 2mV，6.6V 告警对应引脚 1.638V。"
             "PCA9685 内部 25MHz、PRESCALE=121，得到 50.03Hz、每 LSB 约 0.44 度，中位 1500us 对应 OFF=307；13 路舵机每 20ms 发 5 字节，共 1.98ms，占 I2C 约 9.9%。"
             "回到 2S 并补上外展电流后重跑 sim_power / sim_circuit：V5.2 舵机组合与中间档步态下，6V 轨均值/峰值约 5.57/6.5A，8A 模块余量 1.5A；5V 轨 0.23A，1A 模块余量 0.77A；"
             "2S 2600mAh/0.15Ω 电池最低 6.50V、约 7.2 秒低于 6.6V 阈值，2S 3000mAh/0.08Ω 最低 6.92V 安全，续航约 30/35 分钟。"
             "所以结论是：采样、PWM、6V 轨余量都还可以，但 2600mAh 电池偏紧，正式版建议 3000mAh 低内阻动力芯 + 欠压迟滞。")

# ============================================================ 分隔 03
divider("03", "软件设计",
        "分层架构与参数链 · 运动控制 · 表情与通信 · 实时调度与验证",
        "P15 – P18", 2,
        "进入第三部分，软件设计。结合关键代码讲分层架构与参数链、运动控制、表情与通信，以及实时调度与固件级验证。")

# ============================================================ 12 软件 · 软件架构与参数链
s = new_slide(BG)
header(s, "03 · 软件设计", "软件架构：分层解耦 + 单一参数源",
       "应用层纯 C，可在 STM32 上运行，也能在 PC / Renode / Wokwi 复用")
add_text(s, 0.55, 1.48, 6.2, 0.3,
         [P([R("分层结构（自上而下）", size=10.5, bold=True, color=NAVY, font=FONT_T)])])
layers = [
    ("app 应用层 · 纯 C（与硬件无关）",
     "gait.c（逆解/步态）· robot.c（指令与限幅）· behavior.c（状态机）· face.c（表情）· protocol.c（帧/CRC）", ORANGE),
    ("hal 硬件抽象层（接口契约）",
     "hal_servo / hal_i2c / hal_adc / hal_uart / hal_tick —— 上层只依赖接口", BLUE),
    ("port 移植层（双向实现）",
     "stm32_port.c（STM32 HAL）· pc_port.c（PC 仿真）· sim/wokwi sketch 桩", "0F766E"),
    ("platform 目标平台",
     "STM32F411 + PCA9685（实机）· Renode（F411）· PC（对照）· Wokwi（在线演示）", PURPLE),
]
ly = 1.82
for t, d, ac in layers:
    card(s, 0.55, ly, 6.2, 0.9)
    add_rect(s, 0.55, ly + 0.12, 0.08, 0.66, fill=ac)
    add_text(s, 0.82, ly + 0.1, 5.75, 0.3,
             [P([R(t, size=10.2, bold=True, color=NAVY)])])
    add_text(s, 0.82, ly + 0.43, 5.75, 0.42,
             [P([R(d, size=8.1, color=MUTED)], line=1.05)])
    ly += 1.02

card(s, 7.05, 1.82, 5.68, 1.95)
add_text(s, 7.3, 1.96, 5.1, 0.3,
         [P([R("参数单一来源", size=11, bold=True, color=NAVY, font=FONT_T)])])
add_text(s, 7.3, 2.32, 5.15, 0.3,
         [P([R("params_v4.json → gen_params.py → pet_params.h → 固件", size=9.3, bold=True, color=BLUE, font=FONT_M)])])
add_text(s, 7.3, 2.68, 5.15, 1.0,
         [P([R("· 腿链尺寸、舵机限幅、PCA 通道映射、步态参数只在 JSON 改一次", size=8.5, color=INK)], line=1.08, after=4),
          P([R("· PC 版与固件共用同一份 app 代码；251 点对照最大偏差 0.03°", size=8.5, color=INK)], line=1.08)])

card(s, 7.05, 3.98, 5.68, 2.05)
add_text(s, 7.3, 4.12, 5.1, 0.3,
         [P([R("机器人状态机", size=11, bold=True, color=NAVY, font=FONT_T)])])
add_text(s, 7.3, 4.5, 5.2, 0.62,
         [P([R("STANDBY → STAND → WALK / BACK", size=9.6, bold=True, color=BLUE, font=FONT_M)]),
          P([R("→ TURN_L / TURN_R → SIT / SLEEP → FAULT", size=9.4, bold=True, color=BLUE, font=FONT_M)], before=2)])
add_text(s, 7.3, 5.22, 5.15, 0.7,
         [P([R("· 事件：OLED 表情 / 蓝牙 0xAA 指令 / 欠压保护（Wokwi 原型）", size=8.4, color=INK)], line=1.08, after=3),
          P([R("· 所有关节输出经限幅与非对称斜率，避免电流冲击", size=8.4, color=INK)], line=1.08)])

stripe(s, 0.55, 6.22, 12.23, 0.7,
       "工程收益：改参数只改 params_v4.json；PC 回归 251 点最大偏差 0.03°，Keil 工程 0 Error / 0 Warning，可直接烧录。",
       size=9.6, bold=True)
footer(s)
set_notes(s, "软件采用分层结构：最上面 app 是纯 C，包括 gait、robot、behavior、face、protocol，不依赖硬件；中间 hal 定义接口契约；"
             "port 层有 stm32_port.c 和 pc_port.c 两套实现；下面平台可以是实际 STM32F411、Renode、PC 或 Wokwi。"
             "参数只有一个来源 params_v4.json，经脚本生成 pet_params.h，改参数不用手工同步两处。右边是状态机，从待机、站立、行走、转向到坐下、睡眠和故障状态。")

# ============================================================ 13 软件 · 运动控制
code_slide(
    "03 · 软件设计 / 运动控制",
    "运动控制：3-DOF 逆运动学与四拍步态",
    "足端轨迹 → 外展 / 俯仰 / 膝角 → 限幅 / 斜率 → 13 路 PWM",
    "gait.c · gait_cmd3()",
    ["void gait_cmd3(int leg, float x, float y, float z,",
     "               float *roll_rad, float *pitch_rad, float *knee_rad)",
     "{",
     "    const float a = (float)leg_side(leg) * PITCH_DY_MM;",
     "    const float dy = a + y;",
     "    float r = sqrtf(dy * dy + z * z);",
     "    float z2, roll;",
     "    if (r <= fabsf(a) + 1e-6f) {",
     "        z2 = -r;  roll = 0.0f;",
     "    } else {",
     "        z2 = -sqrtf(fmaxf(r * r - a * a, 0.0f));",
     "        roll = atan2f(z, dy) - atan2f(z2, a);",
     "    }",
     "    *roll_rad = clampf(roll, ROLL_CMD_MIN, ROLL_CMD_MAX);",
     "    gait_cmd(leg, x, z2, pitch_rad, knee_rad);",
     "}"],
    ["步态（候选 C 中间档）：0.85 Hz · 占空比 0.82 · 步幅 23 mm · 抬腿 11 mm · 站高 100 mm",
     "相位 FL 0.00 / RR 0.25 / FR 0.50 / RL 0.75 · 膝后凸 · 外展限幅 ±25° · 膝 2:1 连杆"],
    [("47.1", "mm/s", "四拍爬行 · 8 s 369 mm · 漂移 0.7%", GREEN),
     ("1.31°", "/ 0.91°", "roll / pitch RMS · 全场景不跌倒", BLUE),
     ("0.03", "°", "固件在环 vs PC 版最大偏差 · HIL PASS", PURPLE)],
    SIM_PET / "fig53_关节力矩.png",
    "图 sim/pet/fig53_关节力矩.png：峰值力矩 / 等效上限（100% = 吃满；V5.2 2S + 膝 2:1 连杆）",
    "10 场景不跌倒，转向 19.4/19.7 °/s（98%）；直行膝峰值 0.352 N·m=91%、俯仰 93%，三关节 0% 饱和；后退/转向时外展与膝仍会触限。",
    "运动控制的核心是外展逆解 gait_cmd3：外展轴和俯仰轴不重合，先用外展臂偏移 a 把 y、z 转成 r，再求 roll 和等效 z2，"
    "最后调用平面 2-DOF 逆解得到俯仰与膝角。V5.2 步态取候选 C 中间档：0.85 Hz、占空比 0.82、步幅 23 mm、抬腿 11 mm、相位错开 0.25。"
    "回到 2S + 俯仰 MG996R / 外展与膝 MG90S 后整机 0.982 kg，MuJoCo 里 10 个场景全部不跌倒，爬行 47.1 mm/s、roll/pitch RMS 1.31°/0.91°，原地转向 19.4/19.7 °/s（约 98%）。"
    "膝四连杆改为 2:1（曲柄1 16→7.6 mm、连杆 24.1→28.6 mm），把 MG90S 膝的有效堵转从 0.216 提高到 0.388 N·m；直行膝峰值 0.352 N·m=91%、俯仰峰值 0.855 N·m=93%，直行全程 0% 饱和，速度回到 45 mm/s 以上。"
    "但后退动作膝力矩会触限，转向/弧线时外展与膝仍会触限；真实化 27 组全部不跌倒、平均 39.2 mm/s（τ 0→150 ms 为 39.6→34.4 mm/s）。")

# ============================================================ 14 软件 · 表情与通信
code_slide(
    "03 · 软件设计 / 交互与通信",
    "表情与遥控：OLED 分页刷新 + 0xAA/CRC8 协议",
    "SSD1306 8 页帧缓存；USART1 115200 接 HC-05；协议帧 0xAA | LEN | CMD | PAYLOAD | CRC8",
    "face.c · 分页刷新（flush_page / face_flush_step）",
    ["static void flush_page(int page)", "{",
     "    uint8_t cmd[4] = { 0x00, 0xB0 | page, 0x00, 0x10 };",
     "    hal_i2c_write(OLED_ADDR, cmd, 4);   /* 页/列地址 */",
     "    uint8_t buf[W + 1];", "    buf[0] = 0x40;",
     "    for (int i = 0; i < W; i++) buf[1 + i] = fb[page][i];",
     "    hal_i2c_write(OLED_ADDR, buf, W + 1); /* 129 B */", "}",
     "void face_flush_step(void)  /* 每 10 ms 刷 1 页 */",
     "{  if (!g_dirty) return;  flush_page(g_page);", "}"],
    ["帧：0xAA ｜ LEN ｜ CMD ｜ PAYLOAD ｜ CRC8（poly 0x07，init 0x00）",
     "示例 AA 03 02 01 2D → CMD_EXPR(0x02) + HAPPY(0x01) · CRC8 = 0x2D"],
    [("3.03", "ms/页", "分页刷新（整帧 23.98 ms）", BLUE),
     ("44.0", "%", "I2C 占用（整帧 20 fps 为 61.6%）", GREEN),
     ("97.8", "%", "BER 1e-2 重试 3 次成功率", ORANGE)],
    SIM_EMB / "fig_bus.png",
    "图 sim_bus.py：不同刷新策略的 I2C 总线占用（含 PCA + MPU 基础负载 13.68%）",
    "分页刷新把 I2C 占用从 61.6% 降到 44.0%、CPU 59.3%；CRC8 检出全部单比特错误，重试 3 次把 BER 1e-2 成功率从 61.8% 提到 97.8%。",
    "表情和通信共用一条 I2C。整帧刷 OLED 是 1064 B、23.98 ms，20 fps 时占到 61.6% 总线；改成分页后每 10 ms 只发 133 B、3.03 ms，"
    "总占用 44%、CPU 59.3%。协议层用 0xAA 帧加 CRC8，示例帧 AA 03 02 01 2D 表示切到 HAPPY。故障注入显示 BER 1e-2 时无重试成功率 61.8%，"
    "重试 3 次到 97.8%；I2C NACK 1% 时一个周期内至少一路舵机失败的概率 12.2%，重试 3 次降到 1.3e-5%。固件目前还没有重试，这是明确的改进项。")

# ============================================================ 15 软件 · 实时调度与固件验证
code_slide(
    "03 · 软件设计 / 实时调度",
    "主循环调度与固件级验证：10 ms 节拍 + Renode",
    "SysTick 1 ms；步态 100 Hz；OLED 每 10 ms 刷 1 页；Renode 验证 F411 启动与 USART1 心跳",
    "main.c · 主循环（10 ms 截止期）",
    ["/* 10 ms 截止期：步态 100 Hz；OLED 每次只刷 1 页 */",
     "if ((int32_t)(HAL_GetTick() - next) >= 0) {",
     "    next += 10;",
     "    behavior_tick(&b, 0.01f);",
     "    robot_step(&r, 0.01f);",
     "    robot_apply(&r);",
     "    face_flush_step();   /* 避开 24 ms 整帧阻塞 */",
     "} else {",
     "    __WFI();",
     "}"],
    ["时钟：25 MHz ÷ 25 × 400 ÷ 4 = 100 MHz",
     "Renode 1.17.1：加载 ELF → 启动 → USART1 心跳 3 次 PASS（exit 0）"],
    [("100", "Hz", "分页后步态（原 56.1 Hz）", GREEN),
     ("59.3", "%", "CPU 利用率（分页后）", BLUE),
     ("PASS", "", "Renode 心跳 3 次 · 0 故障", PURPLE)],
    SIM_EMB / "fig_sched.png",
    "图 sim_sched.py：原超循环周期抖动 17.81 ms → 分页 10 ms 截止期",
    "原 HAL_Delay(10) + 整帧 OLED 把步态拖到 56.1 Hz；改为 10 ms 分页刷新后回到 100 Hz，表情 12.5 fps、CPU 59.3%。",
    "主控这块的坑不在时钟，而在调度。最初主循环用 HAL_Delay(10) 加整帧刷 OLED，仿真发现平均周期 17.81 ms、最大 37.16 ms，等效步态只有 56.1 Hz。"
    "把 OLED 改成分页刷新、每 10 ms 只刷一页后，步态回到 100 Hz、表情 12.5 fps、CPU 59.3%。Renode 把 F411 的 ELF 跑起来，"
    "USART1 每秒一个心跳、共 3 次、无故障，证明启动、SysTick 和节拍是通的；I2C 外设是 stub，留给实物标定。")

# ============================================================ 分隔 04
divider("04", "总结",
        "结论与风险 · Wokwi 现场演示 · Q&A 备份",
        "P20 – P22", 3,
        "进入第四部分，总结。给出方案结论与风险应对、下一步计划，并做 Wokwi 现场演示和答辩备份。")

# ============================================================ 16 总结 · 结论与风险
s = new_slide(BG)
header(s, "04 · 总结", "结论：方案成立，风险明确",
       "仿真给出可交付的运动能力，也提前暴露了实物阶段的四类风险")
concl = [
    ("01", "方案成立（2S 轻量版）", "2S 0.982 kg，4×MG996R 俯仰 + 9×MG90S，10 场景不跌倒；爬行 47.1 mm/s（中间档，达标 ≥45），转向 19.4/19.7 °/s。"),
    ("02", "固件可靠", "PC 对照 251 点最大偏差 0.03°，HIL PASS，Keil 工程 0 error / 0 warning；膝 2:1 映射待标定后同步参数表。"),
    ("03", "电路与电源小余量", "采样误差 < ±2 mV；PCA9685 50.03 Hz / 0.44°；I2C 9.9%；6 V 轨峰值 6.5 A、余量 1.5 A；3000 mAh 最低 6.92 V。"),
    ("04", "风险提前暴露", "2600 mAh 最低 6.50 V 偏紧、后退/转向时膝与外展仍触限、膝连杆销孔强度、固件膝映射、I2C 缺重试。"),
]
cy = 1.52
for num, t, d in concl:
    card(s, ML, cy, 6.15, 1.02)
    add_text(s, ML + 0.2, cy + 0.24, 0.6, 0.4,
             [P([R(num, size=17, bold=True, color=ORANGE, font=FONT_N)])])
    add_text(s, ML + 0.82, cy + 0.12, 5.1, 0.3,
             [P([R(t, size=11, bold=True, color=NAVY, font=FONT_T)])])
    add_text(s, ML + 0.82, cy + 0.44, 5.1, 0.52,
             [P([R(d, size=8.8, color=MUTED)], line=1.08)])
    cy += 1.15

add_table(s, 6.95, 1.52, 5.78, 4.47,
          [1.5, 1.5, 2.78],
          [["风险", "量化依据", "应对"],
           ["2S 电源余量偏小", "6V 6.5A/8A 余量 1.5A；2600mAh 最低 6.50V", "正式选 3000mAh 低内阻（6.92V）；保留 TP5100 2S 充电；欠压迟滞"],
           ["膝 2:1 连杆制造/映射", "曲柄1 16→7.6；连杆 24.1→28.6；行程 64°", "CAD 干涉 0 已通过；销孔/舵盘强度与固件膝映射待标定"],
           ["后退/转向时触限", "后退膝 100%；转向外展/膝 100%", "后退降步幅；转向限速或外展臂 28→20mm；转弯档降步态"],
           ["通信无重试", "NACK 1% → 12.2% 周期受影响", "PCA / OLED 重试 2–3 次 + 错误计数；协议重传"]],
          fs=8.2, hfs=9.2, row_h=[0.47, 0.95, 0.95, 0.95, 0.95])

stripe(s, ML, 6.22, CW, 0.68,
       "下一步：膝 2:1 连杆/曲柄1 打样与销孔强度验证 → 2S 3000mAh 电源实测 → 转向限速/外展臂优化 → 固件膝映射与 I2C 重试移植",
       fill=NAVY, accent=ORANGE, size=9.5, color=WHITE, bold=True)
footer(s)
set_notes(s, "总结四条：第一，2S 政策限制版在仿真里成立：整机 0.982kg，2S 供电，俯仰 MG996R + 外展/膝/尾 MG90S，10 场景不跌倒；"
             "膝四连杆改 2:1 + 候选 C 中间档（0.85Hz/0.82/23mm/11mm）后，爬行 47.1mm/s 达到 45 以上，直行膝峰值 0.352N·m=91%、俯仰 93%，三关节 0% 饱和（原膝 97.9% 饱和）。"
             "第二，固件质量与模型一致，但膝 2:1 的舵机映射需要标定后同步参数表。第三，电源回到 2S + 6V/8A，6V 轨峰值 6.5A 余量 1.5A，2600mAh 最低 6.50V 偏紧，建议正式用 3000mAh 低内阻（6.92V，约 35min）。"
             "第四，风险上后退动作膝会触限、转向时外展和膝仍触限，需要后退降步幅、转向限速或外展臂优化；下一步先做膝连杆打样/销孔强度验证、2S 3000mAh 电源实测，最后标定固件膝映射并补 I2C 重试。")

# ============================================================ 17 总结 · 现场演示与 Q&A
s = new_slide(BG)
header(s, "04 · 总结 / 演示与答辩", "现场演示：Wokwi 实时仿真 + 答辩口径",
       "Wokwi 验证交互与算法；MuJoCo 验证动力学与力矩")
add_rect(s, ML, 1.52, 6.1, 4.2, fill=CODE_BG, radius=0.05)
for i, col in enumerate((ORANGE, "F6C177", "93C5FD")):
    add_oval(s, ML + 0.2 + i * 0.2, 1.68, 0.09, fill=col)
add_text(s, ML + 0.86, 1.61, 4.9, 0.24,
         [P([R("Serial Monitor · 115200 · sim/wokwi", size=8.4, color=CODE_DIM, font=FONT_M)])])
demo = [
    ("> help", "命令列表"),
    ("> walk", "四拍摆动 + 尾摆 + HAPPY"),
    ("> expr 4", "OLED → SLEEPY"),
    ("> hex AA 03 02 01 2D", "0xAA 帧解析 → HAPPY"),
    ("> hex AA 03 02 01 00", "CRC8 error，表情不变"),
    ("> simv 6400", "模拟 6.4 V → 蹲伏 + SLEEPY"),
    ("> status", "AA 06 10 state expr vbat blend CRC"),
]
dy = 2.02
for cmd, desc in demo:
    add_text(s, ML + 0.25, dy, 5.65, 0.36,
             [P([R(f"{cmd:<22}", size=9.0, color=ORANGE, bold=True, font=FONT_M),
                 R(desc, size=9.0, color=CODE_TXT, font=FONT_B)])])
    dy += 0.5
add_text(s, ML, 5.8, 6.1, 0.34,
         [P([R("工程：sim/wokwi/ · Blue Pill + SSD1306 + MPU6050 + 5 路舵机；改 accelX=0.7 触发 >45° 跌倒保护",
               size=8.0, color=MUTED)], line=1.05)])

card(s, 6.95, 1.52, 5.78, 4.42)
add_text(s, 7.2, 1.68, 5.2, 0.32,
         [P([R("Q&A 备份", size=12, bold=True, color=NAVY, font=FONT_T)])])
qa = [
    ("为什么不用 Proteus 做整机仿真？",
     "器件库无 F411 / PCA9685 / MPU6050 / SSD1306，也无物理动力学 → 四层验证替代。"),
    ("关节力矩吃满怎么办？",
     "膝 2:1 四连杆 + 中间档步态（0.85Hz/0.82/23/11）：爬行 47.1mm/s，直行膝峰值 0.352N·m=91%、俯仰 93%、0% 饱和；后退/转向外展与膝仍触限，需限速/降步幅。"),
    ("续航多久？",
     "2S 保守峰值口径：2600 mAh ≈ 30 min，3000 mAh ≈ 35 min；2600 最低 6.50 V 偏紧，建议 3000 mAh 低内阻。"),
    ("OLED 为什么只有 12.5 fps？",
     "整帧 20 fps 占 61.6% 总线；分页后 44%，要 20 fps 用 2 页/10 ms 或 I2C DMA。"),
]
qy = 2.15
for q, a in qa:
    add_text(s, 7.2, qy, 5.25, 0.28,
             [P([R("Q  " + q, size=9.4, bold=True, color=NAVY)])])
    add_text(s, 7.2, qy + 0.3, 5.25, 0.55,
             [P([R("A  " + a, size=8.6, color=MUTED)], line=1.1)])
    qy += 0.93
stripe(s, ML, 6.18, CW, 0.66,
       "仓库 github.com/wyaaog/deskpet-quadruped ｜ 报告 docs/大作业报告.md ｜ 展示材料 docs/展示材料.md ｜ Wokwi 工程 sim/wokwi/",
       fill="EAF2FB", accent=ORANGE, size=9.2, color=NAVY)
footer(s)
set_notes(s, "现场演示用 Wokwi：串口输入 walk 看四拍摆动和尾摆，expr 切表情，hex 注入 0xAA 帧验证协议和 CRC 报错，simv 模拟欠压保护。"
             "Wokwi 没有 PCA9685 和 HC-05 模型，所以用 5 路舵机和串口替代，动力学仍由 MuJoCo 证明。"
             "右边是四个高频问题的口径，仓库和文档链接在最下面。")

# ============================================================ 18 封底
s = new_slide(NAVY)
add_rect(s, 0, 0, SW, 0.09, fill=ORANGE)
add_rect(s, ML + 0.02, 2.25, 0.08, 1.95, fill=ORANGE)
add_text(s, ML + 0.3, 2.2, 8.0, 0.95,
         [P([R("谢谢 · 请老师和同学指正", size=44, bold=True, color=WHITE, font=FONT_T, spc=2.5)])])
add_text(s, ML + 0.3, 3.35, 8.0, 0.45,
         [P([R("DeskPet V5.2 · 桌宠四足机器人", size=18, color=ICE, font=FONT_T, spc=1.0)])])
add_text(s, ML + 0.3, 4.05, 8.5, 0.34,
         [P([R("STM32F411 · PCA9685 · MuJoCo · Renode · Wokwi", size=10.5, color="A9BBD0", font=FONT_M)])])
add_text(s, ML + 0.3, 5.85, 8.0, 0.3,
         [P([R("github.com/wyaaog/deskpet-quadruped", size=10.5, color=ICE, font=FONT_M)])])
add_text(s, ML + 0.3, 6.2, 8.0, 0.3,
         [P([R("wyaaog · 2026.12", size=10, color="7F93AA")])])
set_notes(s, "以上就是 DeskPet V5.2 的全部内容：一个可交付的运动方案、一套可烧录的固件、一版重新设计的背板原理图，"
             "以及四层可复现的仿真证据。代码、报告、原理图和 Wokwi 工程都在 GitHub 仓库里，欢迎老师同学提问。")

prs.save(OUT)
print("saved:", OUT, "slides:", len(prs.slides))
