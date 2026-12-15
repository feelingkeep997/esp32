# -*- coding: utf-8 -*-
"""在《企业项目实践》模板上生成综合实验报告

用法:
    python build.py <模板.docx> <输出.docx>
"""
import os
import sys
from copy import deepcopy

from docx import Document
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_LINE_SPACING, WD_TAB_ALIGNMENT, WD_TAB_LEADER
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor

import content

CN = "宋体"
HEI = "黑体"
EN = "Times New Roman"
MONO = "Consolas"


# ------------------------------------------------------------------ 格式工具
def set_font(run, cn=CN, en=EN, size=12, bold=False, color=None):
    run.font.size = Pt(size)
    run.bold = bold
    run.font.name = en
    rPr = run._element.get_or_add_rPr()
    rf = rPr.find(qn("w:rFonts"))
    if rf is None:
        rf = OxmlElement("w:rFonts")
        rPr.insert(0, rf)
    rf.set(qn("w:eastAsia"), cn)
    rf.set(qn("w:ascii"), en)
    rf.set(qn("w:hAnsi"), en)
    if color:
        run.font.color.rgb = RGBColor(*color)


def fmt_para(p, align=WD_ALIGN_PARAGRAPH.JUSTIFY, indent=Pt(24), before=0, after=0, spacing=1.25):
    pf = p.paragraph_format
    p.alignment = align
    if indent is not None:
        pf.first_line_indent = indent
    pf.space_before = Pt(before)
    pf.space_after = Pt(after)
    pf.line_spacing = spacing


def shade(paragraph_or_cell, fill="F5F5F5"):
    el = paragraph_or_cell._p if hasattr(paragraph_or_cell, "_p") else paragraph_or_cell._tc
    pr = el.get_or_add_pPr() if hasattr(el, "get_or_add_pPr") else el.get_or_add_tcPr()
    sh = OxmlElement("w:shd")
    sh.set(qn("w:val"), "clear")
    sh.set(qn("w:color"), "auto")
    sh.set(qn("w:fill"), fill)
    pr.append(sh)


class Builder:
    def __init__(self, template, out):
        self.doc = Document(template)
        self.out = out
        self.fig_no = 0
        self.tab_no = 0
        self.eq_no = 0
        self.assets = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "report_assets")
        self._grab_prototypes()
        self._clean_body()
        self._fill_cover()
        self._build_toc()

    # ---------------------------------------------------------- 标题样板
    def _grab_prototypes(self):
        self.proto = {}
        for p in self.doc.paragraphs:
            name = p.style.name
            if name in ("Heading 1", "Heading 2", "Heading 3") and name not in self.proto:
                self.proto[name] = deepcopy(p._p)
        self.proto_h1_id = self.proto["Heading 1"].find(qn("w:pPr")).find(qn("w:pStyle")).get(qn("w:val"))

    def heading(self, level, text):
        src = deepcopy(self.proto[f"Heading {level}"])
        for child in list(src):
            if child.tag != qn("w:pPr"):
                src.remove(child)
        self.doc.element.body.insert(len(self.doc.element.body) - 1, src)
        from docx.text.paragraph import Paragraph
        p = Paragraph(src, self.doc)
        if text.startswith("参考文献") or text.startswith("附录"):
            ppr = src.find(qn("w:pPr"))
            if ppr is not None:
                npr = ppr.find(qn("w:numPr"))
                if npr is not None:
                    ppr.remove(npr)
        run = p.add_run(text)
        size = {1: 22, 2: 14, 3: 12}[level]
        set_font(run, cn=HEI, en=EN, size=size, bold=True)
        return p

    # ---------------------------------------------------------- 清理模板正文
    def _clean_body(self):
        body = self.doc.element.body
        start = None
        for p in self.doc.paragraphs:
            if p.text.strip() == "课程设计目的" and p.style.name == "Heading 1":
                start = p._p
                break
        assert start is not None, "未找到正文起点"
        el = start
        while el is not None:
            nxt = el.getnext()
            if el.tag == qn("w:sectPr"):
                break
            body.remove(el)
            el = nxt

        # 只保留封面与正文之间的第一个分节段落，删除其余中间分节
        kept = False
        for child in list(body.iterchildren()):
            if child.tag != qn("w:p"):
                continue
            ppr = child.find(qn("w:pPr"))
            if ppr is not None and ppr.find(qn("w:sectPr")) is not None:
                if not kept:
                    kept = True
                else:
                    body.remove(child)

        # 正文节页眉改为"工学院综合实验报告"（保留原页眉边框）
        hdr = self.doc.sections[-1].header
        for para in hdr.paragraphs:
            if para.text.strip():
                for r in para.runs[1:]:
                    r.text = ""
                if para.runs:
                    para.runs[0].text = "工学院综合实验报告"

    # ---------------------------------------------------------- 封面
    def _fill_cover(self):
        for p in self.doc.paragraphs:
            t = p.text.strip()
            if t.startswith("项目名称"):
                for r in p.runs[1:]:
                    r.text = ""
                base = None
                for q in self.doc.paragraphs:
                    if q.text.strip().startswith("课程名称") and q.runs:
                        base = q.runs[0].font.size
                        break
                p.runs[0].text = "    项目名称："
                p.runs[-1].text = "基于 ESP32 的微型四轴飞行器飞控系统"
                for r in p.runs:
                    set_font(r, cn=CN, en=EN, size=min(base.pt if base else 14, 14))
                break
        for p in self.doc.paragraphs:
            if p.text.strip() == "年  月  日":
                for r in p.runs[1:]:
                    r.text = ""
                p.runs[0].text = "2026 年 11 月 2 日"
                break
        # 分工表
        tb = self.doc.tables[0]
        vals = ["2320118027", "陈闻辉", "计算机科学与技术", "飞控软件、硬件搭建、联调测试", ""]
        for i, v in enumerate(vals):
            cell = tb.cell(1, i)
            cell.text = ""
            run = cell.paragraphs[0].add_run(v)
            set_font(run, cn=CN, en=EN, size=10.5)
            cell.paragraphs[0].alignment = WD_ALIGN_PARAGRAPH.CENTER

    # ---------------------------------------------------------- 目录
    def _build_toc(self):
        body = self.doc.element.body
        anchor = None
        for p in self.doc.paragraphs:
            if p.text.strip().replace(" ", "") == "目录":
                anchor = p._p
                break
        assert anchor is not None

        # 删除 anchor 之后残留的旧目录条目（toc 样式段落）
        from docx.text.paragraph import Paragraph
        el = anchor.getnext()
        while el is not None and el.tag == qn("w:p"):
            pp = Paragraph(el, self.doc)
            if pp.style.name.startswith("toc"):
                nxt = el.getnext()
                body.remove(el)
                el = nxt
            elif not pp.text.strip():
                el = el.getnext()
            else:
                break

        entries = content.TOC_ENTRIES
        sec = self.doc.sections[-1]
        usable = sec.page_width - sec.left_margin - sec.right_margin

        def mk_field_run(kind, instr=None, dirty=False):
            r = OxmlElement("w:r")
            fc = OxmlElement("w:fldChar")
            fc.set(qn("w:fldCharType"), kind)
            if dirty:
                fc.set(qn("w:dirty"), "true")
            r.append(fc)
            if instr is not None:
                it = OxmlElement("w:instrText")
                it.set(qn("xml:space"), "preserve")
                it.text = instr
                r.append(it)
            return r

        first = True
        prev_p = None
        for i, (lvl, text, _page) in enumerate(entries):
            p = self.doc.add_paragraph()
            try:
                p.style = self.doc.styles[f"toc {lvl}"]
            except KeyError:
                pass
            pf = p.paragraph_format
            p.alignment = WD_ALIGN_PARAGRAPH.LEFT
            pf.first_line_indent = Pt(0)
            pf.space_before = Pt(2)
            pf.space_after = Pt(2)
            pf.line_spacing = 1.2
            pf.tab_stops.add_tab_stop(int(usable), WD_TAB_ALIGNMENT.RIGHT, WD_TAB_LEADER.DOTS)
            if first:
                p._p.append(mk_field_run("begin", dirty=True))
                r_instr = OxmlElement("w:r")
                it = OxmlElement("w:instrText")
                it.set(qn("xml:space"), "preserve")
                it.text = ' TOC \\o "1-3" \\h \\z \\u '
                r_instr.append(it)
                p._p.append(r_instr)
                p._p.append(mk_field_run("separate"))
                first = False
            run = p.add_run(text + "\t")
            set_font(run, cn=CN, en=EN, size=10.5)
            prev_p = p
        # 域结束标记挂在最后一段
        prev_p._p.append(mk_field_run("end"))

        print("目录域已写入（Word 中全选后按 F9 更新页码）")

    # ---------------------------------------------------------- 内容块
    def para(self, text, indent=Pt(24), size=12, align=WD_ALIGN_PARAGRAPH.JUSTIFY, bold=False):
        p = self.doc.add_paragraph()
        fmt_para(p, align=align, indent=indent)
        run = p.add_run(text)
        set_font(run, cn=CN, en=EN, size=size, bold=bold)
        return p

    def bullet(self, text):
        p = self.doc.add_paragraph()
        fmt_para(p, indent=None)
        p.paragraph_format.left_indent = Pt(24)
        p.paragraph_format.first_line_indent = Pt(-12)
        run = p.add_run(text)
        set_font(run, cn=CN, en=EN, size=12)
        return p

    def figure(self, filename, caption, width_cm=14.0):
        path = os.path.normpath(os.path.join(self.assets, filename))
        p = self.doc.add_paragraph()
        fmt_para(p, align=WD_ALIGN_PARAGRAPH.CENTER, indent=None, before=6, after=3)
        p.paragraph_format.keep_with_next = True
        run = p.add_run()
        run.add_picture(path, width=Cm(width_cm))
        self.fig_no += 1
        cap = self.doc.add_paragraph()
        fmt_para(cap, align=WD_ALIGN_PARAGRAPH.CENTER, indent=None, before=0, after=6, spacing=1.25)
        r = cap.add_run(f"图{self.fig_no} {caption}")
        set_font(r, cn=HEI, en=EN, size=10.5)
        return p

    def figure_placeholder(self, caption, note):
        p = self.doc.add_paragraph()
        fmt_para(p, align=WD_ALIGN_PARAGRAPH.CENTER, indent=None, before=6, after=6, spacing=1.0)
        r = p.add_run(f"【{note}】")
        set_font(r, cn=HEI, en=EN, size=10.5, color=(0x99, 0x99, 0x99))
        self.fig_no += 1
        cap = self.doc.add_paragraph()
        fmt_para(cap, align=WD_ALIGN_PARAGRAPH.CENTER, indent=None, before=0, after=6)
        c = cap.add_run(f"图{self.fig_no} {caption}")
        set_font(c, cn=HEI, en=EN, size=10.5)

    def table(self, caption, headers, rows, widths=None):
        self.tab_no += 1
        cap = self.doc.add_paragraph()
        fmt_para(cap, align=WD_ALIGN_PARAGRAPH.CENTER, indent=None, before=6, after=3, spacing=1.25)
        cap.paragraph_format.keep_with_next = True
        r = cap.add_run(f"表{self.tab_no} {caption}")
        set_font(r, cn=HEI, en=EN, size=10.5)

        tb = self.doc.add_table(rows=len(rows) + 1, cols=len(headers))
        tb.style = "Table Grid"
        # 表头跨页重复 + 单行不跨页断开
        trPr = tb.rows[0]._tr.get_or_add_trPr()
        th = OxmlElement("w:tblHeader")
        th.set(qn("w:val"), "true")
        trPr.append(th)
        for row in tb.rows:
            rp = row._tr.get_or_add_trPr()
            ck = OxmlElement("w:cantSplit")
            rp.append(ck)
        # 短表整体保持在同一页，避免表头孤零零留在页底
        if len(tb.rows) <= 7:
            for row in tb.rows[:-1]:
                for cell in row.cells:
                    for para in cell.paragraphs:
                        para.paragraph_format.keep_with_next = True
        tb.alignment = WD_TABLE_ALIGNMENT.CENTER
        tb.autofit = True
        for i, h in enumerate(headers):
            self._cell(tb.cell(0, i), h, bold=True)
        for ri, row in enumerate(rows, start=1):
            for ci, v in enumerate(row):
                self._cell(tb.cell(ri, ci), str(v))
        # 表后留空
        sp = self.doc.add_paragraph()
        fmt_para(sp, indent=None, before=0, after=6)
        set_font(sp.add_run(""), size=6)
        return tb

    def _cell(self, cell, text, bold=False):
        cell.text = ""
        p = cell.paragraphs[0]
        fmt_para(p, align=WD_ALIGN_PARAGRAPH.CENTER, indent=None, before=1, after=1, spacing=1.15)
        run = p.add_run(text)
        set_font(run, cn=HEI, en=EN, size=10.5, bold=bold)
        cell.vertical_alignment = 1

    def equation(self, text):
        self.eq_no += 1
        p = self.doc.add_paragraph()
        fmt_para(p, align=WD_ALIGN_PARAGRAPH.LEFT, indent=None, before=3, after=3)
        sec = self.doc.sections[-1]
        usable = sec.page_width - sec.left_margin - sec.right_margin
        ts = p.paragraph_format.tab_stops
        ts.add_tab_stop(int(usable / 2), alignment=WD_ALIGN_PARAGRAPH.CENTER)
        ts.add_tab_stop(int(usable), alignment=WD_ALIGN_PARAGRAPH.RIGHT)
        r = p.add_run("\t" + text + "\t")
        set_font(r, cn=CN, en=EN, size=12)
        r2 = p.add_run(f"（{self.eq_no}）")
        set_font(r2, cn=HEI, en=EN, size=10.5)

    def code(self, text):
        lines = text.strip("\n").split("\n")
        for i, ln in enumerate(lines):
            p = self.doc.add_paragraph()
            pf = p.paragraph_format
            p.alignment = WD_ALIGN_PARAGRAPH.LEFT
            pf.first_line_indent = Pt(0)
            pf.left_indent = Cm(0.6)
            pf.space_before = Pt(3 if i == 0 else 0)
            pf.space_after = Pt(3 if i == len(lines) - 1 else 0)
            pf.line_spacing = 1.0
            run = p.add_run(ln if ln else " ")
            set_font(run, cn=CN, en=MONO, size=9)
            shade(p, "F4F4F4")

    def reference(self, text):
        p = self.doc.add_paragraph()
        fmt_para(p, align=WD_ALIGN_PARAGRAPH.JUSTIFY, indent=Pt(0), before=0, after=3)
        run = p.add_run(text)
        set_font(run, cn=CN, en=EN, size=10.5)

    def render(self, blocks):
        for b in blocks:
            kind = b[0]
            if kind == "h1":
                self.heading(1, b[1])
            elif kind == "h2":
                self.heading(2, b[1])
            elif kind == "h3":
                self.heading(3, b[1])
            elif kind == "p":
                self.para(b[1])
            elif kind == "bl":
                self.bullet(b[1])
            elif kind == "fig":
                self.figure(b[1], b[2], b[3] if len(b) > 3 else 14.0)
            elif kind == "figph":
                self.figure_placeholder(b[1], b[2])
            elif kind == "tab":
                self.table(b[1], b[2], b[3])
            elif kind == "eq":
                self.equation(b[1])
            elif kind == "code":
                self.code(b[1])
            elif kind == "ref":
                self.reference(b[1])
            else:
                raise ValueError(kind)

    def _start_body_section(self):
        """在正文第一个标题前插入分节段落，并让正文节页码从 1 开始"""
        body = self.doc.element.body
        final = body.find(qn("w:sectPr"))
        first_h1 = None
        for child in body.iterchildren():
            if child.tag != qn("w:p"):
                continue
            ppr = child.find(qn("w:pPr"))
            if ppr is None:
                continue
            st = ppr.find(qn("w:pStyle"))
            if st is not None and st.get(qn("w:val")) == self.proto_h1_id:
                first_h1 = child
                break
        if first_h1 is None:
            return
        from copy import deepcopy as dc
        p = OxmlElement("w:p")
        ppr = OxmlElement("w:pPr")
        ppr.append(dc(final))
        p.append(ppr)
        first_h1.addprevious(p)
        # 正文节页码重编
        pg = final.find(qn("w:pgNumType"))
        if pg is None:
            pg = OxmlElement("w:pgNumType")
            final.append(pg)
        pg.set(qn("w:start"), "1")

    def save(self):
        self._start_body_section()
        self.doc.save(self.out)
        print("已生成:", os.path.abspath(self.out))
        print(f"图 {self.fig_no} 张，表 {self.tab_no} 个，公式 {self.eq_no} 个")


def main():
    template, out = sys.argv[1], sys.argv[2]
    b = Builder(template, out)
    b.render(content.BLOCKS)
    b.save()


if __name__ == "__main__":
    main()
