"""Generate the C++ API reference pages from the library headers.

Run by the mkdocs-gen-files plugin during every `mkdocs build` / `mkdocs serve`:

1. runs Doxygen (docs/api/Doxyfile) on lib/kiichigo_motion/include, XML output only;
2. turns the XML into one Markdown page per group of headers (PAGES below), written as
   virtual files under api/cpp/ (nothing is written into docs/).

The documentation itself lives in the headers as /// comments. To document something new,
write a /// comment above it (or ///< after it); it appears here on the next build.
Needs `doxygen` on the PATH; without it the pages say so instead of failing the build.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import mkdocs_gen_files

ROOT = Path.cwd()
OUT_DIR = ROOT / "build-docs" / "doxygen"
XML_DIR = OUT_DIR / "xml"

# (page file, title, intro, headers in order)
PAGES = [
    ("motion-core.md", "MotionCore and HostLink",
     "The controller itself and the host-protocol endpoint that feeds it.",
     ["kiichigo/core/MotionCore.h", "kiichigo/core/HostLink.h"]),
    ("config.md", "Configuration and types",
     "The structures you fill in before `MotionCore::begin()`, and the shared enums and data types.",
     ["kiichigo/core/Config.h", "kiichigo/core/Types.h"]),
    ("hal.md", "Hardware interfaces",
     "The three interfaces the core uses to reach hardware. Implement them to support a new "
     "driver chip, switch source or transport.",
     ["kiichigo/hal/StepperDriver.h", "kiichigo/hal/DigitalInput.h", "kiichigo/hal/ByteStream.h"]),
    ("pico.md", "Pico platform layer",
     "Implementations of the hardware interfaces for the RP2040 / RP2350, and the dual-core runtime.",
     ["kiichigo/pico/Runtime.h", "kiichigo/pico/StepDirDriver.h", "kiichigo/pico/TB67S128FTG.h",
      "kiichigo/pico/Inputs.h", "kiichigo/pico/MCP23S17.h", "kiichigo/pico/UsbCdcStream.h"]),
    ("protocol.md", "Protocol, framing and utilities",
     "Message ids, frame encoding and the lock-free queue used between the cores.",
     ["kiichigo/core/Protocol.h", "kiichigo/core/Framing.h", "kiichigo/core/SpscQueue.h",
      "kiichigo/core/Platform.h"]),
]

GITHUB_SRC = "https://github.com/mohas95/kiichigoMotion/blob/main/lib/kiichigo_motion/include/"


# ------------------------------------------------------------------------------------------
# Doxygen
# ------------------------------------------------------------------------------------------
def run_doxygen() -> bool:
    if shutil.which("doxygen") is None:
        return False
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    config = (ROOT / "docs/api/Doxyfile").read_text() + f"\nOUTPUT_DIRECTORY = {OUT_DIR}\n"
    subprocess.run(["doxygen", "-"], input=config.encode(), cwd=ROOT, check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return (XML_DIR / "index.xml").exists()


# ------------------------------------------------------------------------------------------
# Doxygen description XML -> Markdown
# ------------------------------------------------------------------------------------------
def text_of(el) -> str:
    """Plain text of an element (types, initialisers, names)."""
    if el is None:
        return ""
    return re.sub(r"\s+", " ", "".join(el.itertext())).strip()


def inline(el) -> str:
    """Markdown for the inline content of an element."""
    out = [el.text or ""]
    for child in el:
        tag = child.tag
        if tag == "computeroutput":
            out.append(f"`{text_of(child)}`")
        elif tag == "bold":
            out.append(f"**{inline(child).strip()}**")
        elif tag == "emphasis":
            out.append(f"*{inline(child).strip()}*")
        elif tag == "ref":
            out.append(f"`{text_of(child)}`")
        elif tag == "ulink":
            out.append(f"[{inline(child).strip()}]({child.get('url')})")
        elif tag in ("simplesect", "parameterlist", "itemizedlist", "orderedlist",
                     "programlisting", "table"):
            pass  # block content: handled by blocks()
        elif tag == "linebreak":
            out.append("\n")
        else:
            out.append(inline(child))
        out.append(child.tail or "")
    return "".join(out)


def table_md(el) -> str:
    rows = []
    for row in el.findall("row"):
        cells = [inline_para(entry) for entry in row.findall("entry")]
        rows.append("| " + " | ".join(c.replace("|", "\\|") for c in cells) + " |")
    if not rows:
        return ""
    ncols = rows[0].count("|") - 1
    return "\n".join([rows[0], "|" + "---|" * ncols] + rows[1:])


def inline_para(el) -> str:
    parts = [inline(p).strip() for p in el.findall("para")]
    return " ".join(p for p in parts if p) or inline(el).strip()


def blocks(el, params: list, returns: list, notes: list) -> list[str]:
    """Paragraph-level Markdown blocks; collects @param / @return / notes separately."""
    out: list[str] = []
    for para in el.findall("para"):
        text = re.sub(r"[ \t]+", " ", inline(para)).strip()
        if text:
            out.append(text)
        for child in para:
            if child.tag == "itemizedlist" or child.tag == "orderedlist":
                items = []
                for i, li in enumerate(child.findall("listitem"), 1):
                    mark = "-" if child.tag == "itemizedlist" else f"{i}."
                    items.append(f"{mark} " + " ".join(blocks(li, params, returns, notes)))
                out.append("\n".join(items))
            elif child.tag == "programlisting":
                lines = [text_of_codeline(cl) for cl in child.findall("codeline")]
                out.append("```cpp\n" + "\n".join(lines) + "\n```")
            elif child.tag == "table":
                out.append(table_md(child))
            elif child.tag == "parameterlist":
                for item in child.findall("parameteritem"):
                    names = ", ".join(text_of(n) for n in item.iter("parametername"))
                    desc = " ".join(blocks(item.find("parameterdescription"), [], [], []))
                    params.append((names, desc, child.get("kind")))
            elif child.tag == "simplesect":
                kind = child.get("kind")
                body = " ".join(blocks(child, params, returns, notes))
                if kind == "return":
                    returns.append(body)
                elif kind in ("note", "warning", "attention", "remark"):
                    notes.append((kind, body))
                elif kind == "see":
                    out.append(f"See {body}")
                else:
                    out.append(body)
    return out


def text_of_codeline(cl) -> str:
    parts = []
    for node in cl.iter():
        if node.tag == "sp":
            parts.append(" ")
        elif node.text and node.tag != "sp":
            parts.append(node.text)
        if node.tail and node is not cl:
            parts.append(node.tail)
    return "".join(parts)


def describe(member) -> str:
    """Full Markdown description (brief + detailed + params + return + notes)."""
    params: list = []
    returns: list = []
    notes: list = []
    parts = []
    brief_el, detail_el = member.find("briefdescription"), member.find("detaileddescription")
    b = blocks(brief_el, params, returns, notes) if brief_el is not None else []
    d = blocks(detail_el, params, returns, notes) if detail_el is not None else []
    # JAVADOC_AUTOBRIEF splits the first sentence off; join it back to its paragraph.
    if b and d and not d[0].startswith(("```", "|", "-", "1.")):
        d[0] = b[-1] + " " + d[0]
        b = b[:-1]
    parts = b + d
    md = "\n\n".join(p for p in parts if p)
    real = [p for p in params if p[2] in (None, "param")]
    tparams = [p for p in params if p[2] == "templateparam"]
    if tparams:
        md += "\n\n**Template parameters**\n\n" + "\n".join(f"- `{n}`: {d}" for n, d, _ in tparams)
    if real:
        md += "\n\n**Parameters**\n\n" + "\n".join(f"- `{n}`: {d}" for n, d, _ in real)
    if returns:
        md += "\n\n**Returns:** " + " ".join(returns)
    for kind, body in notes:
        md += f'\n\n!!! {"warning" if kind in ("warning", "attention") else "note"}\n    {body}'
    return md.strip()


def brief(member) -> str:
    """One-line summary: brief description, or the first sentence of the detailed one."""
    b = describe_part(member, "briefdescription")
    if not b:
        b = describe_part(member, "detaileddescription")
        b = re.split(r"(?<=\.)\s", b, maxsplit=1)[0] if b else ""
    return b.replace("\n", " ").replace("|", "\\|")


def describe_part(member, tag) -> str:
    el = member.find(tag)
    if el is None:
        return ""
    return " ".join(blocks(el, [], [], [])).strip()


# ------------------------------------------------------------------------------------------
# Model
# ------------------------------------------------------------------------------------------
def load(refid: str):
    return ET.parse(XML_DIR / f"{refid}.xml").getroot().find("compounddef")


def anchor(name: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-")


def signature(m) -> str:
    kind = m.get("kind")
    name = text_of(m.find("name"))
    typ = text_of(m.find("type"))
    if kind == "function":
        args = tidy(text_of(m.find("argsstring")))
        typ = tidy(typ)
        args = re.sub(r"\s*=\s*0$", " = 0", args)
        prefix = ""
        if m.get("static") == "yes":
            prefix += "static "
        if m.get("virt") in ("virtual", "pure-virtual") and "override" not in args:
            prefix += "virtual "
        tmpl = m.find("templateparamlist")
        t = ""
        if tmpl is not None:
            t = "template <" + ", ".join(text_of(p.find("type")) + (" " + text_of(p.find("declname")) if p.find("declname") is not None else "") for p in tmpl.findall("param")) + ">\n"
        return f"{t}{prefix}{typ + ' ' if typ else ''}{name}{args}".replace(" ,", ",")
    if kind == "variable":
        init = text_of(m.find("initializer"))
        prefix = "static " if m.get("static") == "yes" and "constexpr" not in typ else ""
        return f"{prefix}{typ} {name}{text_of(m.find('argsstring'))}{(' ' + init) if init else ''};"
    if kind == "define":
        return f"#define {name}"
    if kind == "typedef":
        return f"using {name} = {typ};"
    return name


def tidy(sig: str) -> str:
    """Doxygen writes `const char *` and `Status &out`; use `const char*` and `Status& out`."""
    return re.sub(r"\s+([*&]+)\s*", r"\1 ", sig).replace("* )", "*)").replace("& )", "&)").strip()


def public_sections(cd):
    for sec in cd.findall("sectiondef"):
        k = sec.get("kind")
        if k.startswith("public") or k in ("func", "var", "enum", "define", "typedef"):
            for m in sec.findall("memberdef"):
                if m.get("prot", "public") == "public":
                    yield k, m


def enum_table(m) -> str:
    rows = ["| Value | Description |", "|---|---|"]
    for v in m.findall("enumvalue"):
        name = text_of(v.find("name"))
        init = text_of(v.find("initializer")).lstrip("= ").strip()
        label = f"`{name}`" + (f" = {init}" if init else "")
        rows.append(f"| {label} | {brief(v) or describe(v)} |")
    return "\n".join(rows)


def render_enum(m, level: str) -> str:
    name = text_of(m.find("name"))
    strong = "enum class" if m.get("strong") == "yes" else "enum"
    typ = text_of(m.find("type"))
    sig = f"{strong} {name}" + (f" : {typ}" if typ else "")
    out = [f"{level} `{name}` {{ #{anchor(text_of(m.find('qualifiedname')) or name)} }}",
           f"```cpp\n{sig}\n```"]
    d = describe(m)
    if d:
        out.append(d)
    out.append(enum_table(m))
    return "\n\n".join(out)


def render_field_table(fields, constants: bool = False) -> str:
    head = "| Constant | Type | Value | Description |" if constants else "| Field | Type | Default | Description |"
    rows = [head, "|---|---|---|---|"]
    for m in fields:
        name = text_of(m.find("name")) + text_of(m.find("argsstring"))
        init = text_of(m.find("initializer")).lstrip("=").strip()
        init = init.lstrip("{").rstrip("}").strip() if init.startswith("{") else init
        desc = describe(m).replace("\n\n", " ").replace("\n", " ").replace("|", "\\|")
        rows.append(f"| `{name}` | `{tidy(text_of(m.find('type')))}` | {('`' + init + '`') if init else ''} | {desc} |")
    return "\n".join(rows)


def render_function(m, level: str, owner: str) -> str:
    name = text_of(m.find("name"))
    out = [f"{level} `{name}()` {{ #{anchor(owner + '-' + name)} }}" if level else "",
           f"```cpp\n{signature(m)}\n```"]
    d = describe(m)
    if d:
        out.append(d)
    return "\n\n".join(p for p in out if p)


def render_compound(refid: str) -> str:
    cd = load(refid)
    full = text_of(cd.find("compoundname"))
    short = full.split("::")[-1]
    kind = cd.get("kind")
    tmpl = cd.find("templateparamlist")
    head_sig = ""
    if tmpl is not None:
        head_sig = "template <" + ", ".join(
            f"{text_of(p.find('type'))} {text_of(p.find('declname'))}".strip()
            for p in tmpl.findall("param")) + ">\n"
    bases = [f"public {text_of(b)}" for b in cd.findall("basecompoundref") if b.get("prot") == "public"]
    head_sig += f"{kind} {full}" + (f" : {', '.join(bases)}" if bases else "")
    out = [f"### `{short}` {{ #{anchor(full)} }}", f"```cpp\n{head_sig}\n```"]
    d = describe(cd)
    if d:
        out.append(d)

    members = list(public_sections(cd))
    enums = [m for _, m in members if m.get("kind") == "enum"]
    fields = [m for k, m in members if m.get("kind") == "variable"]
    funcs = [m for _, m in members if m.get("kind") == "function"]
    # Skip compiler-ish noise: destructors with no docs.
    funcs = [f for f in funcs if not (text_of(f.find("name")).startswith("~") and not describe(f))]

    for e in enums:
        out.append(render_enum(e, "####"))

    if fields:
        all_static = all(f.get("static") == "yes" for f in fields)
        out.append("**Constants**" if all_static else "**Fields**")
        out.append(render_field_table(fields, all_static))

    if funcs:
        rows = ["| Function | Description |", "|---|---|"]
        for f in funcs:
            n = text_of(f.find("name"))
            rows.append(f"| [`{n}()`](#{anchor(full + '-' + n)}) | {brief(f)} |")
        out.append("**Functions**")
        out.append("\n".join(rows))
        seen = set()
        for f in funcs:
            n = text_of(f.find("name"))
            # Overloads share one heading.
            heading = "" if n in seen else "####"
            seen.add(n)
            out.append(render_function(f, heading, full))
    return "\n\n".join(out)


def build_index():
    """Map header path -> (file compounddef, [class refids], [namespace members])."""
    idx = ET.parse(XML_DIR / "index.xml").getroot()
    files, classes, ns_members = {}, {}, {}
    for c in idx.findall("compound"):
        kind = c.get("kind")
        if kind == "file":
            cd = load(c.get("refid"))
            loc = cd.find("location").get("file")
            files[loc] = cd
        elif kind in ("class", "struct"):
            cd = load(c.get("refid"))
            name = text_of(cd.find("compoundname"))
            if cd.get("prot", "public") != "public":
                continue
            # Nested types of MotionCore etc. are private implementation details.
            if name.count("::") > (2 if "::pico::" in name else 1):
                continue
            loc = cd.find("location").get("file")
            classes.setdefault(loc, []).append((int(cd.find("location").get("line")), c.get("refid")))
        elif kind == "namespace":
            cd = load(c.get("refid"))
            nsname = text_of(cd.find("compoundname"))
            for k, m in public_sections(cd):
                loc = m.find("location").get("file")
                ns_members.setdefault(loc, []).append((nsname, m, cd))
    for v in classes.values():
        v.sort()
    return files, classes, ns_members


def render_namespace_members(items) -> list[str]:
    """Free functions, constants, enums and macros declared at namespace scope in one header."""
    out = []
    groups: dict[str, list] = {}
    for nsname, m, nscd in items:
        groups.setdefault(nsname, []).append((m, nscd))
    for lst in groups.values():
        lst.sort(key=lambda t: int(t[0].find("location").get("line")))
    ordered = sorted(groups.items(), key=lambda kv: int(kv[1][0][0].find("location").get("line")))
    for nsname, lst in ordered:
        nscd = lst[0][1]
        sub_ns = nsname.count("::") >= 1 and not nsname.endswith("::pico")
        if sub_ns:
            short = nsname.split("::")[-1]
            out.append(f"### namespace `{short}` {{ #{anchor(nsname)} }}")
            d = describe(nscd)
            if d:
                out.append(d)
        enums = [m for m, _ in lst if m.get("kind") == "enum"]
        consts = [m for m, _ in lst if m.get("kind") == "variable"]
        funcs = [m for m, _ in lst if m.get("kind") == "function"]
        for e in enums:
            out.append(render_enum(e, "###"))
        if consts:
            rows = ["| Constant | Value | Description |", "|---|---|---|"]
            for c in consts:
                init = text_of(c.find("initializer")).lstrip("=").strip()
                desc = describe(c).replace("\n", " ").replace("|", "\\|")
                rows.append(f"| `{text_of(c.find('name'))}` | `{init}` | {desc} |")
            if not sub_ns:
                out.append("### Constants")
            out.append("\n".join(rows))
        for f in funcs:
            out.append(render_function(f, "###", nsname).replace("### `", "### `", 1))
    return out


def render_defines(file_cd) -> list[str]:
    out = []
    for sec in file_cd.findall("sectiondef"):
        if sec.get("kind") != "define":
            continue
        for m in sec.findall("memberdef"):
            name = text_of(m.find("name"))
            out.append(f"### `{name}` {{ #{anchor(name)} }}\n\n```cpp\n#define {name}\n```\n\n{describe(m)}")
    return out


def render_page(title, intro, headers, files, classes, ns_members) -> str:
    out = [f"# {title}", intro,
           '!!! info "Generated from the headers"\n'
           "    This page is built from the `///` comments in `lib/kiichigo_motion/include/`. "
           "To change it, edit the header."]
    for h in headers:
        fcd = files.get(h)
        out.append(f"## `{h}` {{ #{anchor(h)} }}")
        out.append(f'```cpp\n#include "{h}"\n```')
        if fcd is not None:
            d = describe(fcd)
            if d:
                out.append(d)
        out.append(f"[View source]({GITHUB_SRC}{h})")
        out += render_defines(fcd) if fcd is not None else []
        out += render_namespace_members(ns_members.get(h, []))
        for _, refid in classes.get(h, []):
            out.append(render_compound(refid))
    return "\n\n".join(out) + "\n"


def main():
    have = run_doxygen()
    if not have:
        note = ('!!! warning "Doxygen not found"\n    The C++ API pages are generated with '
                "[Doxygen](https://www.doxygen.nl). Install it (`apt install doxygen`, "
                "`brew install doxygen`) and rebuild. The published site always has them.\n")
        for fname, title, intro, _ in PAGES:
            with mkdocs_gen_files.open(f"api/cpp/{fname}", "w") as f:
                f.write(f"# {title}\n\n{intro}\n\n{note}")
        return
    files, classes, ns_members = build_index()
    for fname, title, intro, headers in PAGES:
        with mkdocs_gen_files.open(f"api/cpp/{fname}", "w") as f:
            f.write(render_page(title, intro, headers, files, classes, ns_members))
        mkdocs_gen_files.set_edit_path(f"api/cpp/{fname}", "../lib/kiichigo_motion/include/" + headers[0])


main()
