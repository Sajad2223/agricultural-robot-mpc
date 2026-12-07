"""Generate diagrams/architecture.drawio (Fig. 1, one column).

Usage: python3 make_architecture.py <out.drawio> [main.aux]

The equation numbers printed in the boxes are read from the LaTeX .aux file
when it is given, so the figure follows the manuscript numbering.  Without
it, the defaults in EQ are used.  Mathematical labels are written in LaTeX,
\\( ... \\), and typeset by draw.io (Extras > Mathematical Typesetting).
"""
import html
import re
import sys

EQ = {"vehicle": "1", "frd_family": "6", "local_model": "7", "simc": "8", "margin": "13",
      "family": "16", "estimator": "17", "selection": "18", "prediction": "19", "qp": "20",
      "projection": "21", "minmax": "22"}
if len(sys.argv) > 2:
    aux = open(sys.argv[2]).read()
    for key in EQ:
        m = re.search(r"\\newlabel\{eq:%s\}\{\{([^}]*)\}" % key, aux)
        if m:
            EQ[key] = m.group(1)


def eq(*keys):
    nums = ", ".join("(%s)" % EQ[k] for k in keys)
    return ("Eq.&nbsp;" if len(keys) == 1 else "Eqs.&nbsp;") + nums


cells = []
BG = "#FFFFFF"


def tex(s):
    """Inline LaTeX; draw.io typesets it when the diagram has math="1"."""
    return "\\({" + s + "}\\)"          # the braces keep MathJax from breaking the line at a comma


def esc(s):
    return html.escape(s, quote=True)


def box(id, x, y, w, h, title, body, fill, stroke):
    label = f'<b>{title}</b><br><span style="font-size:10px">{body}</span>'
    cells.append(
        f'<mxCell id="{id}" value="{esc(label)}" style="rounded=1;whiteSpace=wrap;html=1;fillColor={fill};'
        f'strokeColor={stroke};fontFamily=Helvetica;fontSize=11;arcSize=12;spacing=2;" vertex="1" parent="1">'
        f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')


def zone(id, x, y, w, h, label):
    cells.append(
        f'<mxCell id="{id}" value="{esc("<b>" + label + "</b>")}" style="rounded=1;whiteSpace=wrap;html=1;'
        f'fillColor=#FAFAFA;strokeColor=#B3B3B3;fontFamily=Helvetica;fontSize=10;align=center;verticalAlign=top;'
        f'spacingTop=1;arcSize=5;" vertex="1" parent="1">'
        f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')


n = [0]


def edge(src, dst, label="", pts=(), dashed=False, color="#333333", ex=None, ey=None, nx=None, ny=None,
         start=None, bg=BG, lx=None):
    """Orthogonal arrow.  `start` = (x, y) begins the arrow at a free point instead of a box."""
    n[0] += 1
    st = (f"edgeStyle=orthogonalEdgeStyle;rounded=1;html=1;endArrow=block;endFill=1;endSize=6;strokeColor={color};"
          f"fontFamily=Helvetica;fontSize=10;fontColor=#222222;labelBackgroundColor={bg};strokeWidth=1.3;")
    if dashed:
        st += "dashed=1;"
    if ex is not None:
        st += f"exitX={ex};exitY={ey};exitDx=0;exitDy=0;"
    if nx is not None:
        st += f"entryX={nx};entryY={ny};entryDx=0;entryDy=0;"
    # padding inside the label gives the arrow clear space on every side of the text
    value = esc(f'<span style="display:inline-block;padding:3px 5px;white-space:nowrap">{label}</span>') if label else ""
    p = "".join(f'<mxPoint x="{a}" y="{b}"/>' for a, b in pts)
    arr = f'<Array as="points">{p}</Array>' if pts else ""
    sp = f'<mxPoint x="{start[0]}" y="{start[1]}" as="sourcePoint"/>' if start else ""
    geo = f'x="{lx:.3f}" ' if lx is not None else ""
    source = "" if start else f' source="{src}"'
    cells.append(
        f'<mxCell id="e{n[0]}" value="{value}" style="{st}" edge="1" parent="1"{source} target="{dst}">'
        f'<mxGeometry {geo}relative="1" as="geometry">{sp}{arr}</mxGeometry></mxCell>')


Y, YS = "#FFF2CC", "#D6B656"
B, BS = "#DAE8FC", "#6C8EBF"
R, RS = "#F8CECC", "#B85450"
G, GS = "#D5E8D4", "#82B366"
P, PS = "#E1D5E7", "#9673A6"

# ---------------------------------------------------------------- geometry
xOut, xIn = 12, 28                       # feedback buses (pose, speed and yaw rate)
xl, wl = 44, 132                         # online column
xr, wr = 230, 108                        # offline column
xBus = (xl + wl + xr) / 2                # dashed bus between the columns
h, pitch = 54, 100
row = [i * pitch for i in range(5)]
mid = [y + h / 2 for y in row]

zone("zB", xr - 7, row[1] - 20, wr + 14, row[3] + h + 7 - (row[1] - 20), "Offline design")

box("L1", xl, row[0], wl, h, "Mission layer", f"allocation and routes,<br>{eq('minmax')}", Y, YS)
box("L2", xl, row[1], wl, h, "Margin-aware MPC", f"prediction and QP,<br>{eq('prediction', 'qp')}", B, BS)
box("L3", xl, row[2], wl, h, "Projection", f"onto the envelope,<br>{eq('projection')}", R, RS)
box("L4", xl, row[3], wl, h, "Scheduled servo", f"PI gains,<br>{eq('simc')}", G, GS)
box("L5", xl, row[4], wl, h, "Vehicle and terrain", f"dynamics,<br>{eq('vehicle')}", P, PS)

box("R3", xr, row[1], wr, h, "Envelope family",
    f"{tex(r'v_{\mathrm{cap}}(|\kappa|;\boldsymbol{\lambda})')},<br>{eq('family')}", R, RS)
box("R2", xr, row[2], wr, h, "Margin maps", f"{tex(r'M(v,\kappa)')} per class,<br>{eq('margin')}", R, RS)
box("R1", xr, row[3], wr, h, "FRD experiments", f"local models,<br>{eq('frd_family', 'local_model')}", B, BS)
box("R0", xr, row[4], wr, h, "Level selection", f"gain ratio bounds,<br>{eq('estimator', 'selection')}", G, GS)

# ------------------------------------------------------------------ arrows
edge("L1", "L2", "paths, " + tex(r"v_{\mathrm{des}}"))
edge("L2", "L3", tex(r"(v_0,\,\kappa_0)"))
edge("L3", "L4", tex(r"(v^{\mathrm{c}},\,r^{\mathrm{c}})"))
edge("L4", "L5", tex(r"\boldsymbol{u}"))
edge("R1", "R2")
edge("R2", "R3")

# measured signals back to the servo and to the MPC
edge("L5", "L4", tex(r"v,\,r"), pts=[(xIn, row[4] + 0.35 * h), (xIn, row[3] + 0.65 * h)],
     ex=0, ey=0.35, nx=0, ny=0.65)
edge("L5", "L2", "pose", pts=[(xOut, row[4] + 0.70 * h), (xOut, mid[1])], ex=0, ey=0.70, nx=0, ny=0.5)

# online level selection: servo signals in, level out to the envelope family
edge("L5", "R0", tex(r"\boldsymbol{u},\,v,\,r"), ex=1, ey=0.5, nx=0, ny=0.5)
xSide = xr + wr + 16
edge("R0", "R3", tex(r"\boldsymbol{\lambda}"), pts=[(xSide, mid[4]), (xSide, mid[1])], ex=1, ey=0.5, nx=1, ny=0.5, color=GS)

# the cap of the selected level feeds the MPC, the projection and the speed profile (dashed: offline data)
edge("R3", "L2", dashed=True, color=RS, ex=0, ey=0.5, nx=1, ny=0.5)
edge(None, "L1", tex(r"v_{\mathrm{cap}}"), pts=[(xBus, mid[0])], dashed=True, color=RS, nx=1, ny=0.5,
     start=(xBus, mid[1]), lx=-0.30)
edge(None, "L3", pts=[(xBus, mid[2])], dashed=True, color=RS, nx=1, ny=0.5, start=(xBus, mid[1]))
edge("R1", "L4", dashed=True, color=GS, ex=0, ey=0.5, nx=1, ny=0.5)   # servo gains

xml = ('<mxfile host="app.diagrams.net"><diagram name="architecture"><mxGraphModel dx="800" dy="600" grid="0" '
       'gridSize="10" guides="1" tooltips="1" connect="1" arrows="1" fold="1" page="0" pageScale="1" '
       'pageWidth="380" pageHeight="520" math="1" shadow="0"><root><mxCell id="0"/><mxCell id="1" parent="0"/>'
       + "".join(cells) + '</root></mxGraphModel></diagram></mxfile>')
open(sys.argv[1], "w").write(xml)
