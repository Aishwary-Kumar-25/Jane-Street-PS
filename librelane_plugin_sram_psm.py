"""
LibreLane plugin: expose the IHP SRAM macro's Metal4 obstructions as its GDS
actually has them, strictly for OpenROAD.IRDropReport.

Source: https://github.com/TinyTapeout/ttihp-cmos5l-sram-example/issues/3

Background:
  RM_IHPSG13_1P_256x16_c2_bm_bist.lef declares a Metal4 OBS band across each
  array power column between the VDD! and VDDARRAY! pins (local y 39.085..45.205
  um). The macro GDS contains no Metal4 in that band. Full-height VPWR stripes
  created by Project.ExtendPowerStripes must cross the band to join VDD! and
  VDDARRAY!. Starting in OpenROAD 26.4 (LibreLane 3.1.0 / ttihp27a), PSM treats
  power shapes overlapping a fixed macro's LEF OBS (minus pins) as shorts
  (PSM-0043) and fails connectivity (PSM-0069).

  Rather than editing the PDK LEF or disabling RUN_IRDROP_REPORT, these two
  steps bracket OpenROAD.IRDropReport:
    Project.SramPsmView    (after OpenROAD.STAPostPNR): swaps each IHP SRAM
                           instance onto a temporary master copy whose Metal4
                           OBS is clipped to the GDS Metal4 (expanded by the
                           minimum spacing). Fails if any removed OBS overlaps
                           actual GDS Metal4.
    Project.SramPsmRestore (after OpenROAD.IRDropReport): restores every
                           instance to its original PDK master and deletes the
                           temporary library.

  Floorplanning, PDN, placement, CTS, routing, Magic/KLayout stream-out, DRC,
  LVS, and Tiny Tapeout precheck all see the unedited PDK LEF and GDS.
"""
import json
import os
import re
from decimal import Decimal

from librelane.config import Variable
from librelane.logging import info
from librelane.steps import Step
from librelane.steps.odb import OdbpyStep

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "odb_sram_psm.py")
DBU = 1000


def is_ihp_sram(name, macro):
    return name.startswith("RM_IHPSG13_") and any("sram" in str(f) for f in macro.lef)


def metal4_obs(lef_text, name):
    """Return the Metal4 RECTs of MACRO <name>'s OBS section, in um."""
    m = re.search(
        r"^MACRO\s+%s\b.*?^END\s+%s\b" % (re.escape(name), re.escape(name)),
        lef_text,
        re.S | re.M,
    )
    if not m:
        raise ValueError("no MACRO %s" % name)
    o = re.search(r"^\s*OBS\b(.*?)^\s*END\s*$", m.group(0), re.S | re.M)
    rects, layer = [], None
    for ln in (o.group(1) if o else "").splitlines():
        w = ln.replace(";", " ").split()
        if w[:1] == ["LAYER"]:
            layer = w[1]
        elif w[:1] == ["RECT"] and layer == "Metal4":
            rects.append(tuple(float(v) for v in w[1:5]))
        elif w and layer == "Metal4" and w[0] != "RECT":
            raise ValueError(
                "%s: Metal4 OBS has a %s statement; only RECT is handled" % (name, w[0])
            )
    return rects


def cut(name, lef, gds, layer, spacing):
    """Clip Metal4 OBS of <name> to its GDS Metal4 widened by spacing."""
    import klayout.db as kdb

    ly = kdb.Layout()
    ly.read(gds)
    cell = ly.cell(name)
    if cell is None:
        raise ValueError(
            "GDS %s has no cell named %r (refusing to fall back to top cell)"
            % (gds, name)
        )
    layer_idx = ly.find_layer(*layer)
    if layer_idx is None:
        raise ValueError(
            "GDS %s has no layer %d/%d (check SRAM_PSM_GDS_LAYER)"
            % (gds, layer[0], layer[1])
        )
    raw_metal = kdb.Region(cell.begin_shapes_rec(layer_idx))
    if raw_metal.is_empty():
        raise ValueError(
            "GDS %s cell %r layer %d/%d contains no shapes"
            % (gds, name, layer[0], layer[1])
        )
    metal = raw_metal.merged()
    if abs(ly.dbu * DBU - 1) > 1e-9:
        metal = metal.transformed(kdb.ICplxTrans(ly.dbu * DBU))

    obs = kdb.Region()
    with open(lef, "r", encoding="utf-8") as f:
        lef_text = f.read()
    for x0, y0, x1, y1 in metal4_obs(lef_text, name):
        obs.insert(kdb.Box(*(int(round(v * DBU)) for v in (x0, y0, x1, y1))))
    obs.merge()

    keep = (obs & metal.sized(int(round(spacing * DBU)))).merged()
    removed = obs - keep
    rects = []
    for poly in keep.each():
        for t in poly.decompose_trapezoids(kdb.Polygon.TD_htrapezoids):
            b = t.bbox()
            if kdb.Polygon(b).area() != t.area():
                raise ValueError(
                    "%s: a non-rectangular piece after the cut at %s" % (name, b)
                )
            rects.append([b.left, b.bottom, b.right, b.top])

    um2 = lambda r: r.area() / DBU / DBU
    return rects, {
        "gds_cell": cell.name,
        "gds_layer": "%d/%d" % (layer[0], layer[1]),
        "metal_shapes": raw_metal.count(),
        "metal_um2": round(um2(metal), 3),
        "before_um2": round(um2(obs), 3),
        "after_um2": round(um2(keep), 3),
        "removed_um2": round(um2(removed), 3),
        "removed_on_metal_um2": round(um2(removed & metal), 6),
        "rects": len(rects),
    }


@Step.factory.register()
class SramPsmView(OdbpyStep):
    id = "Project.SramPsmView"
    name = "IHP SRAM Metal4 as in its GDS, for the power-grid analysis"

    config_vars = [
        Variable(
            "SRAM_PSM_LAYER",
            str,
            "The layer whose obstruction is cut to the GDS.",
            default="Metal4",
        ),
        Variable(
            "SRAM_PSM_GDS_LAYER",
            str,
            "That layer's GDS layer/datatype.",
            default="50/0",
        ),
        Variable(
            "SRAM_PSM_SPACING",
            Decimal,
            "Kept around the GDS metal (the layer's minimum spacing).",
            units="µm",
            default=Decimal("0.21"),
        ),
    ]

    def get_script_path(self):
        return SCRIPT

    def get_command(self):
        return super().get_command() + [
            "--mode",
            "apply",
            "--layer",
            self.config["SRAM_PSM_LAYER"],
            "--cuts",
            os.path.join(self.step_dir, "sram_obs.json"),
        ]

    def run(self, state_in, **kwargs):
        os.makedirs(self.step_dir, exist_ok=True)
        layer = tuple(int(v) for v in self.config["SRAM_PSM_GDS_LAYER"].split("/"))
        cuts, figures = {}, {}
        for name, macro in (self.config["MACROS"] or {}).items():
            if not is_ihp_sram(name, macro):
                continue
            cuts[name], figures[name] = cut(
                name,
                str(macro.lef[0]),
                str(macro.gds[0]),
                layer,
                float(self.config["SRAM_PSM_SPACING"]),
            )
            info(
                "%s: %s (%s/%s: %d shapes, %.1f um2) obstruction %.1f -> %.1f um2 (%d rects), %.6f um2 of the removed part on GDS metal"
                % (
                    name,
                    self.config["SRAM_PSM_LAYER"],
                    figures[name]["gds_cell"],
                    figures[name]["gds_layer"],
                    figures[name]["metal_shapes"],
                    figures[name]["metal_um2"],
                    figures[name]["before_um2"],
                    figures[name]["after_um2"],
                    figures[name]["rects"],
                    figures[name]["removed_on_metal_um2"],
                )
            )
        with open(os.path.join(self.step_dir, "sram_obs.json"), "w", encoding="utf-8") as f:
            json.dump(cuts, f)
        with open(os.path.join(self.step_dir, "sram_obs_figures.json"), "w", encoding="utf-8") as f:
            json.dump(figures, f, indent=1)
        bad = [n for n, f in figures.items() if f["removed_on_metal_um2"] != 0]
        if bad:
            self.err("the cut would remove obstruction over GDS metal in %s" % ", ".join(bad))
            raise RuntimeError("Project.SramPsmView: obstruction over metal in %s" % ", ".join(bad))
        return super().run(state_in, **kwargs)


@Step.factory.register()
class SramPsmRestore(OdbpyStep):
    id = "Project.SramPsmRestore"
    name = "IHP SRAM instances back on their PDK masters"

    def get_script_path(self):
        return SCRIPT

    def get_command(self):
        return super().get_command() + ["--mode", "restore"]
