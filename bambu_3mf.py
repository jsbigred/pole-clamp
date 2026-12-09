"""Writes a Bambu Studio project (3MF) for the H2D. Print settings come from h2d-settings.json next to this file."""
import json
import math
import zipfile
from pathlib import Path

import numpy as np
from manifold3d import Manifold

HERE = Path(__file__).resolve().parent
BED = (350, 320)


def write_project(pl, path, changes={}):
    """Bambu Studio project: one object per part, one sub-part per colour."""
    def xml(m):
        mesh = m.to_mesh()
        v = "".join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in np.asarray(mesh.vert_properties)[:, :3])
        return f"<mesh><vertices>{v}</vertices><triangles>" + "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in np.asarray(mesh.tri_verts)) + "</triangles></mesh>"

    def meta(k, v):
        return f'<metadata key="{k}" value="{v}"/>'
    ns = ('unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
          'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p"')
    cols, oid, k, files, objs, items, conf, plate_conf = math.ceil(math.sqrt(len(pl))), 0, 0, {}, "", "", "", ""
    for i, (plate, parts) in enumerate(pl.items()):
        ox, oy = (i % cols) * BED[0] * 1.2, -(i // cols) * BED[1] * 1.2
        plate_conf += "<plate>" + meta("plater_id", i + 1) + meta("plater_name", plate) + meta("locked", "false")
        for name, part in parts:
            lo, hi = np.min([m.bounding_box()[:3] for m in part.values()], 0), np.max([m.bounding_box()[3:] for m in part.values()], 0)
            mid = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, 0])
            assert lo[0] >= 1 and lo[1] >= 1 and hi[0] <= BED[0] - 1 and hi[1] <= BED[1] - 1, f"{name} is off the plate"
            k += 1
            comp = pconf = mesh = ""
            for c, m in part.items():
                oid += 1
                solid = Manifold.compose([q for q in m.decompose() if q.volume() > 0.005])
                mesh += f'<object id="{oid}" p:UUID="{k:04x}{oid:04x}-81cb-4c03-9d28-80fed5dfa1dc" type="model">{xml(solid.translate(tuple(-mid)))}</object>'
                comp += f'<component p:path="/3D/Objects/object_{k}.model" objectid="{oid}" p:UUID="{k:04x}{oid:04x}-b206-40ff-9872-83e8017abed1" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>'
                pconf += f'<part id="{oid}" subtype="normal_part">' + meta("name", name) + meta("matrix", "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1") + meta("extruder", c) + "</part>"
            oid += 1
            files[f"3D/Objects/object_{k}.model"] = mesh
            objs += f'<object id="{oid}" p:UUID="{oid:08x}-61cb-4c03-9d28-80fed5dfa1dc" type="model"><components>{comp}</components></object>'
            items += f'<item objectid="{oid}" p:UUID="{oid:08x}-b1ec-4553-aec9-835e5b724bb4" transform="1 0 0 0 1 0 0 0 1 {ox + mid[0]:.4f} {oy + mid[1]:.4f} 0" printable="1"/>'
            conf += f'<object id="{oid}">' + meta("name", name) + meta("extruder", min(part)) + pconf + "</object>"
            plate_conf += "<model_instance>" + meta("object_id", oid) + meta("instance_id", 0) + meta("identify_id", 100 + oid) + "</model_instance>"
        plate_conf += "</plate>"
    head = '<?xml version="1.0" encoding="UTF-8"?>'
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", head + '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
                   '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
                   '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        z.writestr("_rels/.rels", head + '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
                   '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        z.writestr("3D/3dmodel.model", f'{head}<model {ns}><metadata name="Application">BambuStudio-02.09.02.62</metadata><metadata name="BambuStudio:3mfVersion">1</metadata>'
                   f'<resources>{objs}</resources><build p:UUID="2c7c17d8-22b5-4d84-8835-1976022ea369">{items}</build></model>')
        z.writestr("3D/_rels/3dmodel.model.rels", head + '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">' + "".join(
            f'<Relationship Target="/{n}" Id="rel-{q}" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>' for q, n in enumerate(files, 1)) + "</Relationships>")
        for n, mesh in files.items():
            z.writestr(n, f'{head}<model {ns}><metadata name="BambuStudio:3mfVersion">1</metadata><resources>{mesh}</resources><build/></model>')
        z.writestr("Metadata/model_settings.config", f"{head}<config>{conf}{plate_conf}</config>")
        cfg = json.loads((HERE / "h2d-settings.json").read_text(encoding="utf-8"))     # H2D, 0.2 mm Standard; Bambu Studio crashes on a project without one
        if changes:
            cfg.update(changes)
            cfg["different_settings_to_system"][0] = ";".join(sorted({*cfg["different_settings_to_system"][0].split(";"), *changes}))
        z.writestr("Metadata/project_settings.config", json.dumps(cfg, indent=4, ensure_ascii=False))
