"""Headless re-open verification of blender/City.blend (Blender 4.2 LTS).

Usage:
  blender.exe -b --factory-startup --python blender/verify_city.py -- \
      --blend blender/City.blend --json reports/blender_reopen_check.json

Re-opens the saved .blend from disk (not the in-memory build scene), then reports
object counts, material usage, bounds, missing external paths and per-layer object names.
"""
import argparse
import json
import os
import sys

import bpy

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--blend", default=os.path.join(ROOT, "blender", "City.blend"))
    ap.add_argument("--json", default=os.path.join(ROOT, "reports", "blender_reopen_check.json"))
    return ap.parse_args(argv)


def main():
    args = parse_args()
    bpy.ops.wm.open_mainfile(filepath=args.blend)
    sc = bpy.context.scene
    meshes = [o for o in bpy.data.objects if o.type == "MESH"]
    cams = [o for o in bpy.data.objects if o.type == "CAMERA"]
    lights = [o for o in bpy.data.objects if o.type == "LIGHT"]
    names = {o.name for o in bpy.data.objects}
    bld_names = sorted(n for n in names if n.startswith("B") and len(n) == 3 and n[1:].isdigit())
    expected_groups = ["B01", "B36", "Terrain", "River_Saone_WaterPlane", "Roads", "Vegetation_Ground", "Trees",
                       "Gas_Synthetic_Pipes", "Gas_Synthetic_Components", "GRDF_Reference"]
    missing_groups = [n for n in expected_groups if n not in names]

    # bounding box over all meshes (Blender Z-up local metres)
    mn = [1e18, 1e18, 1e18]
    mx = [-1e18, -1e18, -1e18]
    total_verts = 0
    total_polys = 0
    mat_face_counts = {}
    tris = 0
    for o in meshes:
        total_verts += len(o.data.vertices)
        total_polys += len(o.data.polygons)
        for p in o.data.polygons:
            tris += max(1, len(p.vertices) - 2)
            m = o.data.materials[p.material_index] if p.material_index < len(o.data.materials) and o.data.materials[p.material_index] else None
            key = m.name if m else "(none)"
            mat_face_counts[key] = mat_face_counts.get(key, 0) + 1
        for c in o.bound_box:
            w = o.matrix_world @ __import__("mathutils").Vector(c)
            for i in range(3):
                mn[i] = min(mn[i], w[i]); mx[i] = max(mx[i], w[i])

    # window detail polygons (material window_glass) and building heights
    win_faces = mat_face_counts.get("window_glass", 0)
    b_heights = {}
    for o in meshes:
        if o.name in bld_names:
            ys = [(o.matrix_world @ __import__("mathutils").Vector(c)).z for c in o.bound_box]
            b_heights[o.name] = round(max(ys) - min(ys), 2)

    # external resource check
    ext_paths = [p for p in bpy.utils.blend_paths(absolute=True) if p]
    missing_ext = [p for p in ext_paths if not os.path.exists(p)]
    missing_images = [im.name for im in bpy.data.images if im.source == "FILE" and not os.path.exists(bpy.path.abspath(im.filepath))]

    report = {
        "blend": args.blend,
        "blend_bytes": os.path.getsize(args.blend),
        "blender_version": bpy.app.version_string,
        "scene": sc.name,
        "render_engine": sc.render.engine,
        "resolution": [sc.render.resolution_x, sc.render.resolution_y],
        "objects_total": len(bpy.data.objects),
        "mesh_objects": len(meshes),
        "camera_objects": len(cams),
        "camera_names": sorted(o.name for o in cams),
        "light_objects": len(lights),
        "building_objects": len(bld_names),
        "building_names_ok": bld_names == ["B%02d" % i for i in range(1, 37)],
        "missing_expected_objects": missing_groups,
        "materials": sorted(m.name for m in bpy.data.materials if m.users > 0),
        "material_face_counts": mat_face_counts,
        "window_glass_faces": win_faces,
        "total_vertices": total_verts,
        "total_polygons": total_polys,
        "total_triangles_est": tris,
        "bounds_xyz_min": [round(v, 2) for v in mn],
        "bounds_xyz_max": [round(v, 2) for v in mx],
        "bounds_size_m": [round(mx[i] - mn[i], 2) for i in range(3)],
        "building_height_range_m": [min(b_heights.values()), max(b_heights.values())] if b_heights else None,
        "building_B07_height_m": b_heights.get("B07"),
        "external_paths": len(ext_paths),
        "missing_external_paths": missing_ext,
        "missing_images": missing_images,
    }
    report["ok"] = (report["mesh_objects"] >= 40 and report["building_objects"] == 36 and not missing_groups
                    and len(report["materials"]) >= 15 and win_faces > 1000 and not missing_ext and not missing_images)
    os.makedirs(os.path.dirname(args.json), exist_ok=True)
    with open(args.json, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=1)
    print("BLENDER_REOPEN_CHECK", json.dumps({k: report[k] for k in ("ok", "blender_version", "mesh_objects", "building_objects", "materials", "window_glass_faces", "total_polygons", "total_triangles_est", "bounds_size_m", "building_height_range_m", "building_B07_height_m", "missing_external_paths", "missing_images")}, ensure_ascii=False))


if __name__ == "__main__":
    main()
