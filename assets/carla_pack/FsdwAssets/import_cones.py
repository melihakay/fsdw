"""Headless import of the FSG-2026 cones into the FsdwAssets content pack.

Runs inside UnrealEditor-Cmd:
  UnrealEditor-Cmd CarlaUnreal.uproject -run=pythonscript \
      -script=/build/fsdw_pack/import_cones.py -EnablePlugins=FsdwAssets -NullRHI -unattended

print()/unreal.log() do not reach the commandlet log, so results go to RESULT_FILE.
"""
import json
import os
import traceback

import unreal

SRC_DIR = os.environ.get("FSDW_CONE_SRC", "/build/fsdw_pack/obj_cm")
DEST = "/FsdwAssets/Static/Static"  # Static/<Label>/ -> semantic label "Static"
RESULT_FILE = "/build/fsdw_pack/import_result.json"
CONES = [
    "fsg_cone_blue",
    "fsg_cone_yellow",
    "fsg_cone_orange_small",
    "fsg_cone_orange_large",
    "fsg_formula_car",
    "fsg_tire_barrier",
    "fsg_timing_gantry",
    "fsg_pit_tent",
    "fsg_asphalt_pad",
    "fsg_grass_apron",
]

# Bind CARLA 1.0's native UE 5.8 weather-reactive PBR materials (M_RoadMaster + MF_PuddlesAndWetness)
# onto ground meshes so WetFSG / RainFSG produce glossy rain puddles, ripples, and specular glare.
WEATHER_MATERIAL_OVERRIDES = {
    "fsg_asphalt_pad": "/Game/Carla/Static/GenericMaterials/Roads/MI_Road_Asphalt_B.MI_Road_Asphalt_B",
    "fsg_grass_apron": "/Game/Carla/Static/GenericMaterials/Ground/MI_Grass_Park.MI_Grass_Park",
}

result = {"imported": {}, "errors": []}
try:
    unreal.AssetRegistryHelpers.get_asset_registry().scan_paths_synchronous(["/FsdwAssets"], True)
    tasks = []
    for name in CONES:
        t = unreal.AssetImportTask()
        t.filename = os.path.join(SRC_DIR, name + ".obj")
        t.destination_path = DEST
        t.destination_name = name
        t.automated = True
        t.replace_existing = True
        t.save = True
        tasks.append(t)
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks(tasks)

    for name, t in zip(CONES, tasks):
        paths = [str(p) for p in t.imported_object_paths]
        mesh_path = next((p for p in paths if p.split(".")[-1] == name), None)
        mesh = unreal.load_object(None, mesh_path) if mesh_path else None
        if not isinstance(mesh, unreal.StaticMesh):
            mesh = next((unreal.load_object(None, p) for p in paths
                         if isinstance(unreal.load_object(None, p), unreal.StaticMesh)), None)
        if mesh is None:
            result["errors"].append(f"{name}: no StaticMesh among {paths}")
            continue
        mat_override_path = WEATHER_MATERIAL_OVERRIDES.get(name)
        if mat_override_path:
            mat_asset = unreal.load_object(None, mat_override_path)
            if mat_asset is not None:
                mesh.set_material(0, mat_asset)
            else:
                result["errors"].append(f"{name}: failed to load material override {mat_override_path}")
        # Keep the importer's own collision; only report it (editing it fails in commandlets).
        lib = unreal.EditorStaticMeshLibrary
        collision = lib.get_simple_collision_count(mesh)
        unreal.EditorAssetLibrary.save_loaded_asset(mesh)
        box = mesh.get_bounding_box()
        mn, mx = box.min, box.max
        result["imported"][name] = {
            "mesh": mesh.get_path_name(),
            "all_paths": paths,
            "bounds_cm": {"min": [mn.x, mn.y, mn.z], "max": [mx.x, mx.y, mx.z]},
            "size_cm": [mx.x - mn.x, mx.y - mn.y, mx.z - mn.z],
            "simple_collision_count": collision,
            "collision_complexity": str(mesh.get_editor_property("body_setup").get_editor_property("collision_trace_flag")) if mesh.get_editor_property("body_setup") else None,
            "materials": [str(m.material_interface.get_path_name()) if m.material_interface else None
                          for m in mesh.static_materials],
        }
except Exception:
    result["errors"].append(traceback.format_exc())

with open(RESULT_FILE, "w") as f:
    json.dump(result, f, indent=2)
