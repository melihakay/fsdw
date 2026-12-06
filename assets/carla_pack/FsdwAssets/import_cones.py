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
    "fsg_cone_stack_blue",
    "fsg_cone_stack_yellow",
    "fsg_cone_stack_orange",
    "fsg_formula_car",
    "fsg_formula_chassis",
    "fsg_formula_wheel_l",
    "fsg_formula_wheel_r",
    "fsg_tire_barrier",
    "fsg_timing_gantry",
    "fsg_timing_tripod",
    "fsg_pit_tent",
    "fsg_pit_wall",
    "fsg_led_board",
    "fsg_tecpro_barrier",
    "fsg_heras_fence",
    "fsg_hay_bale",
    "fsg_grandstand",
    "fsg_container_blue",
    "fsg_container_orange",
    "fsg_floodlight_mast",
    "fsg_chalk_line_2m",
    "fsg_chalk_line_4m",
    "fsg_chalk_line_05m",
    "fsg_chalk_timing_4m",
    "fsg_chalk_keepout_box",
    "fsg_mark_skid",
    "fsg_mark_tar_seam",
    "fsg_mark_asphalt_patch",
    "fsg_mark_legacy_line",
    "fsg_mark_drain_grate",
    "fsg_asphalt_pad",
    "fsg_grass_apron",
]

# Bind CARLA 1.0's native UE 5.8 weather-reactive PBR materials (M_RoadMaster + MF_PuddlesAndWetness)
# onto ground meshes so WetFSG / RainFSG produce glossy rain puddles, ripples, and specular glare.
WEATHER_MATERIAL_OVERRIDES = {
    "fsg_asphalt_pad": "/Game/Carla/Static/GenericMaterials/Roads/MI_Road_Asphalt_B.MI_Road_Asphalt_B",
    "fsg_grass_apron": "/Game/Carla/Static/GenericMaterials/Ground/MI_Grass_Park.MI_Grass_Park",
}

def _build_formula_car_pbr_material(src_dir, dest_path, errors):
    """Import Albedo, Normal, and ORM textures and wire a true UE 5.8 PBR Material."""
    tex_specs = [
        ("tex_fsg_formula_car_albedo", "tex_fsg_formula_car_albedo.png", True, False),
        ("tex_fsg_formula_car_normal", "tex_fsg_formula_car_normal.png", False, True),
        ("tex_fsg_formula_car_orm", "tex_fsg_formula_car_orm.png", False, False),
    ]
    tasks = []
    for asset_name, fname, _srgb, _is_norm in tex_specs:
        fpath = os.path.join(src_dir, fname)
        if not os.path.exists(fpath):
            errors.append(f"Missing PBR texture: {fpath}")
            return None
        t = unreal.AssetImportTask()
        t.filename = fpath
        t.destination_path = dest_path
        t.destination_name = asset_name
        t.automated = True
        t.replace_existing = True
        t.save = True
        tasks.append(t)
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks(tasks)

    loaded = {}
    for (asset_name, _fname, srgb, is_norm), t in zip(tex_specs, tasks):
        tex = unreal.load_object(None, f"{dest_path}/{asset_name}.{asset_name}")
        if tex is None and t.imported_object_paths:
            tex = unreal.load_object(None, str(t.imported_object_paths[0]))
        if tex is None:
            errors.append(f"Failed to load imported PBR texture: {asset_name}")
            return None
        tex.set_editor_property("srgb", srgb)
        if is_norm:
            tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_NORMALMAP)
        else:
            tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_DEFAULT)
        unreal.EditorAssetLibrary.save_loaded_asset(tex)
        loaded[asset_name] = tex

    mat_name = "M_FsgFormulaCarPBR"
    mat_full = f"{dest_path}/{mat_name}"
    if unreal.EditorAssetLibrary.does_asset_exist(mat_full):
        unreal.EditorAssetLibrary.delete_asset(mat_full)
    asset_tools = unreal.AssetToolsHelpers.get_asset_tools()
    mat = asset_tools.create_asset(mat_name, dest_path, unreal.Material, unreal.MaterialFactoryNew())
    if mat is None:
        errors.append("Failed to create M_FsgFormulaCarPBR")
        return None

    mel = unreal.MaterialEditingLibrary

    # Albedo -> BaseColor
    n_alb = mel.create_material_expression(mat, unreal.MaterialExpressionTextureSample, -420, -240)
    n_alb.texture = loaded["tex_fsg_formula_car_albedo"]
    n_alb.sampler_type = unreal.MaterialSamplerType.SAMPLERTYPE_COLOR
    mel.connect_material_property(n_alb, "RGB", unreal.MaterialProperty.MP_BASE_COLOR)

    # Normal -> Normal
    n_nrm = mel.create_material_expression(mat, unreal.MaterialExpressionTextureSample, -420, 40)
    n_nrm.texture = loaded["tex_fsg_formula_car_normal"]
    n_nrm.sampler_type = unreal.MaterialSamplerType.SAMPLERTYPE_NORMAL
    mel.connect_material_property(n_nrm, "RGB", unreal.MaterialProperty.MP_NORMAL)

    # ORM (R=AO, G=Roughness, B=Metallic)
    n_orm = mel.create_material_expression(mat, unreal.MaterialExpressionTextureSample, -420, 320)
    n_orm.texture = loaded["tex_fsg_formula_car_orm"]
    n_orm.sampler_type = unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR
    mel.connect_material_property(n_orm, "R", unreal.MaterialProperty.MP_AMBIENT_OCCLUSION)
    mel.connect_material_property(n_orm, "G", unreal.MaterialProperty.MP_ROUGHNESS)
    mel.connect_material_property(n_orm, "B", unreal.MaterialProperty.MP_METALLIC)

    mel.recompile_material(mat)
    unreal.EditorAssetLibrary.save_loaded_asset(mat)
    return mat


result = {"imported": {}, "errors": []}
try:
    unreal.AssetRegistryHelpers.get_asset_registry().scan_paths_synchronous(["/FsdwAssets"], True)
    formula_car_pbr_mat = _build_formula_car_pbr_material(SRC_DIR, DEST, result["errors"])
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
        if name in ("fsg_formula_car", "fsg_formula_chassis", "fsg_formula_wheel_l", "fsg_formula_wheel_r") and formula_car_pbr_mat is not None:
            mesh.set_material(0, formula_car_pbr_mat)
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
