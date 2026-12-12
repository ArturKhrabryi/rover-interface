"""Bake the supplied GLB into the resource read by rover_model.cpp."""

import argparse
from pathlib import Path
import struct
import sys
import tempfile

import bpy
import numpy as np


# Blender's front is -Y for this asset. The simulator uses Y up and -Z front.
TO_ROVER = np.array([[-1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])
WHEEL_MESH = "Wheels_objs"
SUSPENSION_MESH = "suspension"
ROCKER_TRANSFORM = 7
BOGIE_TRANSFORM = 9
KNUCKLE_TRANSFORM = 11
STEERING_AXIS_X = 1.062


def deploy_mast(scene):
    tracks = (("Cylinder", "CylinderAction"), ("top", "topAction"),
              ("Cylinder.002", "Cylinder.002Action"))
    for name, track in tracks:
        animation = scene.objects[name].animation_data
        animation.action = animation.nla_tracks[track].strips[0].action
    scene.frame_set(round(3 * scene.render.fps / scene.render.fps_base))


def positions(obj, mesh):
    local = np.empty((len(mesh.vertices), 3), dtype=np.float32)
    mesh.vertices.foreach_get("co", local.ravel())
    transform = TO_ROVER @ np.array(obj.matrix_world)
    return local @ transform[:3, :3].T + transform[:3, 3], transform[:3, :3]


def chassis_geometry(scene, depsgraph):
    wheels = scene.objects[WHEEL_MESH].evaluated_get(depsgraph)
    points, _ = positions(wheels, wheels.data)
    ground = points[:, 1].min()
    contacts = points[points[:, 1] < ground + 0.012]
    contacts = contacts[contacts[:, 2].argsort()]
    gaps = np.flatnonzero(np.diff(contacts[:, 2]) > 0.25) + 1
    axles = np.split(contacts, gaps)
    if len(axles) != 3:
        raise ValueError("Expected three wheel axles in Wheels_objs")
    wheel_layout = []
    for axle in axles:
        if axle[:, 0].min() >= 0 or axle[:, 0].max() <= 0:
            raise ValueError("An axle is missing one side of the wheel geometry")
        half_track = (np.abs(axle[:, 0]).min() + np.abs(axle[:, 0]).max()) * 0.5
        local_z = (axle[:, 2].min() + axle[:, 2].max()) * 0.5
        wheel_layout.append((half_track, local_z))

    navcams = scene.objects["NavCams"].evaluated_get(depsgraph)
    points, _ = positions(navcams, navcams.data)
    lens_vertices = {vertex for face in navcams.data.polygons
                     if navcams.material_slots[face.material_index].material.name == "glass lens"
                     for vertex in face.vertices}
    lens = points[sorted(lens_vertices)]
    pair_center = (TO_ROVER @ np.array(navcams.matrix_world))[0, 3]
    right_lens = lens[lens[:, 0] > pair_center]
    low, high = right_lens.min(axis=0), right_lens.max(axis=0)
    eye = (low + high) * 0.5
    eye[1] -= ground
    eye[2] = low[2] - 0.07
    return ground, eye, np.asarray(wheel_layout)


def chassis_camera(scene, depsgraph, ground, names, direction):
    cameras = [scene.objects[name].evaluated_get(depsgraph) for name in names]
    eye = (TO_ROVER @ np.array(cameras[0].matrix_world))[:3, 3].copy()
    eye[1] -= ground
    front_of_housing = max((direction * positions(obj, obj.data)[0][:, 2]).max() for obj in cameras)
    eye[2] = direction * (front_of_housing + 0.07)
    return eye


def split_wheels(obj, points, triangles, slots, axles):
    axle = np.argmin(np.abs(points[:, 2, None] - axles[:, 1]), axis=1)
    wheel = 2 * axle + (points[:, 0] > 0)
    by_triangle = wheel[triangles]
    if np.any(by_triangle != by_triangle[:, :1]):
        raise ValueError(f"{WHEEL_MESH} contains triangles spanning more than one wheel")

    hub_slot = next(i for i, slot in enumerate(obj.material_slots) if slot.material.name == "hub")
    hub_vertices = np.unique(triangles[slots == hub_slot])
    hub_wheels = wheel[hub_vertices]
    geometry = []
    for index in range(len(axles) * 2):
        hub = points[hub_vertices[hub_wheels == index]]
        if not len(hub):
            raise ValueError(f"Wheel {index + 1} has no hub geometry")
        center = (hub.min(axis=0) + hub.max(axis=0)) * 0.5
        tire = points[wheel == index]
        radius = np.linalg.norm(tire[:, 1:] - center[1:], axis=1).max()
        geometry.append((*center, radius))
    return wheel, np.asarray(geometry)


def suspension_pivots(wheels):
    # Centres of the rocker and bogie bearings in the supplied model, measured from the ground.
    rockers = [(-0.80, 0.918, -0.214), (0.80, 0.918, -0.214)]
    bogies = [(-0.92, 0.663, 0.540), (0.92, 0.663, 0.540)]
    knuckles = wheels[[0, 1, 4, 5], :3].copy()
    knuckles[:, 0] = np.copysign(STEERING_AXIS_X, knuckles[:, 0])
    return np.asarray([*rockers, *bogies, *knuckles], dtype="<f4")


def suspension_transforms(points, triangles, axles):
    # The source mesh has separate parts, with split vertices along material and UV seams.
    # Weld the positions for grouping only so all faces of each part share one transform.
    _, welded = np.unique(np.rint(points * 1000), axis=0, return_inverse=True)
    parents = list(range(welded.max() + 1))

    def root(index):
        while parents[index] != index:
            parents[index] = parents[parents[index]]
            index = parents[index]
        return index

    for a, b, c in welded[triangles]:
        parents[root(b)] = parents[root(a)]
        parents[root(c)] = parents[root(a)]

    components = {}
    for index, first in enumerate(welded[triangles[:, 0]]):
        components.setdefault(root(first), []).append(index)

    transforms = np.zeros(len(triangles), dtype=np.int32)
    steering_flanges = set()
    for faces in components.values():
        corners = points[triangles[faces].ravel()]
        low, high = corners.min(axis=0), corners.max(axis=0)
        x, y, z = (low + high) * 0.5
        side = int(x > 0)
        front = abs(z - axles[0, 1]) < 0.18
        rear = abs(z - axles[2, 1]) < 0.18
        # Include the fasteners on the inboard extension of each steering knuckle.
        inboard_hardware = 0.60 < abs(x) < 0.93 and low[1] < 0.67
        # The lower flange joins the upright to the shaft below the motor housing.
        steering_flange = abs(abs(x) - STEERING_AXIS_X) < 0.10 and 0.565 < low[1] and high[1] < 0.66
        if (front or rear) and (low[1] < 0.56 or inboard_hardware or steering_flange):
            knuckle = KNUCKLE_TRANSFORM + 2 * rear + side
            transforms[faces] = knuckle
            if steering_flange:
                steering_flanges.add(knuckle)
        elif abs(x) < 0.70 or y > 1.05:
            # Chassis bearings and the differential above them belong to the body.
            continue
        elif rear or (z > -0.03 and y < 0.73 and (z < 0.33 or abs(x) >= 0.83)):
            transforms[faces] = BOGIE_TRANSFORM + side
        else:
            transforms[faces] = ROCKER_TRANSFORM + side

    if set(transforms) != set(range(ROCKER_TRANSFORM, KNUCKLE_TRANSFORM + 4)) | {0}:
        raise ValueError(f"{SUSPENSION_MESH} is missing one or more suspension parts")
    if steering_flanges != set(range(KNUCKLE_TRANSFORM, KNUCKLE_TRANSFORM + 4)):
        raise ValueError(f"{SUSPENSION_MESH} is missing one or more steering flanges")
    return transforms


def mesh_data(objects, depsgraph, ground, axles):
    vertices = []
    groups = {}
    vertex_count = 0
    degenerate_count = 0
    wheels = None
    low = np.full(3, np.inf)
    high = np.full(3, -np.inf)
    for source in objects:
        obj = source.evaluated_get(depsgraph)
        mesh = obj.to_mesh(preserve_all_data_layers=True, depsgraph=depsgraph)
        try:
            mesh.calc_loop_triangles()
            points, linear = positions(obj, mesh)
            points[:, 1] -= ground
            low = np.minimum(low, points.min(axis=0))
            high = np.maximum(high, points.max(axis=0))
            loop_vertices = np.empty(len(mesh.loops), dtype=np.int32)
            mesh.loops.foreach_get("vertex_index", loop_vertices)
            loops = np.empty((len(mesh.loop_triangles), 3), dtype=np.int32)
            mesh.loop_triangles.foreach_get("loops", loops.ravel())
            triangles = points[loop_vertices[loops]]
            face_normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
            has_area = np.any(face_normals != 0, axis=1)
            degenerate_count += np.count_nonzero(~has_area)
            slots = np.empty(len(loops), dtype=np.int32)
            mesh.loop_triangles.foreach_get("material_index", slots)
            slots = slots[has_area]
            loops = loops[has_area]
            if np.linalg.det(linear) < 0:
                loops = loops[:, [0, 2, 1]]
            if source.name == WHEEL_MESH:
                triangles = loop_vertices[loops]
                wheel, wheels = split_wheels(obj, points, triangles, slots, axles)
                transforms = wheel[triangles[:, 0]] + 1
                points -= wheels[wheel, :3]
            elif source.name == SUSPENSION_MESH:
                transforms = suspension_transforms(points, loop_vertices[loops], axles)
            else:
                transforms = np.zeros(len(loops), dtype=np.int32)
            used_loops, triangle_corners = np.unique(loops.ravel(), return_inverse=True)

            normals = np.empty((len(mesh.loops), 3), dtype=np.float32)
            mesh.corner_normals.foreach_get("vector", normals.ravel())
            normals = normals[used_loops] @ np.linalg.inv(linear)
            lengths = np.linalg.norm(normals, axis=1, keepdims=True)
            if np.any(lengths == 0):
                raise ValueError(f"{source.name} has a missing normal on a visible triangle")
            normals /= lengths
            uv = np.zeros((len(mesh.loops), 2), dtype=np.float32)
            if mesh.uv_layers:
                mesh.uv_layers[0].data.foreach_get("uv", uv.ravel())

            corners = np.column_stack((points[loop_vertices[used_loops]], normals, uv[used_loops])).astype("<f4")
            packed, remap = np.unique(corners, axis=0, return_inverse=True)
            if not np.all(np.isfinite(packed)):
                raise ValueError(f"{source.name} has non-finite vertex data")
            indices = (remap[triangle_corners].reshape(-1, 3) + vertex_count).astype("<u4")
            for transform, slot in np.unique(np.column_stack((transforms, slots)), axis=0):
                material = obj.material_slots[slot].material
                faces = (transforms == transform) & (slots == slot)
                groups.setdefault((transform, material), []).append(indices[faces])
            vertices.append(packed)
            vertex_count += len(packed)
        finally:
            obj.to_mesh_clear()
    if degenerate_count:
        print(f"Skipped {degenerate_count} zero-area triangles")
    if wheels is None:
        raise ValueError(f"Could not export {WHEEL_MESH}")
    return np.concatenate(vertices), groups, wheels, low, high


def material_properties(material):
    shader = next(node for node in material.node_tree.nodes if node.type == "BSDF_PRINCIPLED")
    base = shader.inputs["Base Color"]
    if not base.is_linked:
        return None, (*base.default_value[:3], shader.inputs["Roughness"].default_value)
    source = base.links[0].from_node
    if source.type != "TEX_IMAGE" or source.image is None or source.inputs["Vector"].is_linked:
        raise ValueError(f"Unsupported base-color input for {material.name}")
    return source.image, (1.0, 1.0, 1.0, shader.inputs["Roughness"].default_value)


def write_texture(output, image):
    if image is None:
        output.write(struct.pack("<2I4B", 1, 1, 255, 255, 255, 255))
        return
    width, height = image.size
    if (image.is_float or image.colorspace_settings.name != "sRGB" or
            not width or not height or width & (width - 1) or height & (height - 1)):
        raise ValueError(f"Expected a power-of-two sRGB image for {image.name}")

    # Blender pixels and UVs both start at the bottom of the image.
    rgba = np.empty((height, width, 4), dtype=np.float32)
    image.pixels.foreach_get(rgba.ravel())
    output.write(struct.pack("<2I", width, height))
    rgb = rgba[:, :, :3]
    rgb[:] = np.where(rgb <= 0.04045, rgb / 12.92, ((rgb + 0.055) / 1.055) ** 2.4)
    while True:
        encoded = rgba.copy()
        rgb = rgba[:, :, :3]
        encoded[:, :, :3] = np.where(rgb <= 0.0031308, 12.92 * rgb, 1.055 * rgb ** (1 / 2.4) - 0.055)
        output.write(np.rint(encoded * 255).clip(0, 255).astype(np.uint8).tobytes())
        height, width = rgba.shape[:2]
        if height == width == 1:
            break
        rows, columns = min(2, height), min(2, width)
        rgba = rgba.reshape(height // rows, rows, width // columns, columns, 4).mean(axis=(1, 3))


def bake(source_path, target_path):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    if bpy.ops.import_scene.gltf(filepath=str(source_path), loglevel=40) != {"FINISHED"}:
        raise RuntimeError(f"Could not import {source_path}")
    scene = bpy.context.scene
    deploy_mast(scene)
    depsgraph = bpy.context.evaluated_depsgraph_get()
    shapes = {bone.custom_shape for obj in scene.objects if obj.type == "ARMATURE"
              for bone in obj.pose.bones}
    objects = sorted((obj for obj in scene.objects
                      if obj.type == "MESH" and not obj.hide_render and obj not in shapes),
                     key=lambda obj: obj.name)
    if not any(obj.name == SUSPENSION_MESH for obj in objects):
        raise ValueError(f"Could not export {SUSPENSION_MESH}")
    ground, eye, axles = chassis_geometry(scene, depsgraph)
    vertices, groups, wheels, low, high = mesh_data(objects, depsgraph, ground, axles)
    front = chassis_camera(scene, depsgraph, ground, ("hazcams_front", "hazcams_front_cover"), -1)
    rear = chassis_camera(scene, depsgraph, ground,
                          ("hazcams_rear", "hazcams_rear_cover_l", "hazcams_rear_cover_r"), 1)
    center = (low + high) * 0.5
    radius = np.linalg.norm((high - low) * 0.5)

    indices = []
    draws = []
    textures = {}
    first_index = 0
    for transform, material in sorted(groups, key=lambda group: (group[0], group[1].name)):
        image, color = material_properties(material)
        texture_index = textures.setdefault(image, len(textures))
        packed = np.concatenate(groups[transform, material])
        indices.append(packed)
        draws.append(struct.pack("<4I4f", first_index, packed.size, texture_index, transform, *color))
        first_index += packed.size

    # ROVER004 adds the rocker, bogie and steering pivots after the camera rig.
    with tempfile.TemporaryDirectory(dir=target_path.parent) as temp_dir:
        temp_path = Path(temp_dir) / target_path.name
        with temp_path.open("wb") as output:
            output.write(struct.pack("<8s4I9f", b"ROVER004", len(vertices), first_index,
                                     len(draws), len(textures), *eye, *axles.ravel()))
            output.write(wheels.astype("<f4").tobytes())
            output.write(struct.pack("<10f", *front, *rear, *center, radius))
            output.write(suspension_pivots(wheels).tobytes())
            output.write(vertices.tobytes())
            for group in indices:
                output.write(group.tobytes())
            output.writelines(draws)
            for image in textures:
                write_texture(output, image)
        temp_path.chmod(source_path.stat().st_mode & 0o666)
        temp_path.replace(target_path)
    print(f"{target_path}: {len(vertices)} vertices, {first_index // 3} triangles, "
          f"{len(wheels)} wheels, {len(draws)} draw ranges and {len(textures)} textures")


if __name__ == "__main__":
    if not bpy.app.background:
        raise RuntimeError("Run the export in Blender background mode")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("target", type=Path)
    arguments = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    source = arguments.source.resolve()
    target = arguments.target.resolve()
    if source == target:
        parser.error("Choose a separate output file")
    bake(source, target)
