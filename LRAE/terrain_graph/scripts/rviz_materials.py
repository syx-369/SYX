"""Resolve Gazebo Classic texture scripts for the two RViz replay worlds.

Keep the source assets intact. Export Z-up, metre-scale OBJ files with the
original per-corner UVs so RViz doesn't have to interpret Ogre scripts.
"""
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET
import numpy as np
from build_scene1_reference_candidate import NS, collada_meshes


class Materials:
    def __init__(self):
        self.cache = TemporaryDirectory(prefix="nav3d-")
        self.files = {}

    def asset(self, file):
        if file in self.files:
            return self.files[file]
        folder = Path(self.cache.name) / str(len(self.files))
        folder.mkdir()
        textures = file.parent.parent / "materials/textures"
        obj = folder / (file.stem + ".obj")
        if file.suffix == ".obj":
            obj.write_bytes(file.read_bytes())
            for source in (file.with_suffix(".mtl"), *textures.glob("*.png")):
                (folder / source.name).symlink_to(source)
        else:
            self.convert(file, textures, obj)
        self.files[file] = obj
        return obj

    @staticmethod
    def convert(file, textures, obj):
        root = ET.parse(file)
        geometries = {
            "#" + g.get("id"): g.find("c:mesh", NS)
            for g in root.findall(".//c:library_geometries/c:geometry", NS)
        }
        instances = root.findall(".//c:library_visual_scenes//c:instance_geometry", NS)
        meshes = collada_meshes(file)
        if len(instances) != len(meshes):
            raise ValueError(str(file))
        with obj.open("w") as out, obj.with_suffix(".mtl").open("w") as mtl:
            out.write("mtllib " + obj.stem + ".mtl\n")
            vi = ti = 1
            for instance, (vertices, faces) in zip(instances, meshes):
                geom = geometries[instance.get("url")]
                np.savetxt(out, vertices, fmt="v %.9g %.9g %.9g")
                start = 0
                for tri in geom.findall("c:triangles", NS):
                    inputs = tri.findall("c:input", NS)
                    tex = next(
                        (i for i in inputs if i.get("semantic") == "TEXCOORD"), None
                    )
                    if tex is None:
                        count = int(tri.get("count"))
                        mtl.write(f"newmtl plain{ti}\nKd 0.65 0.58 0.5\n")
                        out.write(f"usemtl plain{ti}\n")
                        np.savetxt(
                            out, faces[start : start + count] + vi, fmt="f %d %d %d"
                        )
                        start += count
                        continue
                    src = next(
                        s
                        for s in geom.findall("c:source", NS)
                        if "#" + s.get("id") == tex.get("source")
                    )
                    stride = int(
                        src.find("c:technique_common/c:accessor", NS).get("stride")
                    )
                    uv = np.fromstring(
                        src.findtext("c:float_array", namespaces=NS), sep=" "
                    ).reshape(-1, stride)[:, :2]
                    np.savetxt(out, uv, fmt="vt %.9g %.9g")
                    width = 1 + max(int(i.get("offset", 0)) for i in inputs)
                    idx = np.fromstring(
                        tri.findtext("c:p", namespaces=NS), sep=" ", dtype=int
                    ).reshape(-1, 3, width)[:, :, int(tex.get("offset", 0))]
                    if file.stem.startswith("map_"):
                        image = textures / "texture.jpg"
                    elif file.stem.endswith("_tree"):
                        part = tri.get("material").lower()
                        image = (
                            next(textures.glob("branch*diffuse.png"))
                            if "branch" in part
                            else textures / "bark_diffuse.png"
                        )
                    else:
                        image = file.parent / root.findtext(
                            ".//c:library_images/c:image/c:init_from", namespaces=NS
                        )
                    if not image.is_file():
                        raise FileNotFoundError(image)
                    if not (obj.parent / image.name).exists():
                        (obj.parent / image.name).symlink_to(image)
                    mtl.write(f"newmtl surface{ti}\nKs 0 0 0\n")
                    # RViz ignores Gazebo's alpha_rejection on foliage cards.
                    if image.name.startswith("branch"):
                        mtl.write("Ka 0.08 0.22 0.10\nKd 0.16 0.41 0.20\n")
                    else:
                        mtl.write(
                            f"Ka 0.65 0.65 0.65\nKd 0.85 0.85 0.85\nmap_Kd {image.name}\n"
                        )
                    out.write(f"usemtl surface{ti}\n")
                    pairs = np.stack(
                        (faces[start : start + len(idx)] + vi, idx + ti), axis=2
                    )
                    np.savetxt(out, pairs.reshape(-1, 6), fmt="f %d/%d %d/%d %d/%d")
                    ti += len(uv)
                    start += len(idx)
                vi += len(vertices)
