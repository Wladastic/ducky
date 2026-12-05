"""part(name): one part of assembly/mf90.glb in the assembly frame (mm), without electronics_space.py's printout."""
import trimesh

_scene = None


def part(name):
    global _scene
    if _scene is None:
        _scene = trimesh.load(__import__("pathlib").Path(__file__).parent / "assembly/mf90.glb")
    T, g = _scene.graph[name]
    return _scene.geometry[g].copy().apply_transform(T).apply_scale(1000)
