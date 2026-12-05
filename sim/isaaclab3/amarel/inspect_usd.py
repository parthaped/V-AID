"""Print the converted robot's rigid-body prim paths and joints (run inside the packed env).

    uv run python amarel/inspect_usd.py ~/vaid-work/usd/mevius2

The kit-less MJCF converter nests bodies under <root>/Geometry/<base>/..., so sensor prim paths in
the env configs must follow this listing (contact_forces, height_scanner in mevius2/rough_env_cfg.py).
"""
import sys
from pathlib import Path

from pxr import Usd, UsdPhysics


def main(path: str) -> None:
    p = Path(path)
    if p.is_dir():
        p = p / f"{p.name}.usda"
    stage = Usd.Stage.Open(str(p))
    bodies = [x.GetPath().pathString for x in stage.Traverse() if x.HasAPI(UsdPhysics.RigidBodyAPI)]
    joints = [x.GetName() for x in stage.Traverse() if x.IsA(UsdPhysics.RevoluteJoint)]
    print(f"{len(bodies)} rigid bodies:")
    for b in bodies:
        print("  ", b)
    print(f"{len(joints)} revolute joints: {' '.join(joints)}")


if __name__ == "__main__":
    main(sys.argv[1])
