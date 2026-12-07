# Widen Leader_Base with side flanges and add countersunk screw holes.
import numpy as np, trimesh
from trimesh.creation import box, cylinder
EXT = 12.0          # mm added on each side (Y)
T = 4.0             # flange thickness = original plate thickness
HOLE_D = 3.4        # M3 clearance
CSK_D = 6.5         # countersink top diameter
HOLE_X = [-60.0, -23.5, 14.0]
m = trimesh.load('orig.stl')
(x0, y0, z0), (x1, y1, _) = m.bounds
R = 3.0
L, W = x1 - x0, (y1 - y0) + 2 * EXT
# rounded rectangle plate spanning full new width
core = [box([L - 2*R, W, T]), box([L, W - 2*R, T])]
corners = [cylinder(R, T, sections=64).apply_translation([sx*(L/2-R), sy*(W/2-R), 0]) for sx in (-1,1) for sy in (-1,1)]
plate = trimesh.boolean.union(core + corners, engine='manifold')
plate = trimesh.boolean.difference([plate, box([L+2, 2*(y1-0.5), T+2])], engine='manifold')
plate.apply_translation([(x0+x1)/2, 0, z0 + T/2])
out = trimesh.boolean.union([m, plate], engine='manifold')
cut = []
yh = y1 + EXT/2
for x in HOLE_X:
    for y in (-yh, yh):
        cut.append(cylinder(HOLE_D/2, T*3, sections=48).apply_translation([x, y, z0 + T/2]))
        # 90° countersink cone, opening on top face
        h = (CSK_D - HOLE_D)/2
        cone = trimesh.creation.cone(CSK_D/2 + 0.5, h + 0.5, sections=48)
        cone.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1,0,0]))
        cone.apply_translation([x, y, z0 + T + 0.5])
        cut.append(cone)
out = trimesh.boolean.difference([out] + cut, engine='manifold')
print(out.bounds, out.is_watertight, out.volume, m.volume)
out.export('Leader_Base.stl')
