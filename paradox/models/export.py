# Выгрузка машины из Blender 4.0 в игру: blender -b models/vector.blend -P models/export.py  →  models/vector.car
# Имя объекта это «деталь.материал». Файл: длина заголовка (u32), JSON [[деталь, материал, вершин]], координаты i16 (0,1 мм), нормали i8. Оси игры: x влево, y вверх, z вперёд
import bpy, json, re, struct, numpy as np
R, HUB = 0.335, (0.79, -1.32, 0.335)
dep = bpy.context.evaluated_depsgraph_get(); out = {}
def add(panel, mat, p, n):
    a = out.setdefault((panel, mat), ([], [])); a[0].append(p); a[1].append(n)
for o in bpy.data.objects:
    if o.type != 'MESH' or o.hide_get() or '.' not in o.name or re.search(r'\.\d{3}$', o.name): continue
    panel, mat = o.name.split('.'); mat = 'glass' if panel == 'glass' else re.sub(r'\d+$', '', mat)
    e = o.evaluated_get(dep); m = e.to_mesh(); m.calc_normals_split(); m.calc_loop_triangles(); nt = len(m.loop_triangles)
    li = np.empty(nt * 3, int); m.loop_triangles.foreach_get('loops', li); vi = np.empty(len(m.loops), int); m.loops.foreach_get('vertex_index', vi)
    co = np.empty(len(m.vertices) * 3); m.vertices.foreach_get('co', co); no = np.empty(len(m.loops) * 3); m.loops.foreach_get('normal', no)
    ev = np.empty(len(m.edges) * 2, int); m.edges.foreach_get('vertices', ev); le = np.empty(len(m.loops), int); m.loops.foreach_get('edge_index', le)
    edge = np.zeros(len(m.vertices), bool); edge[ev.reshape(-1, 2)[np.bincount(le, minlength=len(m.edges)) == 1]] = True
    gap = np.repeat(edge[vi[li]].reshape(-1, 3).any(1), 3) & (panel != 'wheel') # загнутый край детали: тёмная щель, у стекла резинка
    M = np.array(o.matrix_world); p = (co.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3])[vi[li]]; n = no.reshape(-1, 3)[li] @ np.linalg.inv(M[:3, :3])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
    if panel == 'wheel': p = (p - HUB) / R
    p, n = (np.stack([a[:, 0], a[:, 2], -a[:, 1]], 1) for a in (p, n))
    left = np.repeat(p.reshape(-1, 3, 3)[:, :, 0].mean(1) > 0, 3)
    add2 = lambda pn, mt, q: (add(pn, mt, p[q & ~gap], n[q & ~gap]), add('body' if pn == 'glass' else pn, 'trim' if pn == 'glass' else 'dark', p[q & gap], n[q & gap]))
    if panel == 'doorL': add2('doorL', mat, left); add2('doorR', mat, ~left)
    elif mat == 'bl': add2(panel, 'bl', left); add2(panel, 'br', ~left)
    else: add2(panel, mat, left | ~left)
    e.to_mesh_clear()
head = json.dumps([[a, b, sum(map(len, v[0]))] for (a, b), v in out.items()]).encode(); head += b' ' * (-len(head) % 4)
P = np.concatenate([x for v in out.values() for x in v[0]]); N = np.concatenate([x for v in out.values() for x in v[1]])
assert np.abs(P).max() < 3.2 and np.isfinite(N).all()
path = bpy.data.filepath.replace('.blend', '.car')
open(path, 'wb').write(struct.pack('<I', len(head)) + head + np.round(P * 1e4).astype('<i2').tobytes() + np.round(N * 127).astype('i1').tobytes())
print('CAR', path, len(P) // 3, 'треугольников', head.decode())
