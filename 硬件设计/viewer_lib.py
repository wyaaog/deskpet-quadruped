# -*- coding: utf-8 -*-
"""Three.js 查看器网格打包（压缩顶点/索引 -> base64）"""
import base64


def pack(mesh, name):
    m = mesh.copy()
    m.merge_vertices()
    v = m.vertices.astype("<f4")
    f = m.faces.astype("<u4")
    if len(v) <= 65535:
        idx = f.astype("<u2")
        dtype = "u16"
    else:
        idx = f.astype("<u4")
        dtype = "u32"
    return dict(name=name, nv=int(len(v)), ni=int(f.size), dtype=dtype,
                pos=base64.b64encode(v.tobytes()).decode(),
                idx=base64.b64encode(idx.tobytes()).decode())
