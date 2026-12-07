"""AquaTwin: ubah model AutoCAD (DXF) menjadi STL per bagian untuk dashboard 3D.

Pemakaian (dari folder proyek AquaTwin):
    python tools/dxf_ke_stl.py cad/ASDA_AQUATWIN.dxf model3d

Langkah sebelumnya di AutoCAD: buka ASDA_AQUATWIN.dwg, jalankan DXFOUT, simpan ke cad/.
Model AquaTwin tersusun dari 3DFACE (bukan 3DSOLID), jadi STLOUT tidak bisa dipakai.

Bagian dipisah menurut layer, warna (ACI) dan posisi. Hasilnya:
  model3d/<bagian>.stl  : STL biner, satuan mm, sumbu Z ke atas (sama dengan AutoCAD)
  model3d/model.json    : daftar bagian + peran animasinya, jalur aliran selang, titik penanda
Hanya memakai pustaka standar Python (PlatformIO sudah membawa Python).
"""
import colorsys
import heapq
import json
import math
import os
import struct
import sys
from collections import defaultdict


# ---------------------------------------------------------------- baca DXF
def baca_dxf(path):
    teks = open(path, encoding="cp1252", errors="replace").read().splitlines()
    pairs = [(teks[i].strip(), teks[i + 1].rstrip()) for i in range(0, len(teks) - 1, 2)]

    layers, i = {}, 0
    while i < len(pairs):
        if pairs[i] == ("0", "LAYER"):
            rec, i = {}, i + 1
            while i < len(pairs) and pairs[i][0] != "0":
                rec.setdefault(pairs[i][0], pairs[i][1])
                i += 1
            layers[rec.get("2", "?")] = (abs(int(rec.get("62", "7"))), int(rec["420"]) if "420" in rec else None)
            continue
        i += 1

    ents, i = [], next(k for k, p in enumerate(pairs) if p == ("2", "ENTITIES")) + 1
    while i < len(pairs) and pairs[i] != ("0", "ENDSEC"):
        if pairs[i][0] == "0":
            typ, rec, i = pairs[i][1], [], i + 1
            while i < len(pairs) and pairs[i][0] != "0":
                rec.append(pairs[i])
                i += 1
            ents.append((typ, rec))
            continue
        i += 1

    def g(rec, code, default=None):
        return next((v for c, v in rec if c == code), default)

    def kunci(rec):
        lay = g(rec, "8", "0")
        if g(rec, "420") is not None:
            t = int(g(rec, "420"))
            return lay, ("rgb", (t >> 16) & 255, (t >> 8) & 255, t & 255)
        aci = int(g(rec, "62", "256"))
        if 0 < aci < 256:
            return lay, ("aci", aci)
        aci_l, rgb_l = layers.get(lay, (7, None))
        if rgb_l is not None:
            return lay, ("rgb", (rgb_l >> 16) & 255, (rgb_l >> 8) & 255, rgb_l & 255)
        return lay, ("aci", aci_l)

    def titik(rec, a, b, c):
        return (float(g(rec, a, 0)), float(g(rec, b, 0)), float(g(rec, c, 0)))

    muka, k = [], 0
    while k < len(ents):
        typ, rec = ents[k]
        if typ == "3DFACE":
            p = [titik(rec, "1" + s, "2" + s, "3" + s) for s in "0123"]
            muka.append((kunci(rec), [p[0], p[1], p[2]]))
            if p[3] != p[2]:
                muka.append((kunci(rec), [p[0], p[2], p[3]]))
        elif typ == "POLYLINE" and int(g(rec, "70", "0")) & 64:          # polyface mesh
            key, verts, idx = kunci(rec), [], []
            k += 1
            while k < len(ents) and ents[k][0] == "VERTEX":
                vr = ents[k][1]
                vf = int(g(vr, "70", "0"))
                if vf & 128 and not vf & 64:
                    idx.append([abs(int(g(vr, c, "0"))) for c in ("71", "72", "73", "74") if int(g(vr, c, "0"))])
                else:
                    verts.append(titik(vr, "10", "20", "30"))
                k += 1
            for f in idx:
                p = [verts[j - 1] for j in f]
                if len(p) >= 3:
                    muka.append((key, [p[0], p[1], p[2]]))
                if len(p) == 4:
                    muka.append((key, [p[0], p[2], p[3]]))
            continue
        k += 1
    return muka


# ---------------------------------------------------------------- warna ACI
def aci_rgb(n):
    tetap = {1: (255, 0, 0), 2: (255, 255, 0), 3: (0, 255, 0), 4: (0, 255, 255), 5: (0, 0, 255), 6: (255, 0, 255),
             7: (255, 255, 255), 8: (128, 128, 128), 9: (192, 192, 192), 250: (51, 51, 51), 251: (91, 91, 91),
             252: (132, 132, 132), 253: (173, 173, 173), 254: (214, 214, 214), 255: (255, 255, 255)}
    if n in tetap:
        return tetap[n]
    grup, d = divmod(n, 10)
    r, g, b = colorsys.hsv_to_rgb((grup - 1) * 15 / 360.0, 1.0 if d % 2 == 0 else 0.5, [255, 165, 127, 76, 38][d // 2] / 255.0)
    return (round(r * 255), round(g * 255), round(b * 255))


def rgb_dari(col):
    return list(col[1:4]) if col[0] == "rgb" else list(aci_rgb(col[1]))


# ---------------------------------------------------------------- pembagian bagian
# Aturan khusus rancangan ASDA_AQUATWIN. Kelompok yang tidak dikenali tetap ikut sebagai bagian statis.
def klasifikasi(layer, col, tri):
    aci = col[1] if col[0] == "aci" else None
    x = sum(p[0] for p in tri) / 3.0
    if layer == "AIR" and aci in (65, 63):
        return "air_kolam", "Air kolam", "water", 0.75
    if layer == "AIR" and aci == 45:
        return ("air_ember", "Air buangan di ember", "static", 1.0) if x < 0 else ("lumpur_kolam", "Dasar kolam", "static", 1.0)
    if layer == "AIR" and aci == 140:
        return "air_tandon", "Air bersih di tandon", "static", 0.85
    if layer == "TANGKI" and aci == 151:
        return ("kaca_kolam", "Kaca akuarium", "glass", 0.18) if x < 430 else ("tabung_tandon", "Tabung tandon", "glass", 0.28)
    if layer == "TANGKI" and aci == 8:
        return "rangka_kolam", "Rangka akuarium", "static", 1.0
    if layer == "TANGKI" and aci in (252, 253):
        return "ember_buang", "Ember buangan", "static", 1.0
    if layer == "POMPA" and aci == 43:
        return "selang_buang", "Selang buang", "hoseB", 1.0
    if layer == "POMPA" and aci == 131:
        return "selang_isi", "Selang isi", "hoseI", 1.0
    if layer == "POMPA" and aci in (250, 251, 9):
        return ("pompa_buang", "Pompa buang", "pumpB", 1.0) if x < 300 else ("pompa_isi", "Pompa isi", "pumpI", 1.0)
    if layer == "POMPA" and aci == 12:
        return "kabel_pompa", "Kabel pompa", "static", 1.0
    if layer == "SENSOR" and aci == 92:
        return "kabel_sensor", "Kabel sensor", "static", 1.0
    if layer == "SENSOR" and aci == 9:
        return "kepala_sensor", "Kepala sensor kekeruhan", "static", 1.0
    if layer == "SENSOR" and aci in (250, 8):
        return "probe_sensor", "Probe sensor kekeruhan", "static", 1.0
    if layer == "CONTROL_BOX" and aci == 5:
        return "led_status", "LED status", "led", 1.0
    if layer == "CONTROL_BOX" and aci == 250:
        return "kotak_panel", "Kotak panel kontrol", "static", 1.0
    if layer == "CONTROL_BOX" and aci == 254:
        return "tutup_panel", "Tutup panel kontrol", "static", 1.0
    tag = aci if aci is not None else "rgb%02x%02x%02x" % tuple(col[1:4])
    return f"{layer.lower()}_{tag}", f"{layer} warna {tag}", "static", 1.0


# ---------------------------------------------------------------- garis tengah selang
def garis_tengah(tris, ring_hint=None):
    """Garis tengah selang (tabung sapuan) dari jarak geodesik ke salah satu tutup ujung."""
    idx, V, F = {}, [], []
    for t in tris:
        f = []
        for p in t:
            key = (round(p[0], 3), round(p[1], 3), round(p[2], 3))
            if key not in idx:
                idx[key] = len(V)
                V.append(key)
            f.append(idx[key])
        F.append(f)
    adj = defaultdict(set)
    for a, b, c in F:
        adj[a] |= {b, c}
        adj[b] |= {a, c}
        adj[c] |= {a, b}
    urut_deg = sorted(range(len(V)), key=lambda i: -len(adj[i]))
    ujung = urut_deg[:2]                         # pusat tutup ujung (kipas segitiga)
    ring = ring_hint or len(adj[ujung[0]])
    jarak = [math.inf] * len(V)
    jarak[ujung[0]] = 0.0
    h = [(0.0, ujung[0])]
    while h:
        d, u = heapq.heappop(h)
        if d > jarak[u]:
            continue
        for w in adj[u]:
            nd = d + math.dist(V[u], V[w])
            if nd < jarak[w]:
                jarak[w] = nd
                heapq.heappush(h, (nd, w))
    urut = [i for i in sorted(range(len(V)), key=lambda i: jarak[i]) if i not in ujung]
    pusat = []
    for s in range(0, len(urut) - ring + 1, ring):
        grp = [V[i] for i in urut[s:s + ring]]
        pusat.append(tuple(sum(p[j] for p in grp) / len(grp) for j in range(3)))
    jalur = [V[ujung[0]]] + pusat + [V[ujung[1]]]
    jari = sorted(math.dist(V[urut[i]], pusat[i // ring]) for i in range(len(pusat) * ring))[len(pusat) * ring // 2]
    return jalur, jari


def tipiskan(jalur, langkah=2):
    out = jalur[::langkah]
    if out[-1] != jalur[-1]:
        out.append(jalur[-1])
    return [[round(c, 1) for c in p] for p in out]


def kotak(tris):
    xs = [p[0] for t in tris for p in t]
    ys = [p[1] for t in tris for p in t]
    zs = [p[2] for t in tris for p in t]
    return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))


# ---------------------------------------------------------------- tulis
def tulis_stl(path, tris):
    with open(path, "wb") as f:
        f.write(b"AquaTwin STL dari ASDA_AQUATWIN.dxf".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            u = [b[i] - a[i] for i in range(3)]
            v = [c[i] - a[i] for i in range(3)]
            n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
            ln = math.sqrt(sum(x * x for x in n)) or 1.0
            f.write(struct.pack("<12fH", *(x / ln for x in n), *a, *b, *c, 0))


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    dxf = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else "model3d"
    os.makedirs(out, exist_ok=True)

    parts = {}
    for (layer, col), tri in baca_dxf(dxf):
        nama, label, peran, op = klasifikasi(layer, col, tri)
        p = parts.setdefault(nama, {"tris": [], "warna": rgb_dari(col), "label": label, "peran": peran, "opasitas": op})
        p["tris"].append(tri)

    manifest = {"sumber": os.path.basename(dxf), "satuan": "mm", "sumbu_atas": "Z", "bagian": [], "jalur": {}, "penanda": {}}
    # aliran: pompa -> ujung keluar, maka jalur dibalik bila ujung awal lebih dekat ke pompa
    for selang, pompa, kunci_jalur in (("selang_buang", "pompa_buang", "buang"), ("selang_isi", "pompa_isi", "isi")):
        if selang in parts:
            jalur, jari = garis_tengah(parts[selang]["tris"])
            if pompa in parts:
                lo, hi = kotak(parts[pompa]["tris"])
                pc = [(lo[i] + hi[i]) / 2 for i in range(3)]
                if math.dist(jalur[-1], pc) < math.dist(jalur[0], pc):
                    jalur = jalur[::-1]
            manifest["jalur"][kunci_jalur] = {"titik": tipiskan(jalur), "jari": round(jari, 2)}
    if "probe_sensor" in parts:
        lo, hi = kotak([t for t in parts["probe_sensor"]["tris"] if max(p[1] for p in t) < 215])
        manifest["penanda"]["sensor"] = {"pos": [round((lo[0] + hi[0]) / 2, 1), round((lo[1] + hi[1]) / 2, 1), round(lo[2], 1)], "jari": 9}
    if "led_status" in parts:
        lo, hi = kotak(parts["led_status"]["tris"])
        manifest["penanda"]["led"] = {"pos": [round((lo[i] + hi[i]) / 2, 1) for i in range(3)], "jari": 4}

    urutan = {"water": 0, "glass": 9}
    for nama, p in sorted(parts.items(), key=lambda kv: (urutan.get(kv[1]["peran"], 5), kv[0])):
        tulis_stl(os.path.join(out, nama + ".stl"), p["tris"])
        manifest["bagian"].append({"file": nama + ".stl", "label": p["label"], "peran": p["peran"],
                                   "warna": p["warna"], "opasitas": p["opasitas"], "segitiga": len(p["tris"])})
    with open(os.path.join(out, "model.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=1, ensure_ascii=False)
    total = sum(b["segitiga"] for b in manifest["bagian"])
    print(f"Selesai: {len(manifest['bagian'])} bagian, {total} segitiga -> {out}/")
    for b in manifest["bagian"]:
        print(f'  {b["file"]:30s} {b["peran"]:7s} {b["segitiga"]:5d} segitiga  {b["label"]}')


if __name__ == "__main__":
    main()
