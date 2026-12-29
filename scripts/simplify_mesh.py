#!/usr/bin/env python3
"""색이 텍스처로 칠해진 COLLADA 메시의 면 수를 허용 오차 안에서 줄인다. numpy만 쓴다.

이웃한 두 꼭짓점을 하나로 합치기를 되풀이한다(quadric error metric, Garland와 Heckbert 1997).
합쳐도 원래 면들이 이루는 평면에서 허용 오차보다 멀어지지 않을 때만 합친다. 남는 꼭짓점은 모두 원본의 꼭짓점이다.
열린 가장자리와 색 경계는 그 선을 따라서만 합치고, 외곽 치수를 정하는 꼭짓점은 움직이지 않는다.
면마다 가장 가까운 대표 색 하나를 주고, 텍스처에서 그 색으로 칠해진 한 점을 가리키게 한다.
"""

import argparse
from collections import Counter, defaultdict
import heapq
from pathlib import Path
import re
import struct
from xml.etree import ElementTree as ET
import zlib

import numpy as np

COLLADA = "{http://www.collada.org/2005/11/COLLADASchema}"
COLORS = 5  # 대표 색의 수. 나머지는 경계에서 섞인 색이다.


def read_png(path):
    """8비트 RGB 또는 RGBA PNG를 (높이, 너비, 3) 배열로 읽는다."""
    data = path.read_bytes()
    position, packed = 8, b""
    while position < len(data):
        size, = struct.unpack_from(">I", data, position)
        kind, body = data[position+4:position+8], data[position+8:position+8+size]
        if kind == b"IHDR":
            width, height, depth, color, _, _, interlace = struct.unpack(">IIBBBBB", body)
        elif kind == b"IDAT":
            packed += body
        position += 12+size
    if depth != 8 or color not in (2, 6) or interlace:
        raise ValueError(f"{path}: unsupported PNG")
    channels = 3 if color == 2 else 4
    stride = width*channels
    raw, rows, previous = zlib.decompress(packed), [], bytearray(stride)
    for y in range(height):
        begin = y*(stride+1)
        method, row = raw[begin], bytearray(raw[begin+1:begin+1+stride])
        for x in range(stride) if method else ():
            left = row[x-channels] if x >= channels else 0
            up = previous[x]
            corner = previous[x-channels] if x >= channels else 0
            if method == 1:
                guess = left
            elif method == 2:
                guess = up
            elif method == 3:
                guess = (left+up)//2
            else:
                p = left+up-corner
                a, b, c = abs(p-left), abs(p-up), abs(p-corner)
                guess = left if a <= b and a <= c else up if b <= c else corner
            row[x] = (row[x]+guess) & 255
        rows.append(bytes(row))
        previous = row
    return np.frombuffer(b"".join(rows), np.uint8).reshape(height, width, channels)[..., :3].astype(int)


class Mesh:
    """COLLADA 파일의 하나뿐인 삼각형 메시. 길이는 mm로 다룬다."""

    def __init__(self, path):
        root = ET.parse(path).getroot()
        triangles, = root.iter(COLLADA+"triangles")
        semantics = [node.get("semantic") for node in triangles.findall(COLLADA+"input")]
        if semantics != ["VERTEX", "NORMAL", "TEXCOORD"] or float(root.find(f"{COLLADA}asset/{COLLADA}unit").get("meter")) != 1:
            raise ValueError(f"{path}: unexpected layout")
        arrays = [np.array(node.text.split(), float) for node in root.iter(COLLADA+"float_array")]
        self.points, self.normals, self.uv = arrays[0].reshape(-1, 3)*1000, arrays[1].reshape(-1, 3), arrays[2].reshape(-1, 2)
        index = np.array(triangles.find(COLLADA+"p").text.split(), int).reshape(-1, 3, 3)
        self.faces, self.face_normals, self.face_uv = index[..., 0], index[..., 1], index[..., 2]


def face_colors(mesh, image):
    """면의 가운데 색에 가장 가까운 대표 색 번호와, 대표 색마다 텍스처 좌표를 돌려준다."""
    height, width, _ = image.shape

    def pick(uv):
        x = np.clip((uv[..., 0]*width).astype(int), 0, width-1)
        return image[np.clip(((1-uv[..., 1])*height).astype(int), 0, height-1), x]

    centers = pick(mesh.uv[mesh.face_uv].mean(1))
    ranking = Counter(map(tuple, centers.tolist())).most_common()
    colors = np.array(sorted((color for color, _ in ranking[:COLORS])))
    labels = np.abs(centers[:, None]-colors[None]).sum(2).argmin(1)
    spots = []
    for color in colors:
        same = (image == color).all(2)
        # 둘레까지 같은 색인 점을 골라 텍스처를 보간해도 색이 섞이지 않게 한다.
        for margin in range(8, -1, -1):
            block = same.copy()
            for axis in (0, 1):
                for shift in range(-margin, margin+1):
                    block &= np.roll(same, shift, axis)
            block[:margin], block[height-margin:], block[:, :margin], block[:, width-margin:] = (False,)*4
            found = np.argwhere(block)
            if len(found):
                y, x = found[0]
                spots.append(((x+0.5)/width, 1-(y+0.5)/height))
                break
    return labels, colors, spots


def cross(a, b):
    return a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]


def sub(a, b):
    return a[0]-b[0], a[1]-b[1], a[2]-b[2]


def dot(a, b):
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]


def unit(a):
    size = dot(a, a)**0.5
    return (a[0]/size, a[1]/size, a[2]/size) if size > 1e-12 else None


def quadric(normal, point):
    a, b, c = normal
    d = -dot(normal, point)
    return a*a, a*b, a*c, a*d, b*b, b*c, b*d, c*c, c*d, d*d


def error(q, p):
    x, y, z = p
    return (q[0]*x*x+2*q[1]*x*y+2*q[2]*x*z+2*q[3]*x+q[4]*y*y+2*q[5]*y*z+2*q[6]*y+q[7]*z*z+2*q[8]*z+q[9])


def simplify(mesh, labels, tolerance):
    """(남은 면의 꼭짓점 번호, 면의 색 번호)를 돌려준다. tolerance는 mm다."""
    points = [tuple(p) for p in mesh.points.tolist()]
    faces = [tuple(f) for f in mesh.faces.tolist()]
    labels = labels.tolist()
    around = defaultdict(set)
    edges = defaultdict(list)
    quadrics = [(0.0,)*10 for _ in points]

    def add(vertex, q):
        quadrics[vertex] = tuple(map(float.__add__, quadrics[vertex], q))

    normals = []
    for number, (a, b, c) in enumerate(faces):
        normal = unit(cross(sub(points[b], points[a]), sub(points[c], points[a])))
        normals.append(normal)
        for vertex in (a, b, c):
            around[vertex].add(number)
            if normal:
                add(vertex, quadric(normal, points[a]))
        for edge in ((a, b), (b, c), (c, a)):
            edges[min(edge), max(edge)].append(number)
    border = defaultdict(set)
    for (a, b), owners in edges.items():
        if len(owners) == 2 and labels[owners[0]] == labels[owners[1]]:
            continue
        border[a].add(b)
        border[b].add(a)
        for owner in owners:
            side = normals[owner] and unit(cross(sub(points[b], points[a]), normals[owner]))
            if side:
                add(a, quadric(side, points[a]))
                add(b, quadric(side, points[a]))
    locked = {int(pick(mesh.points[:, axis])) for axis in range(3) for pick in (np.argmin, np.argmax)}
    limit = tolerance**2
    version = [0]*len(points)
    heap = []

    def offer(a, b):
        for source, target in ((a, b), (b, a)):
            if source in locked:
                continue
            ends = border.get(source)
            if ends and (target not in ends or len(ends) != 2):
                continue
            cost = error(tuple(map(float.__add__, quadrics[source], quadrics[target])), points[target])
            if cost <= limit:
                heapq.heappush(heap, (max(cost, 0.0), source, target, version[source], version[target]))

    def neighbours(vertex):
        return {other for number in around[vertex] for other in faces[number]} - {vertex}

    for a, b in edges:
        offer(a, b)
    while heap:
        _, source, target, first, second = heapq.heappop(heap)
        if version[source] != first or version[target] != second:
            continue
        shared = around[source] & around[target]
        common = neighbours(source) & neighbours(target)
        if len(common) != len(shared):
            continue  # 합치면 면이 겹치거나 붙는다.
        moved, good = {}, True
        for number in around[source]-shared:
            new = tuple(target if vertex == source else vertex for vertex in faces[number])
            a, b, c = (points[vertex] for vertex in new)
            normal = unit(cross(sub(b, a), sub(c, a)))
            if normal is None or normals[number] and dot(normal, normals[number]) < 0.5:
                good = False  # 면이 뒤집히거나 크게 꺾인다.
                break
            moved[number] = new, normal
        if not good:
            continue
        for number in shared:
            for vertex in faces[number]:
                around[vertex].discard(number)
            faces[number] = None
        for number, (new, normal) in moved.items():
            faces[number], normals[number] = new, normal
            around[target].add(number)
        around.pop(source)
        add(target, quadrics[source])
        for other in border.pop(source, ()):
            border[other].discard(source)
            if other != target:
                border[other].add(target)
                border[target].add(other)
        version[source] += 1
        version[target] += 1
        for other in neighbours(target):
            offer(target, other)
    kept = [number for number, face in enumerate(faces) if face]
    return np.array([faces[number] for number in kept]), np.array([labels[number] for number in kept])


def corner_normals(mesh, faces):
    """남은 꼭짓점마다 원본에 있던 법선 가운데 새 면의 방향과 가장 가까운 것을 고른다."""
    choices = defaultdict(set)
    for vertices, normals in zip(mesh.faces.tolist(), mesh.face_normals.tolist()):
        for vertex, normal in zip(vertices, normals):
            choices[vertex].add(normal)
    corners = mesh.points[faces]
    directions = np.cross(corners[:, 1]-corners[:, 0], corners[:, 2]-corners[:, 0])
    vectors = mesh.normals.tolist()
    return np.array([[max(sorted(choices[vertex]), key=lambda n: dot(vectors[n], direction)) for vertex in face]
                     for face, direction in zip(faces.tolist(), directions.tolist())])


def write(source, destination, mesh, faces, labels, spots, note):
    """원본 파일에서 배열과 면 목록만 바꿔 쓴다. 재질, 텍스처, 좌표 변환은 원본 글자 그대로 남는다."""
    vertex_ids, vertices = np.unique(faces, return_inverse=True)
    normals = corner_normals(mesh, faces)
    normal_ids, normals = np.unique(normals, return_inverse=True)
    index = np.stack([vertices.reshape(-1), normals.reshape(-1), np.repeat(labels, 3)], 1).reshape(-1)
    arrays = iter((mesh.points[vertex_ids]/1000, mesh.normals[normal_ids], np.array(spots)))
    text = source.read_text()

    def replace(match):
        values = next(arrays)
        body = " ".join(f"{value:.7g}" for value in values.reshape(-1))
        head = re.sub(r'count="\d+"', f'count="{values.size}"', match[1])
        tail = re.sub(r'(<accessor [^>]*count=")\d+', rf"\g<1>{len(values)}", match[3])
        return head + body + match[2] + tail

    text, count = re.subn(r"(<float_array [^>]*>)[^<]*(</float_array>)(\s*<technique_common>\s*<accessor [^>]*>)", replace, text)
    text, lists = re.subn(r'(<triangles [^>]*count=")\d+("[^>]*>.*?<p>)[^<]*(</p>)',
                          lambda m: f"{m[1]}{len(faces)}{m[2]}{' '.join(map(str, index.tolist()))}{m[3]}", text, flags=re.DOTALL)
    if (count, lists) != (3, 1):
        raise ValueError(f"{source}: unexpected layout")
    head, _, body = text.partition("?>")
    destination.write_text(f"{head}?>\n<!-- {note} -->{body}")


def samples(points, faces, count, seed):
    """면 넓이에 비례해 표면의 점을 고른다."""
    corners = points[faces]
    area = np.linalg.norm(np.cross(corners[:, 1]-corners[:, 0], corners[:, 2]-corners[:, 0]), axis=1)
    random = np.random.default_rng(seed)
    chosen = corners[random.choice(len(faces), count, p=area/area.sum())]
    a, b = random.random((2, count, 1))
    flip = a+b > 1
    a, b = np.where(flip, 1-a, a), np.where(flip, 1-b, b)
    return chosen[:, 0]+a*(chosen[:, 1]-chosen[:, 0])+b*(chosen[:, 2]-chosen[:, 0])


def point_triangle(p, a, b, c):
    """점과 삼각형 사이의 거리(짝지은 배열)."""
    def segment(u, v):
        w = v-u
        t = np.clip(((p-u)*w).sum(1)/np.maximum((w*w).sum(1), 1e-30), 0, 1)
        return np.linalg.norm(p-u-t[:, None]*w, axis=1)

    normal = np.cross(b-a, c-a)
    size = np.linalg.norm(normal, axis=1)
    normal = normal/np.maximum(size, 1e-30)[:, None]
    height = ((p-a)*normal).sum(1)
    foot = p-height[:, None]*normal
    inside = size > 1e-20
    for u, v in ((a, b), (b, c), (c, a)):
        inside &= (np.cross(v-u, foot-u)*normal).sum(1) >= 0
    return np.where(inside, np.abs(height), np.minimum(np.minimum(segment(a, b), segment(b, c)), segment(c, a)))


def distances(sample, points, faces, reach=1.0):
    """점마다 가장 가까운 면까지의 거리(mm). reach보다 멀면 reach로 적는다."""
    origin = np.minimum(points.min(0), sample.min(0))-2*reach
    size = np.array([4096, 4096, 4096])
    corners = points[faces]
    low = np.floor((corners.min(1)-reach-origin)/reach).astype(int)
    high = np.floor((corners.max(1)+reach-origin)/reach).astype(int)
    span = high-low+1
    total = span.prod(1)
    owner = np.repeat(np.arange(len(faces)), total)
    step = np.arange(total.sum())-np.repeat(np.cumsum(total)-total, total)
    z = step % span[owner, 2]
    y = step//span[owner, 2] % span[owner, 1]
    x = step//(span[owner, 2]*span[owner, 1])
    keys = np.ravel_multi_index((low[owner]+np.stack([x, y, z], 1)).T, size)
    order = np.argsort(keys, kind="stable")
    keys, owner = keys[order], owner[order]
    wanted = np.ravel_multi_index(np.floor((sample-origin)/reach).astype(int).T, size)
    begin, end = np.searchsorted(keys, wanted), np.searchsorted(keys, wanted, "right")
    result = np.full(len(sample), reach)
    for part in np.array_split(np.arange(len(sample)), max(1, int((end-begin).sum()//2_000_000))):
        number = end[part]-begin[part]
        who = np.repeat(part, number)
        where = np.arange(number.sum())-np.repeat(np.cumsum(number)-number, number)+np.repeat(begin[part], number)
        a, b, c = np.moveaxis(corners[owner[where]], 1, 0)
        np.minimum.at(result, who, point_triangle(sample[who], a, b, c))
    return result


def compare(first, second, count=60000):
    """두 메시의 치수 차이와 양쪽 방향 표면 거리(mm)."""
    size = [mesh.points[np.unique(mesh.faces)] for mesh in (first, second)]
    bounds = max(np.abs(size[0].min(0)-size[1].min(0)).max(), np.abs(size[0].max(0)-size[1].max(0)).max())
    both = np.concatenate([distances(samples(a.points, a.faces, count, 1), b.points, b.faces)
                           for a, b in ((first, second), (second, first))])
    return {"bounds_mm": round(float(bounds), 6), "surface_mean_mm": round(float(both.mean()), 4),
            "surface_p99_mm": round(float(np.quantile(both, 0.99)), 4), "surface_max_mm": round(float(both.max()), 4)}


def simplify_file(source, texture, destination, tolerance, note):
    """줄인 파일을 쓰고, 다시 읽어 원본과 비교한 결과를 돌려준다."""
    mesh = Mesh(source)
    labels, colors, spots = face_colors(mesh, read_png(texture))
    faces, kept = simplify(mesh, labels, tolerance)
    write(source, destination, mesh, faces, kept, spots, note)
    result = Mesh(destination)
    return {"triangles_before": len(mesh.faces), "triangles_after": len(result.faces), **compare(mesh, result),
            "colors": colors.tolist()}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("source", type=Path)
    parser.add_argument("texture", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--tolerance", type=float, required=True, help="허용 오차(mm)")
    args = parser.parse_args()
    print(simplify_file(args.source, args.texture, args.destination, args.tolerance,
                        f"Simplified from {args.source.name}, tolerance {args.tolerance} mm"))


if __name__ == "__main__":
    main()
