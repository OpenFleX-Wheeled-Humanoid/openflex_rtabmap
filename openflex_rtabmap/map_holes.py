"""Fill isolated unknown cells of a saved navigation map.

RTAB-Map's exported grid leaves single unobserved cells scattered over open
floor (758 holes in customer_map_v11). Navigation rejects unknown cells, so a
hole is a 5 cm obstacle: on 2026-11-11 the only gap between two real obstacles
was 0.70 m wide between two holes, and the planner found no route for the
0.77 m wide robot. A hole is filled only when it is small and every cell
around it is free floor; unknown areas next to walls or at the map edge stay.
"""

import os
import tempfile

import numpy as np
import yaml

FREE_VALUE = 254
NEIGHBOURS = [(dj, di) for dj in (-1, 0, 1) for di in (-1, 0, 1) if dj or di]


def read_pgm(path):
    with open(path, 'rb') as stream:
        data = stream.read()
    tokens, position = [], 0
    while len(tokens) < 4:
        while data[position:position + 1].isspace():
            position += 1
        if data[position:position + 1] == b'#':
            position = data.index(b'\n', position) + 1
            continue
        end = position
        while end < len(data) and not data[end:end + 1].isspace():
            end += 1
        if end == len(data):
            raise ValueError('truncated PGM header: %s' % path)
        tokens.append(data[position:end])
        position = end
    if tokens[0] != b'P5' or int(tokens[3]) != 255:
        raise ValueError('expected a binary 8-bit PGM: %s' % path)
    width, height = int(tokens[1]), int(tokens[2])
    pixels = np.frombuffer(data, dtype=np.uint8, count=width * height, offset=position + 1)
    return pixels.reshape(height, width).copy()


def write_pgm(path, image):
    with open(path, 'wb') as stream:
        stream.write(b'P5\n%d %d\n255\n' % (image.shape[1], image.shape[0]))
        stream.write(image.astype(np.uint8).tobytes())


def classify(image, negate, occupied_thresh, free_thresh):
    """Return (free, unknown) masks with map_server's trinary rule."""
    value = image.astype(np.float64) / 255.0
    occupancy = value if negate else 1.0 - value
    free = occupancy < free_thresh
    unknown = ~free & ~(occupancy > occupied_thresh)
    return free, unknown


def fill_isolated_unknown(image, negate=0, occupied_thresh=0.65, free_thresh=0.196, max_cells=9):
    """Return (filled copy, number of cells filled)."""
    free, unknown = classify(image, negate, occupied_thresh, free_thresh)
    height, width = image.shape
    filled = image.copy()
    settled = np.zeros(image.shape, dtype=bool)
    count = 0
    # Only unknown cells that touch free floor can belong to a hole.
    touches_free = np.zeros(image.shape, dtype=bool)
    for dj, di in NEIGHBOURS:
        touches_free[max(dj, 0):height + min(dj, 0), max(di, 0):width + min(di, 0)] |= free[
            max(-dj, 0):height + min(-dj, 0), max(-di, 0):width + min(-di, 0)]
    for j, i in zip(*np.nonzero(unknown & touches_free)):
        if settled[j, i]:
            continue
        blob, queue, isolated = {(j, i)}, [(j, i)], True
        while queue and isolated:
            cj, ci = queue.pop()
            for dj, di in NEIGHBOURS:
                nj, ni = cj + dj, ci + di
                if not (0 <= nj < height and 0 <= ni < width):
                    isolated = False
                elif unknown[nj, ni]:
                    if (nj, ni) not in blob:
                        blob.add((nj, ni))
                        queue.append((nj, ni))
                        isolated = len(blob) <= max_cells
                elif not free[nj, ni]:
                    isolated = False
                if not isolated:
                    break
        for cell in blob:
            settled[cell] = True
        if isolated:
            for cell in blob:
                filled[cell] = 0 if negate else FREE_VALUE
            count += len(blob)
    return filled, count


def navigation_map_yaml(map_yaml, output_dir=None):
    """Return (YAML path for map_server, cells filled); the saved map is not modified."""
    with open(map_yaml, 'r', encoding='utf-8') as stream:
        meta = yaml.safe_load(stream)
    if str(meta.get('mode', 'trinary')) != 'trinary':
        return map_yaml, 0
    image_path = meta['image']
    if not os.path.isabs(image_path):
        image_path = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), image_path)
    if not image_path.lower().endswith('.pgm'):
        return map_yaml, 0
    filled, count = fill_isolated_unknown(
        read_pgm(image_path), int(meta.get('negate', 0)),
        float(meta.get('occupied_thresh', 0.65)), float(meta.get('free_thresh', 0.196)))
    if count == 0:
        return map_yaml, 0
    output_dir = output_dir or os.path.join(tempfile.gettempdir(), 'openflex_navigation_maps')
    os.makedirs(output_dir, exist_ok=True)
    name = os.path.splitext(os.path.basename(map_yaml))[0] + '_holes_filled'
    meta['image'] = os.path.join(output_dir, name + '.pgm')
    write_pgm(meta['image'], filled)
    output_yaml = os.path.join(output_dir, name + '.yaml')
    with open(output_yaml, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(meta, stream)
    return output_yaml, count
