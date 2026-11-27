"""Read and save user edits to occupancy maps."""

from pathlib import Path

import numpy as np
import yaml

from openflex_rtabmap.map_holes import read_pgm, write_pgm
from openflex_rtabmap.policy import map_paths


def annotation_paths(maps_root, map_id):
    paths = map_paths(maps_root, map_id)
    directory = Path(paths['navigation'])
    return {
        'directory': directory,
        'mask': directory / f'{map_id}_annotation_mask.pgm',
        'map_image': directory / f'{map_id}_checked.pgm',
        'map_yaml': directory / f'{map_id}_checked.yaml',
    }


def driving_map_yaml(maps_root, map_id):
    """Prefer the operator-checked occupancy map when it has been exported."""
    checked = annotation_paths(maps_root, map_id)['map_yaml']
    return str(checked) if checked.is_file() else map_paths(maps_root, map_id)['yaml']


def load_annotation_mask(maps_root, map_id, shape):
    paths = annotation_paths(maps_root, map_id)
    if not paths['mask'].is_file():
        return np.zeros(shape, dtype=np.uint8)
    mask = read_pgm(str(paths['mask']))
    if mask.shape != shape:
        raise ValueError('saved annotation mask does not match the exported map dimensions')
    return mask


def save_annotated_map(source_yaml, maps_root, map_id, mask, free_mask=None):
    """Save a checked copy with occupied and free cells applied to the source map."""
    source_yaml = Path(source_yaml).expanduser().resolve()
    with source_yaml.open('r', encoding='utf-8') as stream:
        metadata = yaml.safe_load(stream)
    image_path = Path(metadata['image'])
    if not image_path.is_absolute():
        image_path = source_yaml.parent / image_path

    image = read_pgm(str(image_path))
    mask = np.asarray(mask, dtype=np.uint8)
    if mask.shape != image.shape:
        raise ValueError('annotation mask does not match the exported map dimensions')

    checked = image.copy()
    occupied_value = 255 if int(metadata.get('negate', 0)) else 0
    checked[mask > 0] = occupied_value
    if free_mask is not None:
        free_mask = np.asarray(free_mask, dtype=bool)
        if free_mask.shape != image.shape:
            raise ValueError('free-space mask does not match the exported map dimensions')
        checked[free_mask] = 255 - occupied_value
        mask = np.where(free_mask, 0, mask).astype(np.uint8)

    output = annotation_paths(maps_root, map_id)
    output['directory'].mkdir(parents=True, exist_ok=True)
    write_pgm(str(output['mask']), mask)
    write_pgm(str(output['map_image']), checked)
    metadata['image'] = output['map_image'].name
    with output['map_yaml'].open('w', encoding='utf-8') as stream:
        yaml.safe_dump(metadata, stream, sort_keys=False)
    return {key: str(value) for key, value in output.items()}
