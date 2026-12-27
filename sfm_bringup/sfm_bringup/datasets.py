"""Pinned public RTK-SLAM recordings, shared with the host Bash launcher."""
import csv
from pathlib import Path


def _catalog():
    fields = ('trial', 'id', 'sequence', 'title', 'bag_duration', 'bag_bytes',
              'bag_sha256', 'metadata_bytes', 'metadata_sha256')
    with Path(__file__).with_name('rtk_sequences.tsv').open() as source:
        rows = csv.DictReader((line for line in source if not line.startswith('#')),
                              fieldnames=fields, delimiter='\t')
        return {row['id']: row for row in rows}


RTK_DATASETS = _catalog()


def rtk_dataset(name):
    for row in RTK_DATASETS.values():
        if name in (row['id'], row['trial']):
            return row
    raise ValueError(f'Unknown RTK-SLAM dataset: {name}')
