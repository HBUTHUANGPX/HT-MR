"""Retrieve selected unmodified LAFAN1 BVHs without downloading unrelated ZIP members."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import re
import struct
from urllib.request import Request, urlopen
import zlib


CENTRAL = struct.Struct('<4s6H3I5H2I')
LOCAL = struct.Struct('<4s5H3I2H')


def fetch_range(url, expected_hash, span, offset=None):
    if offset is not None:
        url = f'{url}?offset={offset}'
    request = Request(url, headers={'Range': f'bytes={span}', 'Accept-Encoding': 'identity'})
    with urlopen(request, timeout=90) as response:
        if response.status != 206 or response.headers['ETag'].strip('"') != expected_hash:
            raise ValueError('Upstream did not return the requested range of the pinned archive')
        content = response.read()
        location = re.fullmatch(r'bytes (\d+)-(\d+)/(\d+)', response.headers['Content-Range'])
        if location is None or len(content) != int(location[2]) - int(location[1]) + 1:
            raise ValueError('Unexpected ZIP partial response size')
        if offset is not None and int(location[1]) != offset:
            raise ValueError('Unexpected ZIP member offset')
        return content, int(location[3])


def archive_members(tail):
    offset = tail.index(b'PK\x01\x02')
    members = {}
    while tail[offset:offset + 4] == b'PK\x01\x02':
        header = CENTRAL.unpack_from(tail, offset)
        name_size, extra_size, comment_size = header[10:13]
        start = offset + CENTRAL.size
        name = tail[start:start + name_size].decode()
        members[name] = header
        offset = start + name_size + extra_size + comment_size
    return members


def download(manifest, output, workers):
    url, expected_hash = manifest['archive_url'], manifest['archive_sha256']
    tail, archive_size = fetch_range(url, expected_hash, '-65536')
    members = archive_members(tail)
    raw_dir = output / 'raw'
    raw_dir.mkdir(parents=True, exist_ok=True)

    def save(entry):
        name = entry['file']
        if not re.fullmatch(r'[A-Za-z0-9]+_subject[0-9]+\.bvh', name):
            raise ValueError(f'Unexpected LAFAN1 filename {name}')
        header = members[name]
        if header[4] != 8 or header[7] != int(entry['zip_crc32'], 16) or header[9] != entry['uncompressed_bytes']:
            raise ValueError(f'{name}: pinned archive metadata changed')
        path = raw_dir / name
        if path.exists():
            raw = path.read_bytes()
        else:
            start, size = header[-1], header[8]
            end = min(start + size + 1024, archive_size - 1)
            compressed, _ = fetch_range(url, expected_hash, f'{start}-{end}', offset=start)
            local = LOCAL.unpack_from(compressed)
            if local[0] != b'PK\x03\x04' or local[3] != 8:
                raise ValueError(f'{name}: unexpected local ZIP header')
            payload_start = LOCAL.size + sum(local[-2:])
            raw = zlib.decompress(compressed[payload_start:payload_start + size], wbits=-15)
        if len(raw) != header[9] or zlib.crc32(raw) != header[7]:
            raise ValueError(f'{name}: decompressed member differs from upstream ZIP')
        declared = re.search(rb'^Frames:\s*(\d+)', raw, re.MULTILINE)
        if declared is None:
            raise ValueError(f'{name}: missing frame count')
        if not path.exists():
            staged = path.with_suffix('.partial')
            staged.write_bytes(raw)
            staged.replace(path)
        result = {'id': path.stem, 'frames': int(declared[1]), 'bvh_sha256': hashlib.sha256(raw).hexdigest(), **entry}
        print(f'{name}: {result["frames"]} frames', flush=True)
        return result

    with ThreadPoolExecutor(max_workers=workers) as pool:
        clips = list(pool.map(save, manifest['inputs']))
    destination = output / 'downloaded_clips.json'
    staged = destination.with_suffix('.partial')
    staged.write_text(json.dumps({'archive_sha256': expected_hash, 'clips': clips}, indent=2) + '\n')
    staged.replace(destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', required=True, type=Path)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--workers', type=int, default=8)
    args = parser.parse_args()
    download(json.loads(args.manifest.read_text()), args.out.resolve(), args.workers)


if __name__ == '__main__':
    main()
