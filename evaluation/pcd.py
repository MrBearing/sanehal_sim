"""Binary PCD v0.7, XYZ float32 in camera_init, metres."""
from hashlib import sha256

import numpy as np


def save(path, xyz):
    xyz = np.ascontiguousarray(xyz, dtype='<f4')
    if xyz.ndim != 2 or xyz.shape[1] != 3 or not len(xyz) or not np.isfinite(xyz).all():
        raise ValueError('expected nonempty finite XYZ cloud')
    header = (f'# frame_id camera_init\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n'
              f'TYPE F F F\nCOUNT 1 1 1\nWIDTH {len(xyz)}\nHEIGHT 1\n'
              f'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(xyz)}\nDATA binary\n')
    with path.open('wb') as stream:
        stream.write(header.encode('ascii'))
        xyz.tofile(stream)
    if not np.array_equal(xyz, load(path)):
        raise ValueError('PCD round trip failed')
    return sha256(path.read_bytes()).hexdigest()


def load(path):
    with path.open('rb') as stream:
        fields = {}
        for line in stream:
            key, value = line.decode('ascii').strip().split(' ', 1)
            fields[key] = value
            if key == 'DATA':
                break
        if (fields.get('DATA') != 'binary' or fields.get('FIELDS') != 'x y z'
                or fields.get('TYPE') != 'F F F' or fields.get('SIZE') != '4 4 4'
                or fields.get('COUNT') != '1 1 1' or fields.get('HEIGHT') != '1'
                or fields.get('WIDTH') != fields.get('POINTS')):
            raise ValueError('expected binary XYZ PCD')
        return np.frombuffer(stream.read(), dtype='<f4').reshape(int(fields['POINTS']), 3)
