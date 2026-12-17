#!/usr/bin/env python3
"""Bounded ZIP header conformance and normal compression interoperability."""
import ctypes as C
import hashlib
import json
import tempfile
import zipfile
from pathlib import Path

lib = C.CDLL('libminizip.so.1')
lib.zipOpen64.argtypes = [C.c_char_p, C.c_int]
lib.zipOpen64.restype = C.c_void_p
lib.zipOpenNewFileInZip.argtypes = [C.c_void_p, C.c_char_p, C.c_void_p,
    C.c_void_p, C.c_uint, C.c_void_p, C.c_uint, C.c_char_p, C.c_int, C.c_int]
lib.zipWriteInFileInZip.argtypes = [C.c_void_p, C.c_void_p, C.c_uint]
lib.zipCloseFileInZip.argtypes = [C.c_void_p]
lib.zipClose.argtypes = [C.c_void_p, C.c_char_p]
results = {}
with tempfile.TemporaryDirectory(prefix='minizip-regression-') as td:
    for field in ('filename', 'comment', 'extra_local', 'extra_global'):
        for size in (65535, 65536):
            path = Path(td)/f'{field}-{size}.zip'
            handle = lib.zipOpen64(str(path).encode(), 0)
            assert handle
            data = b'a' * size
            args = [handle, b'file', None, None, 0, None, 0, None, 0, 0]
            if field == 'filename': args[1] = data
            elif field == 'comment': args[7] = data
            elif field == 'extra_local': args[3:5] = [data, size]
            else: args[5:7] = [data, size]
            code = lib.zipOpenNewFileInZip(*args)
            if code == 0: assert lib.zipCloseFileInZip(handle) == 0
            assert lib.zipClose(handle, None) == 0
            results[f'{field}:{size}'] = code
            assert code == (0 if size == 65535 else -102), (field, size, code)
    for method in (0, 8):
        path = Path(td)/f'normal-{method}.zip'
        payload = b'AIMDK MiniZip roundtrip\x00\xff\n' * 4096
        handle = lib.zipOpen64(str(path).encode(), 0)
        assert handle
        assert lib.zipOpenNewFileInZip(handle, b'map.bin', None, None, 0,
                                      None, 0, b'normal comment', method, 6) == 0
        assert lib.zipWriteInFileInZip(handle, payload, len(payload)) == 0
        assert lib.zipCloseFileInZip(handle) == 0
        assert lib.zipClose(handle, None) == 0
        with zipfile.ZipFile(path) as archive:
            assert archive.testzip() is None
            assert archive.read('map.bin') == payload
        results[f'roundtrip:{method}'] = hashlib.sha256(payload).hexdigest()
    lib.unzOpen64.argtypes = [C.c_char_p]
    lib.unzOpen64.restype = C.c_void_p
    for name in ('unzGoToFirstFile', 'unzOpenCurrentFile', 'unzCloseCurrentFile', 'unzClose'):
        getattr(lib, name).argtypes = [C.c_void_p]
    lib.unzReadCurrentFile.argtypes = [C.c_void_p, C.c_void_p, C.c_uint]
    path = Path(td)/'python-written.zip'
    payload = b'MiniZip reader interoperability' * 1024
    with zipfile.ZipFile(path, 'w', compression=zipfile.ZIP_DEFLATED) as archive:
        archive.writestr('map.bin', payload)
    handle = lib.unzOpen64(str(path).encode())
    assert handle
    assert lib.unzGoToFirstFile(handle) == 0
    assert lib.unzOpenCurrentFile(handle) == 0
    chunks = []
    buf = C.create_string_buffer(4096)
    while True:
        n = lib.unzReadCurrentFile(handle, buf, len(buf))
        assert n >= 0
        if n == 0: break
        chunks.append(buf.raw[:n])
    assert b''.join(chunks) == payload
    assert lib.unzCloseCurrentFile(handle) == 0
    assert lib.unzClose(handle) == 0
    results['reader:python-deflate'] = 'PASS'
print(json.dumps(results, indent=2))
print('PASS: MiniZip header boundaries and stored/deflate roundtrips')
