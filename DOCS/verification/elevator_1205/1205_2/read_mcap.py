"""Read completed MCAP chunks from a recording snapshot, including unclosed bags."""
from collections import Counter
import ctypes
from datetime import datetime, timezone, timedelta
import json
from pathlib import Path
import struct
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parent
JST = timezone(timedelta(hours=9))
MAGIC = b'\x89MCAP0\r\n'
zstd = ctypes.CDLL('libzstd.so.1')
zstd.ZSTD_decompress.argtypes = (ctypes.c_void_p, ctypes.c_size_t,
                               ctypes.c_char_p, ctypes.c_size_t)
zstd.ZSTD_decompress.restype = ctypes.c_size_t


def text_at(buf, offset):
    length, = struct.unpack_from('<I', buf, offset)
    start = offset + 4
    return bytes(buf[start:start + length]).decode(), start + length


def records(buf):
    start = 0
    while start + 9 <= len(buf):
        op, size = struct.unpack_from('<BQ', buf, start)
        end = start + 9 + size
        if end > len(buf):
            raise ValueError('Incomplete chunk record')
        yield op, buf[start + 9:end]
        start = end


def decompress_chunk(buf):
    _, _, raw_size, _ = struct.unpack_from('<QQQI', buf)
    compression, offset = text_at(buf, 28)
    length, = struct.unpack_from('<Q', buf, offset)
    compressed = buf[offset + 8:offset + 8 + length]
    if not compression:
        return memoryview(compressed)
    if compression != 'zstd':
        raise ValueError('Unsupported compression ' + compression)
    output = ctypes.create_string_buffer(raw_size)
    written = zstd.ZSTD_decompress(output, raw_size, compressed, len(compressed))
    if written != raw_size:
        raise ValueError('Invalid compressed chunk')
    return memoryview(output)


def clock(ns):
    return datetime.fromtimestamp(ns / 1e9, JST).isoformat(timespec='milliseconds')


def main(path):
    schemas = {}
    channels = {}
    counts = Counter()
    chunks = 0
    first, last = None, None
    selected = {'/rosout', '/stop', '/navigate_to_pose/_action/status'}
    with path.open('rb') as src, (ROOT/'records.jsonl').open('w') as dst:
        snapshot_end = path.stat().st_size
        if src.read(8) != MAGIC:
            raise ValueError('Invalid MCAP header')

        def process(op, buf):
            nonlocal first, last
            if op == 3:
                key, = struct.unpack_from('<H', buf)
                schemas[key] = text_at(buf, 2)[0]
            elif op == 4:
                key, schema = struct.unpack_from('<HH', buf)
                topic, _ = text_at(buf, 4)
                cls = None
                if topic.startswith('/elevator') or topic in selected:
                    typ = schemas[schema]
                    if typ in ('std_msgs/msg/String', 'std_msgs/msg/Bool',
                               'geometry_msgs/msg/PoseStamped', 'rcl_interfaces/msg/Log',
                               'action_msgs/msg/GoalStatusArray'):
                        cls = get_message(typ)
                channels[key] = topic, cls
            elif op == 5:
                key, _, stamp = struct.unpack_from('<HIQ', buf)
                topic, cls = channels[key]
                counts[topic] += 1
                first = stamp if first is None else min(first, stamp)
                last = stamp if last is None else max(last, stamp)
                if cls is None:
                    return
                msg = deserialize_message(bytes(buf[22:]), cls)
                if topic == '/rosout' and (msg.msg.startswith('SAFETY ') or not (
                    'elevator' in msg.name or 'waypoint' in msg.name or msg.level >= 30)):
                    return
                value = msg.data if hasattr(msg, 'data') else message_to_ordereddict(msg)
                if isinstance(value, str):
                    try:
                        value = json.loads(value)
                    except ValueError:
                        pass
                dst.write(json.dumps(dict(ns=stamp,jst=clock(stamp),topic=topic,value=value),
                                     ensure_ascii=False)+'\n')

        while src.tell() + 9 <= snapshot_end:
            op, length = struct.unpack('<BQ', src.read(9))
            if src.tell() + length > snapshot_end:
                break
            if op == 6:
                for inner, record in records(decompress_chunk(src.read(length))):
                    process(inner, record)
                chunks += 1
            elif op in (3,4,5):
                process(op, memoryview(src.read(length)))
            else:
                src.seek(length, 1)
    info = dict(file=str(path), snapshot_bytes=snapshot_end, complete_chunks=chunks,
                start=clock(first), end=clock(last), topics=dict(counts))
    (ROOT/'snapshot.json').write_text(json.dumps(info,ensure_ascii=False,indent=2)+'\n')
    print(info)


if __name__ == '__main__':
    main(Path(sys.argv[1]))
