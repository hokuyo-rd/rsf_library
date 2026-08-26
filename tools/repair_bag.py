#!/usr/bin/env python3
"""log_time が壊れたバッグを再生できる状態に直す。

2026-08 以前の rsf_recorder は、MCAP の log_time にセンサが載せてきた
タイムスタンプをそのまま書いていた。センサは接続直後に数十秒から数分前の
古いスタンプを付けたメッセージを数個送ってくることがあり、その 1 個が
バッグの開始時刻になってしまう。rosbag2 は log_time どおりに待つので、

  * `ros2 bag play` が最初の 1 個を出したきり、その空白の間なにも publish
    しない (再生できないように見える)、
  * その長い待ちの間は Ctrl+C を受け付けない、

という状態になる。録り直せない過去のバッグを直すのがこのスクリプトで、
記録順 (ファイル内の並び順) は正しいので、log_time を記録順に単調増加へ
丸めるだけで直る。ついでに索引付き (チャンク化) で書き直すので、新しく録った
バッグと同じように時刻順に読める。メッセージの中身と header.stamp は一切変更
しない。

使い方:

    python3 tools/repair_bag.py records/rsf_20260819_091437
    python3 tools/repair_bag.py records/rsf_20260819_091437 -o records/fixed

出力先を省略すると <入力>_repaired に書く。metadata.yaml も一緒に作り直す。
"""

import argparse
import os
import re
import struct
import sys

MAGIC = b"\x89MCAP0\r\n"

OP_HEADER = 0x01
OP_FOOTER = 0x02
OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_CHUNK = 0x06
OP_MESSAGE_INDEX = 0x07
OP_CHUNK_INDEX = 0x08
OP_STATISTICS = 0x0B
OP_SUMMARY_OFFSET = 0x0E
OP_DATA_END = 0x0F

# rsf_library の McapWriter と同じ、チャンクを書き出す閾値。
CHUNK_SIZE = 4 * 1024 * 1024


def find_mcap(path):
    """ディレクトリなら中の *.mcap を、ファイルならそれ自身を返す。"""
    if os.path.isfile(path):
        return path
    names = sorted(n for n in os.listdir(path) if n.endswith(".mcap"))
    if not names:
        raise SystemExit("mcap ファイルが見つからない: %s" % path)
    if len(names) > 1:
        raise SystemExit("分割されたバッグには未対応: %s" % ", ".join(names))
    return os.path.join(path, names[0])


def read_records(path):
    """Header / Schema / Channel と Message を、ファイルの並び順のまま返す。"""
    with open(path, "rb") as handle:
        if handle.read(8) != MAGIC:
            raise SystemExit("MCAP ではない: %s" % path)
        prologue = []   # (opcode, body) — Header, Schema, Channel
        messages = []   # [log_time, channel_id, sequence, publish_time, payload]
        while True:
            header = handle.read(9)
            if len(header) < 9:
                break
            opcode = header[0]
            length = struct.unpack("<Q", header[1:])[0]
            body = handle.read(length)
            if len(body) != length:
                raise SystemExit("レコードが途中で切れている: %s" % path)
            if opcode == OP_MESSAGE:
                channel, sequence, log_time, publish_time = struct.unpack("<HIQQ", body[:22])
                messages.append([log_time, channel, sequence, publish_time, body[22:]])
            elif opcode in (OP_HEADER, OP_SCHEMA, OP_CHANNEL):
                prologue.append((opcode, body))
            elif opcode == OP_DATA_END:
                break
    if not messages:
        raise SystemExit("メッセージが 1 件もない: %s" % path)
    return prologue, messages


def repair_log_times(messages):
    """記録順に単調増加へ丸める。戻り値は直した件数と、詰めた時間 (秒)。"""
    repaired = 0
    highest = messages[0][0]
    original_span = max(m[0] for m in messages) - min(m[0] for m in messages)
    for message in messages:
        if message[0] < highest:
            message[0] = highest
            repaired += 1
        else:
            highest = message[0]
    new_span = messages[-1][0] - messages[0][0]
    return repaired, (original_span - new_span) / 1e9


def write_mcap(path, prologue, messages):
    """チャンク化した MCAP を書き直す。rsf_library の McapWriter と同じ形。

    直した log_time を索引に載せ直したいので、元がチャンクなしでもここでは
    チャンク化して書く。そうしないと rosbag2 は結局 file order で読むことになる。
    """
    channel_counts = {}
    chunk_indexes = []
    with open(path, "wb") as out:
        def record(opcode, body):
            out.write(bytes([opcode]) + struct.pack("<Q", len(body)) + body)

        def framed(opcode, body):
            return bytes([opcode]) + struct.pack("<Q", len(body)) + body

        def flush(chunk, index, start_time, end_time):
            """1 チャンクと、その後ろに続く MessageIndex を書く。"""
            if not chunk:
                return
            chunk_offset = out.tell()
            body = struct.pack("<QQQI", start_time, end_time, len(chunk), 0)
            body += struct.pack("<I", 0)          # compression 名は空 = 無圧縮
            body += struct.pack("<Q", len(chunk)) + chunk
            record(OP_CHUNK, body)
            chunk_length = out.tell() - chunk_offset

            index_start = out.tell()
            index_offsets = []
            for cid in sorted(index):
                index_offsets.append((cid, out.tell()))
                entries = b"".join(struct.pack("<QQ", t, o) for t, o in index[cid])
                record(OP_MESSAGE_INDEX, struct.pack("<H", cid)
                       + struct.pack("<I", len(entries)) + entries)
            chunk_indexes.append({
                "start_time": start_time,
                "end_time": end_time,
                "chunk_offset": chunk_offset,
                "chunk_length": chunk_length,
                "index_offsets": index_offsets,
                "index_length": out.tell() - index_start,
                "records_size": len(chunk),
            })

        out.write(MAGIC)
        for opcode, body in prologue:
            record(opcode, body)

        chunk = bytearray()
        index = {}
        start_time = end_time = 0
        for log_time, channel, sequence, publish_time, payload in messages:
            if not chunk:
                start_time = end_time = log_time
            index.setdefault(channel, []).append((log_time, len(chunk)))
            chunk += framed(OP_MESSAGE,
                            struct.pack("<HIQQ", channel, sequence, log_time, publish_time)
                            + payload)
            start_time = min(start_time, log_time)
            end_time = max(end_time, log_time)
            channel_counts[channel] = channel_counts.get(channel, 0) + 1
            if len(chunk) >= CHUNK_SIZE:
                flush(bytes(chunk), index, start_time, end_time)
                chunk = bytearray()
                index = {}
        flush(bytes(chunk), index, start_time, end_time)
        record(OP_DATA_END, struct.pack("<I", 0))

        summary_start = out.tell()
        schema_start = out.tell()
        schemas = [b for op, b in prologue if op == OP_SCHEMA]
        for body in schemas:
            record(OP_SCHEMA, body)
        schema_length = out.tell() - schema_start

        channel_start = out.tell()
        channels = [b for op, b in prologue if op == OP_CHANNEL]
        for body in channels:
            record(OP_CHANNEL, body)
        channel_length = out.tell() - channel_start

        chunk_index_start = out.tell()
        for entry in chunk_indexes:
            offsets = b"".join(struct.pack("<HQ", cid, offset)
                               for cid, offset in entry["index_offsets"])
            body = struct.pack("<QQQQ", entry["start_time"], entry["end_time"],
                               entry["chunk_offset"], entry["chunk_length"])
            body += struct.pack("<I", len(offsets)) + offsets
            body += struct.pack("<Q", entry["index_length"])
            body += struct.pack("<I", 0)          # compression 名は空 = 無圧縮
            body += struct.pack("<QQ", entry["records_size"], entry["records_size"])
            record(OP_CHUNK_INDEX, body)
        chunk_index_length = out.tell() - chunk_index_start

        statistics_start = out.tell()
        body = struct.pack("<QHIIII", len(messages), len(schemas), len(channels), 0, 0,
                           len(chunk_indexes))
        body += struct.pack("<QQ", messages[0][0], messages[-1][0])
        counts = b"".join(struct.pack("<HQ", cid, n) for cid, n in sorted(channel_counts.items()))
        body += struct.pack("<I", len(counts)) + counts
        record(OP_STATISTICS, body)
        statistics_length = out.tell() - statistics_start

        summary_offset_start = out.tell()
        groups = ((OP_SCHEMA, schema_start, schema_length),
                  (OP_CHANNEL, channel_start, channel_length),
                  (OP_CHUNK_INDEX, chunk_index_start, chunk_index_length),
                  (OP_STATISTICS, statistics_start, statistics_length))
        for opcode, start, length in groups:
            if length:
                record(OP_SUMMARY_OFFSET, bytes([opcode]) + struct.pack("<QQ", start, length))

        record(OP_FOOTER, struct.pack("<QQI", summary_start, summary_offset_start, 0))
        out.write(MAGIC)
    return len(chunk_indexes)


def rewrite_metadata(source_dir, target_dir, old_stem, new_stem, messages):
    """元の metadata.yaml の開始時刻・長さ・ファイル名だけ差し替える。"""
    source = os.path.join(source_dir, "metadata.yaml")
    if not os.path.isfile(source):
        return False
    text = open(source, encoding="utf-8").read()
    text = text.replace(old_stem, new_stem)
    text = re.sub(r"nanoseconds: \d+",
                  "nanoseconds: %d" % (messages[-1][0] - messages[0][0]), text)
    text = re.sub(r"nanoseconds_since_epoch: \d+",
                  "nanoseconds_since_epoch: %d" % messages[0][0], text)
    with open(os.path.join(target_dir, "metadata.yaml"), "w", encoding="utf-8") as out:
        out.write(text)
    return True


def main(argv):
    parser = argparse.ArgumentParser(description="壊れた log_time を直して再生できるようにする")
    parser.add_argument("bag", help="バッグのディレクトリ、または .mcap ファイル")
    parser.add_argument("-o", "--output", help="出力ディレクトリ (既定: <入力>_repaired)")
    options = parser.parse_args(argv[1:])

    mcap_path = find_mcap(options.bag)
    source_dir = os.path.dirname(os.path.abspath(mcap_path))
    old_stem = os.path.basename(mcap_path)[: -len("_0.mcap")] \
        if mcap_path.endswith("_0.mcap") else os.path.splitext(os.path.basename(mcap_path))[0]

    target_dir = os.path.abspath(options.output or (source_dir + "_repaired"))
    if os.path.abspath(source_dir) == target_dir:
        raise SystemExit("入力と出力が同じディレクトリになっている")
    new_stem = os.path.basename(target_dir)
    os.makedirs(target_dir, exist_ok=True)

    prologue, messages = read_records(mcap_path)
    repaired, squashed = repair_log_times(messages)

    chunks = write_mcap(os.path.join(target_dir, new_stem + "_0.mcap"), prologue, messages)
    had_metadata = rewrite_metadata(source_dir, target_dir, old_stem, new_stem, messages)

    print("入力      %s" % mcap_path)
    print("出力      %s" % target_dir)
    print("メッセージ %d 件、うち log_time を直したもの %d 件" % (len(messages), repaired))
    print("再生時間  %.3f 秒 (元より %.3f 秒短い)"
          % ((messages[-1][0] - messages[0][0]) / 1e9, squashed))
    print("チャンク  %d 個（索引付きで書き直したので時刻順に読める）" % chunks)
    if not had_metadata:
        print("metadata.yaml が元になかったので作っていない。ros2 bag では開けない")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
