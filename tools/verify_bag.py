#!/usr/bin/env python3
"""rsf_recorder が書いたバッグを検証する。

2 段構えになっている。

  1. 構造検証 — MCAP を自前で読み、magic・レコード列・スキーマ・チャンネル・
     Statistics の整合を確認する。標準ライブラリだけで動くので、ROS 2 が
     入っていない PC でも実行できる。

  2. ROS 2 検証 — rosbag2_py と rclpy が import できる環境では、実際に
     バッグを開いて各トピックのメッセージを逆シリアライズし、型どおりに
     読めることを確認する。こちらが本番の確認になる。

使い方:

    python3 tools/verify_bag.py records/rsf_20260819_170000
    python3 tools/verify_bag.py records/.../run_0.mcap --messages 3
    python3 tools/verify_bag.py records/... --no-ros     # 構造検証だけ

ROS 2 側は、対象の distro を source してから実行すること:

    source /opt/ros/jazzy/setup.bash
    python3 tools/verify_bag.py records/rsf_20260819_170000
"""

import argparse
import os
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

OP_NAMES = {
    OP_HEADER: "Header",
    OP_FOOTER: "Footer",
    OP_SCHEMA: "Schema",
    OP_CHANNEL: "Channel",
    OP_MESSAGE: "Message",
    OP_CHUNK: "Chunk",
    OP_MESSAGE_INDEX: "MessageIndex",
    OP_CHUNK_INDEX: "ChunkIndex",
    OP_STATISTICS: "Statistics",
    OP_SUMMARY_OFFSET: "SummaryOffset",
    OP_DATA_END: "DataEnd",
}


class Cursor:
    """MCAP のレコード本体を前から読むための小さなヘルパ。"""

    def __init__(self, data):
        self.data = data
        self.offset = 0

    def u8(self):
        value = self.data[self.offset]
        self.offset += 1
        return value

    def u16(self):
        value = struct.unpack_from("<H", self.data, self.offset)[0]
        self.offset += 2
        return value

    def u32(self):
        value = struct.unpack_from("<I", self.data, self.offset)[0]
        self.offset += 4
        return value

    def u64(self):
        value = struct.unpack_from("<Q", self.data, self.offset)[0]
        self.offset += 8
        return value

    def string(self):
        length = self.u32()
        value = self.data[self.offset:self.offset + length].decode("utf-8", "replace")
        self.offset += length
        return value

    def bytes_field(self):
        length = self.u32()
        value = self.data[self.offset:self.offset + length]
        self.offset += length
        return value


def find_mcap(path):
    """バッグのディレクトリでも .mcap ファイルでも受け付ける。"""
    if os.path.isfile(path) and path.endswith(".mcap"):
        return path
    if os.path.isdir(path):
        files = sorted(f for f in os.listdir(path) if f.endswith(".mcap"))
        if files:
            return os.path.join(path, files[0])
    return None


def verify_structure(mcap_path):
    """MCAP を読み、構造の破綻がないかを確認する。戻り値は問題の一覧。"""
    problems = []
    with open(mcap_path, "rb") as handle:
        data = handle.read()

    if not data.startswith(MAGIC):
        problems.append("先頭の magic が MCAP のものではない")
        return problems, {}
    if not data.endswith(MAGIC):
        problems.append("末尾の magic がない（記録が中断した可能性）")

    schemas = {}
    channels = {}
    counts = {}
    first_time = {}
    last_time = {}
    seen_ops = {}
    chunk_offsets = []
    statistics = None
    profile = None
    library = None

    def walk(start, end):
        """レコード列を前から読む。Chunk の中身も同じ手順で読み進める。"""
        offset = start
        while offset + 9 <= end:
            opcode = data[offset]
            length = struct.unpack_from("<Q", data, offset + 1)[0]
            body_start = offset + 9
            body_end = body_start + length
            if body_end > end:
                problems.append(f"レコードが途中で切れている (offset {offset})")
                return
            if not handle_record(opcode, data[body_start:body_end], body_start):
                return
            offset = body_end

    def handle_record(opcode, body, body_start):
        """1 レコードを処理する。False を返すと読み取りを打ち切る。"""
        nonlocal profile, library, statistics
        seen_ops[opcode] = seen_ops.get(opcode, 0) + 1

        if opcode == OP_HEADER:
            cursor = Cursor(body)
            profile = cursor.string()
            library = cursor.string()
        elif opcode == OP_SCHEMA:
            cursor = Cursor(body)
            schema_id = cursor.u16()
            name = cursor.string()
            encoding = cursor.string()
            definition = cursor.bytes_field()
            schemas[schema_id] = (name, encoding, len(definition))
        elif opcode == OP_CHANNEL:
            cursor = Cursor(body)
            channel_id = cursor.u16()
            schema_id = cursor.u16()
            topic = cursor.string()
            encoding = cursor.string()
            channels[channel_id] = (topic, schema_id, encoding)
        elif opcode == OP_MESSAGE:
            channel_id = struct.unpack_from("<H", body, 0)[0]
            log_time = struct.unpack_from("<Q", body, 6)[0]
            counts[channel_id] = counts.get(channel_id, 0) + 1
            first_time.setdefault(channel_id, log_time)
            last_time[channel_id] = log_time
            if channel_id not in channels:
                problems.append(f"未登録のチャンネル {channel_id} にメッセージがある")
        elif opcode == OP_CHUNK:
            # チャンクの中身は同じレコード列なので、そのまま読み進める。
            # 中身の位置はファイル先頭からの絶対オフセットで持っておく。
            cursor = Cursor(body)
            cursor.u64()  # message_start_time
            cursor.u64()  # message_end_time
            cursor.u64()  # uncompressed_size
            cursor.u32()  # uncompressed_crc
            compression = cursor.string()
            if compression:
                problems.append(f"圧縮チャンクには未対応 (compression={compression!r})")
                return True
            records_length = cursor.u64()
            records_start = body_start + cursor.offset
            walk(records_start, records_start + records_length)
        elif opcode == OP_CHUNK_INDEX:
            cursor = Cursor(body)
            cursor.u64()  # message_start_time
            cursor.u64()  # message_end_time
            chunk_offset = cursor.u64()
            cursor.u64()  # chunk_length
            chunk_offsets.append(chunk_offset)
        elif opcode == OP_STATISTICS:
            cursor = Cursor(body)
            statistics = {
                "message_count": cursor.u64(),
                "schema_count": cursor.u16(),
                "channel_count": cursor.u32(),
                "attachment_count": cursor.u32(),
                "metadata_count": cursor.u32(),
                "chunk_count": cursor.u32(),
                "message_start_time": cursor.u64(),
                "message_end_time": cursor.u64(),
            }
        elif opcode == OP_FOOTER:
            return False
        return True

    walk(len(MAGIC), len(data) - len(MAGIC))

    if seen_ops.get(OP_HEADER, 0) != 1:
        problems.append("Header レコードがちょうど 1 つではない")
    if seen_ops.get(OP_DATA_END, 0) != 1:
        problems.append("DataEnd レコードがない")
    if seen_ops.get(OP_FOOTER, 0) != 1:
        problems.append("Footer レコードがない")
    if profile != "ros2":
        problems.append(f"profile が ros2 ではない: {profile!r}")

    total = sum(counts.values())
    if statistics is None:
        problems.append("Statistics がない（ros2 bag info が要求する）")
    elif statistics["message_count"] != total:
        problems.append(
            "Statistics のメッセージ数 {} が実際の {} と一致しない".format(
                statistics["message_count"], total))

    # チャンク化して書いた場合、索引が揃っていないと rosbag2 は受信時刻順に
    # 読めず、file order へフォールバックする。
    chunks = seen_ops.get(OP_CHUNK, 0)
    if chunks:
        if len(chunk_offsets) != chunks:
            problems.append(
                "Chunk {} 個に対して ChunkIndex が {} 個しかない".format(
                    chunks, len(chunk_offsets)))
        if seen_ops.get(OP_MESSAGE_INDEX, 0) < chunks:
            problems.append(
                "MessageIndex が {} 個しかない（Chunk は {} 個）".format(
                    seen_ops.get(OP_MESSAGE_INDEX, 0), chunks))
        for chunk_offset in chunk_offsets:
            if chunk_offset >= len(data) or data[chunk_offset] != OP_CHUNK:
                problems.append(f"ChunkIndex の指す {chunk_offset} が Chunk ではない")
        if statistics is not None and statistics["chunk_count"] != chunks:
            problems.append(
                "Statistics の chunk_count {} が実際の {} と一致しない".format(
                    statistics["chunk_count"], chunks))
    elif statistics is not None and statistics["chunk_count"] != 0:
        problems.append("Chunk がないのに Statistics の chunk_count が 0 ではない")

    for channel_id, (topic, schema_id, encoding) in channels.items():
        if encoding != "cdr":
            problems.append(f"{topic}: message_encoding が cdr ではない ({encoding})")
        if schema_id not in schemas:
            problems.append(f"{topic}: スキーマ {schema_id} が見つからない")
        else:
            name, schema_encoding, size = schemas[schema_id]
            if schema_encoding != "ros2msg":
                problems.append(f"{topic}: schema encoding が ros2msg ではない")
            if size == 0:
                problems.append(f"{topic}: スキーマ定義が空")

    summary = {
        "profile": profile,
        "library": library,
        "schemas": schemas,
        "channels": channels,
        "counts": counts,
        "first_time": first_time,
        "last_time": last_time,
        "statistics": statistics,
        "chunks": seen_ops.get(OP_CHUNK, 0),
        "message_indexes": seen_ops.get(OP_MESSAGE_INDEX, 0),
    }
    return problems, summary


def print_structure(mcap_path, summary):
    print(f"MCAP: {mcap_path}")
    print(f"  profile: {summary['profile']}   library: {summary['library']}")
    statistics = summary["statistics"]
    if statistics:
        span = (statistics["message_end_time"] - statistics["message_start_time"]) / 1e9
        print(f"  メッセージ {statistics['message_count']} 件 / {span:.1f} 秒")
    if summary["chunks"]:
        print("  レイアウト: チャンク {} 個、MessageIndex {} 個（時刻順に読める）".format(
            summary["chunks"], summary["message_indexes"]))
    else:
        print("  レイアウト: チャンクなし（索引が無いので rosbag2 は file order で読む）")
    print()
    print(f"  {'TOPIC':<28} {'TYPE':<36} {'COUNT':>8}  {'Hz':>7}")
    for channel_id in sorted(summary["channels"]):
        topic, schema_id, _ = summary["channels"][channel_id]
        type_name = summary["schemas"].get(schema_id, ("?",))[0]
        count = summary["counts"].get(channel_id, 0)
        span = (summary["last_time"].get(channel_id, 0)
                - summary["first_time"].get(channel_id, 0)) / 1e9
        rate = (count - 1) / span if span > 0 and count > 1 else 0.0
        print(f"  {topic:<28} {type_name:<36} {count:>8}  {rate:>7.1f}")
    print()


def verify_with_ros(bag_path, messages_per_topic):
    """rosbag2_py で開いて実際に逆シリアライズする。"""
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as error:
        print(f"ROS 2 の検証は省略: {error}")
        print("  （source /opt/ros/<distro>/setup.bash を実行してから再試行）")
        return True

    storage = rosbag2_py.StorageOptions(uri=bag_path, storage_id="mcap")
    converter = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr")
    reader = rosbag2_py.SequentialReader()
    reader.open(storage, converter)

    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    print(f"rosbag2_py がトピックを {len(types)} 件認識:")
    for name, type_name in sorted(types.items()):
        print(f"  {name:<28} {type_name}")
    print()

    decoded = {}
    failures = []
    while reader.has_next():
        topic, payload, timestamp = reader.read_next()
        if decoded.get(topic, 0) >= messages_per_topic:
            continue
        try:
            message = deserialize_message(payload, get_message(types[topic]))
        except Exception as error:  # noqa: BLE001 - 何が起きても失敗として報告したい
            failures.append(f"{topic}: {error}")
            decoded[topic] = messages_per_topic  # 同じトピックで繰り返さない
            continue
        decoded[topic] = decoded.get(topic, 0) + 1
        if decoded[topic] == 1:
            preview = str(message).replace("\n", " ")
            if len(preview) > 110:
                preview = preview[:110] + "..."
            print(f"  {topic} @ {timestamp}: {preview}")

    print()
    for topic in sorted(types):
        if decoded.get(topic, 0) == 0:
            failures.append(f"{topic}: メッセージを 1 件も読めなかった")

    if failures:
        print("逆シリアライズに失敗:")
        for failure in failures:
            print(f"  {failure}")
        return False

    print("すべてのトピックが ROS 2 のメッセージとして読めた")
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", help="バッグのディレクトリ、または .mcap ファイル")
    parser.add_argument("--messages", type=int, default=1,
                        help="トピックごとに逆シリアライズする件数 (既定 1)")
    parser.add_argument("--no-ros", action="store_true", help="構造検証だけを行う")
    arguments = parser.parse_args()

    mcap_path = find_mcap(arguments.bag)
    if mcap_path is None:
        print(f"MCAP が見つからない: {arguments.bag}")
        return 2

    problems, summary = verify_structure(mcap_path)
    print_structure(mcap_path, summary)

    ok = True
    if problems:
        print("構造の問題:")
        for problem in problems:
            print(f"  {problem}")
        print()
        ok = False
    else:
        print("構造は MCAP 仕様どおり")
        print()

    if not arguments.no_ros:
        bag_path = arguments.bag if os.path.isdir(arguments.bag) else mcap_path
        ok = verify_with_ros(bag_path, arguments.messages) and ok

    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
