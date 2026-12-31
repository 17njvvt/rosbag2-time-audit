# rosbag2-time-audit

**v0.1.0 · Python 3.10+ · MIT** | [Tests](https://github.com/17njvvt/rosbag2-time-audit/actions/workflows/test.yml) | [中文说明](#中文说明)

Inspect timestamp quality in finalized ROS 2 recordings without installing ROS. Generate a local HTML timeline or JSON report. Compare recorder timestamps separately from supported CDR header stamps.

## Try it offline

```console
python example.py demo.db3
python bag_audit.py demo.db3 --html demo.html --out demo.json
```

Open `demo.html` in a browser. Six synthetic messages yield **one repeat, one backward step and one long gap**. These prefixes are test data, not a playable recording. Choose fresh filenames for another run. Existing outputs are never replaced.

## MCAP and split recordings

Explicit SQLite files work with the standard library. For MCAP or directory input install the optional dependencies in a virtual environment.

```console
python -m pip install -r requirements.txt
python bag_audit.py run.mcap --html timeline.html
python bag_audit.py my_bag_directory --out audit.json
python bag_audit.py run_0.db3 run_2.db3 --factor 2
```

- A directory requires rosbag2 `metadata.yaml`. Only sibling files from `relative_file_paths` are read, in listed order. Missing listed files stop the audit. Other recordings in that folder are ignored with a warning.
- Explicit files retain command-line order. Use one run and one format at a time. Numeric suffix gaps, prefix changes, overlapping time ranges, non-increasing numbers and empty parts generate warnings. Naming heuristics cannot detect every missing file. The first suffix need not be zero. Segment gaps compare the current minimum timestamp with the last nonempty segment's maximum.
- SQLite messages use insertion ID order. MCAP uses the [MCAP Python reader](https://mcap.dev/docs/python/mcap-apidoc/mcap.reader) with log-time sorting disabled, in-file uncompressed, Zstandard or LZ4 chunks and available CRC checks. Recorder time is log_time. Externally compressed files are unsupported. Only channels with messages are returned for MCAP.
- Close the recorder and checkpoint SQLite first. Use trusted, stable files. Timestamps and sorted intervals require memory proportional to the number of messages. SQLite reads only 12 payload bytes per row. MCAP decompression also needs memory for chunks and messages.

## Reading format v2

| Field | Meaning |
| --- | --- |
| record / header | Per-channel recorder and optional decoded timestamp statistics |
| repeated / backwards | Zero / negative adjacent intervals in input order |
| positive_median_ms / positive_p95_ms | Median / nearest-rank 95th percentile of positive intervals |
| long_gaps | Intervals strictly above the positive median times the factor (default 1.5) |
| rate_hz | Intervals per second over a positive span, null on regression or insufficient span |
| invalid_headers | Undecodable CDR prefixes on supported message types |
| segments / warnings | Split boundaries and input quality flags |
| timelines | Tracks in channel order, each using 96 equal-width bins on the clock's shared relative axis |
| common_span_ms | Intersection length of populated channel ranges, ignoring holes, null for fewer than two tracks |

A teal bin means at least one timestamp. Compare only streams on the same clock. Each panel has its own origin. Channel identity is topic, schema name and encoding. This utility does not estimate synchronization, latency or packet loss. A long gap flags a place to investigate. The header parser only reads the leading stamp for the allowlist in `STAMPED`. Invalid headers are skipped, which can enlarge intervals. No full message validation.

JSON defaults to stdout unless a file output is selected. Use `--names` to include topic labels. Paths are omitted and channel numbers replace names by default. Timing patterns can still identify runs. Review before sharing. Exit 0 means a report was generated, even with warnings. Exit 2 signals input or processing failure. Local errors may include paths.

## 中文说明

无须安装 ROS。先运行上方两条示例命令，在浏览器打开 demo.html。直接指定 DB3 文件时只需 Python 标准库。处理 MCAP 或含 metadata.yaml 的目录时，请先安装 requirements.txt 中的依赖。按录制顺序传入同一次采集的分片，工具不会按时间重排。目录清单缺片时停止，手工指定文件编号跳跃时给出警告。

报告分别绘制记录时间和消息头时间。相同面板内的通道共享时间轴，绿色表示该时间段有样本。不同面板的零点独立。共同时间范围忽略中间空洞，不代表同步精度。长间隔不能直接证明丢包。默认不显示话题名和源路径。输出使用新文件名。

## Development

Install requirements for the full suite. Run `python -B -m unittest discover -v`. The tests generate temporary data including a 64 MiB payload case and a 100,003-message case. See [contribution notes](CONTRIBUTING.md) and [license](LICENSE).
