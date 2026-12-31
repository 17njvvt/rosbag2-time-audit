# rosbag2-time-audit

Read a finalized rosbag2 SQLite recording on a laptop without a ROS installation. Check recorder time separately from message header time. The report uses channel numbers by default.

**Python 3.10+ · Standard library only · MIT**  
Download the repository and open a terminal in its root. Use `python bag_audit.py --help` to see all options. On Windows, `py -3` can replace `python`.

## Quick start

```console
python example.py demo.db3
python bag_audit.py demo.db3
python bag_audit.py demo.db3 --factor 2 --out audit.json
```

The six synthetic rows contain **one repeated timestamp, one backwards step and one long gap**. The example builds a minimal SQLite test fixture with CDR prefixes. It is not a playable sensor recording.

## Reading a report

| Field | Meaning |
| --- | --- |
| record | SQLite timestamps in message insertion order |
| header | Leading stamp of a supported CDR message, or null if unsupported |
| invalid_headers | Prefixes that could not be decoded on an eligible channel |
| backwards / repeated | Negative / zero adjacent intervals |
| positive_p95_ms | Nearest-rank 95th percentile of strictly positive intervals |
| long_gaps | Intervals strictly above the factor times the positive median, default factor 1.5 |
| rate_hz | Intervals per second over a positive span, null if time went backwards or span is zero |

For a split bag, pass files explicitly in recording order, e.g. `python bag_audit.py run_0.db3 run_1.db3`. Confirm the order in metadata.yaml. Do not combine unrelated runs. A missing split can create an apparent gap. Header statistics skip undecodable prefixes, so adjacent valid stamps can span a missing message.

## Boundaries

- Use closed, checkpointed files only. Immutable SQLite reads ignore active writes and pending WAL changes. MCAP and compressed storage are unsupported.
- Reads at most 12 payload bytes per message and retains timestamp arrays in memory. Sorting for exact percentiles takes additional memory. Only Header-first types in `STAMPED` are decoded. No full-message validation.
- `--names` opts into original topic names and types. Reports omit source paths. Error text on the local console can contain paths. Review reports before sharing.
- A gap is a screening flag. It does not establish packet loss, latency or physical clock synchronization. Exit 0 means the report was generated, including reports with anomalies. Exit 2 indicates a usage or processing error.

[ROS 2 storage and recording reference](https://github.com/ros2/rosbag2)

## 中文使用说明

按上方三条命令生成合成样例、查看检查结果并另存报告。只处理已结束写入且完成检查点的 SQLite DB3 文件。多分片按采集顺序逐个传入。默认隐藏源路径、话题名和消息类型，使用 `--names` 才显示话题及类型。记录时间与消息头时间分别统计。长间隔只提示复查，不能据此判定实际丢包。

## Development

Run `python -B -m unittest discover -v` from the repository root. See [contribution notes](CONTRIBUTING.md) and [license](LICENSE).

本项目使用 Python 3.10 或更高版本，无需安装第三方依赖。在项目根目录运行以上命令。请只在反馈中提供可公开的最小合成示例。
