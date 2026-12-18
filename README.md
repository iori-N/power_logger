# power_logger

## ESP32・INA228 電力計測

[受信処理](power_logger/power_logger_node.py) がシリアルデータを読み取る。達古武湖版の bme_common_msgs と組み合わせてビルドし、`ros2 launch power_logger power_logger.launch.py` で起動する。

| トピック | メッセージ型 | 内容 |
|---|---|---|
| /power_log | Ina228Measurement | センサーごとの測定データ |
| /power_logger/raw | PowerLoggerRaw | 受信行と未完了の断片 |
| /power_logger/session | PowerLoggerSession | セッション情報 |

2台分の測定は共通の `/power_log` に流れる。収録前に `ros2 topic echo /power_log` で両方の識別情報を確認する。解析用に生データとセッションも一緒に記録する。

```bash
ros2 bag record /power_log /power_logger/raw /power_logger/session
```
