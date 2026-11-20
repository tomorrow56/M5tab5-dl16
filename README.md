# Tab5 × DL16 ロジックアナライザ表示端末

ALIENTEK DL16 を USB ホスト接続した M5Stack Tab5 で波形表示する
ESP-IDF ファームウェアの開発プロジェクト。

- 設計書: [DESIGN.md](DESIGN.md)
- プロトコル層（Phase 1 完了）: `protocol/`
  - ESP-IDF 非依存の純粋 C 実装（CRC / コマンド組立 / インターリーブ /
    RLE / 応答ストリームパーサ）
  - ホストテスト: `protocol/test/run_tests.sh`
    （参照 Python 実装から生成したゴールデンベクタと照合、76 項目）
  - テスト結果: `protocol/test/RESULTS.md`
