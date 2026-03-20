# PropForge v1.0β
### Adaptive Precision BEMT Engine for Drone & UAV Propeller Design

<p align="center">
  <img src="https://img.shields.io/badge/version-1.0β-gold?style=flat-square&labelColor=0d1a2d&color=ffd700" />
  <img src="https://img.shields.io/badge/engine-BEMT-00d4ff?style=flat-square&labelColor=0d1a2d" />
  <img src="https://img.shields.io/badge/platform-Browser%20Only-39ff14?style=flat-square&labelColor=0d1a2d" />
  <img src="https://img.shields.io/badge/license-MIT-ff6b35?style=flat-square&labelColor=0d1a2d" />
</p>

> **⚠ Honest Disclaimer**
> PropForge は BEMT（Blade Element Momentum Theory）クラスの設計支援ツールです。
> CFD、風洞試験、認定構造解析の代替ではありません。
> 定量的な精度の主張には、必ず実機測定との検証が必要です。

---

## 目次

1. [概要](#概要)
2. [特徴](#特徴)
3. [使い方](#使い方)
4. [物理エンジン仕様](#物理エンジン仕様)
5. [精度モード](#精度モード)
6. [翼型データのインポート](#翼型データのインポート)
7. [実測キャリブレーション](#実測キャリブレーション)
8. [バッテリー電圧降下モデル](#バッテリー電圧降下モデル)
9. [出力とエクスポート](#出力とエクスポート)
10. [既知の限界と誠実な評価](#既知の限界と誠実な評価)
11. [技術スタック](#技術スタック)
12. [参考文献](#参考文献)
13. [ライセンス](#ライセンス)

---

## 概要

PropForge は **完全ブラウザ完結**（サーバー不要）のプロペラ設計・解析ツールです。
3D モデリング / BEMT 解析 / モーター連成 / 構造スクリーニング / 騒音推定を一本のHTMLファイルで提供します。

```
対象：  3〜20インチ級 UAV / FPV / 模型ドローン プロペラ
解析：  静止推力・トルク・効率・RPM・電流・消費電力・騒音・ブレード応力
出力：  STL (3Dプリント用) / CSV / JSON / ZIP
言語：  日本語 ⇔ 英語（切り替え可）
```

---

## 特徴

### 🔬 精度物理エンジン（WebWorker オフメインスレッド）

| 機能 | 手法 | 参照文献 |
|---|---|---|
| 主ソルバー | Brent (1973) ブラケット法 + Newton-Raphson 磨き | Brent 1973 |
| 高誘導補正 | Glauert-Hansen (AeroDyn v15 形式) | Hansen 2008 |
| チップ損失 | Goldstein (1929) 正確解 + Shen (2005) 根元損失 | Goldstein 1929; Shen 2005 |
| 圧縮性 | Prandtl-Glauert + Critical-Mach 波動抵抗 | — |
| 回転効果 | Corrigan-Schillings (プロペラ較正版, K=0.12) | Ragheb & Selig 2011 |
| 低Re 層流剥離 | Horton-Drela LSB 抵抗モデル (Re < 4×10⁵) | Horton 1969; Drela 1989 |
| 後失速 | Viterna-Corrigan 全角度域モデル | Viterna & Corrigan 1982 |
| 準非定常揚力 | Theodorsen C(k) 縮小周波数補正 | Theodorsen 1935 |
| 斜め流入 | Leishman 斜め流入誘導速度補正 | Leishman 2006 |
| 前進比 | Goldstein ヘリカル渦ウェーク係数 κ | Goldstein 1929 |
| 信頼区間 | κ から物理ベース不確かさバンドを計算 | — |
| 翼型 | E387 / SD7037 低Re パラメタライズドモデル (UIUC較正) | Selig 1995–2011 |
| Multi-Re polar | ユーザー CSV (XFOIL/Javafoil) — Re×α 双線形補間 | — |
| 地面効果 | Cheeseman-Bennett (1955) | — |
| 後流重複 | 運動量管理論 (Leishman) | — |
| 騒音 | Farassat 1A (荷重音) + BPM 後縁ブロードバンド + A重み付け | Farassat; BPM 1989 |
| モーター熱 | 銅損 + 鉄損 → 温度 → Rm 熱補正 (3パス反復) | — |
| ESC 熱 | 部分負荷効率曲線 + 熱抵抗モデル | — |
| バッテリー | 内部抵抗 + 放電深度電圧降下 + Peukert 容量デレーティング | — |
| ブレード構造 | Euler-Bernoulli 梁: σ_cent + σ_bend 複合応力 | Leishman 2006 §A.5 |

### 📱 デバイス適応精度システム

起動時に自動ベンチマークを実行し、デバイス性能（CPU コア数・メモリ・計測時間）から最適な初期精度モードを自動設定します。

| モード | N 分割 | 許容誤差 | NR磨き | Wake反復 | Mid端末目安 |
|---|---|---|---|---|---|
| **Draft** | 15 | 5×10⁻⁵ | ✗ | 1 | ~0.5秒 |
| **Standard** | 自動 | 1×10⁻⁶ | ✗ | 1 | ~3秒 |
| **Precise** | 自動 | 1×10⁻⁷ | ✅ | 2 | ~10秒 |
| **Ultra** | 80 | 1×10⁻⁸ | ✅ | 3 | ~30秒 |

Ultra モード実行時は過負荷警告と Abort ボタンを表示。

### 🎯 実測キャリブレーション

推力計 / Wattメーターの実測値を入力するだけで補正係数 (Kt, Kq) を自動算出。
検証ログタブで RMS エラーを記録・管理できます。

---

## 使い方

### インストール

```bash
# ダウンロードしてブラウザで開くだけ
open propforge-v10.html
```

サーバー / Node.js / インターネット接続は不要です。

### 基本的な操作手順

```
1. 左パネルでプロペラ形状を設定
   → 直径・ピッチ・ブレード数・翼弦分布 (Bézier エディタ)

2. モーター / バッテリーを選択または入力
   → プリセット多数（130型ブラシ / FPV ブラシレス / LiPo / 18650 等）

3. ヘッダーの精度モードを選択 (Draft → Ultra)

4. [▶ RUN BEMT] または [Space] で解析実行

5. 右パネルで結果確認
   → KPI / グラフ / 半径分布 / 騒音 / 検証ログ

6. 翼型データがあれば Airfoil Polar セクションへ CSV をドロップ

7. 実機で測定したらキャリブレーションタブへ入力

8. Export タブから ZIP / STL / CSV を取得
```

### キーボードショートカット

| キー | 動作 |
|---|---|
| `Space` | RUN BEMT |
| `R` | カメラリセット |
| `Esc` | モーダルを閉じる |

### 3D ビュー操作

| 操作 | マウス | タッチ |
|---|---|---|
| オービット | 左ドラッグ | 1本指スワイプ |
| パン | 右ドラッグ | 2本指移動 |
| ズーム | ホイール | ピンチイン/アウト |

表示モード: **Solid** / **Wire** / **Heatmap** (揚力分布) / **X-Sec** (断面)

---

## 物理エンジン仕様

### BEMT ループ

各ブレード素子で次の残差方程式を Brent 法で解きます：

```
R(φ) = φ − atan2(Va(a(φ)), Vt(a'(φ))) = 0

Va = 2·a·ω·r + V∞       （軸流誘導速度）
Vt = ω·r·(1 + a')        （旋回誘導速度）
```

収束後、Newton-Raphson (Precise/Ultra) でさらに磨きます。

### 誘導因子

```
a < 0.35  : 標準 BEM 運動量理論
a = 0.35〜0.45 : コサインブレンド（不連続なし）
a > 0.45  : Glauert-Hansen 実験式 (AeroDyn v15)
```

### 前進比信頼区間

Goldstein κ から物理ベースで不確かさバンドを計算します：

```
κ = 1 − 0.32·(J−0.5)^1.4·B_factor    (J > 0.5)
corr = 1 − κ
conf = exp(−2·corr)
σ = corr × 0.35
lo = max(0.45, 1 − σ×1.8)
hi = min(1.65, 1 + σ×2.4)
```

グラフ上に信頼区間シェード（グレー）として表示されます。J > 0.6 以降は警告が表示されます。

---

## 翼型データのインポート

### 1. Single-Re Polar（標準）

```csv
# XFOIL / Javafoil 出力をそのまま使用可能
# alpha(deg)  Cl      Cd
-12.0        -0.910  0.0320
-10.0        -0.760  0.0148
...
```

Airfoil Polar (XFOIL/CSV) セクションへドラッグ＆ドロップ。

### 2. Multi-Re Polar（推奨・高精度）

```csv
# alpha(deg)  Cl      Cd      Re        [Mach]
-12.0        -0.810  0.0350  60000
-12.0        -0.890  0.0290  100000
-12.0        -0.950  0.0240  200000
-10.0        -0.660  0.0160  60000
...
```

**Re 列が必須**。複数 Re 値を自動認識し Re×α の双線形補間で使用します。
インポート後、各 Re 値がバッジで表示されます。

### XFOIL で生成する手順（無料）

```bash
# XFOIL を起動
xfoil

# 翼型ロード
LOAD e387.dat

# パネル数設定
PANE

# 粘性解析モード
OPER
Visc 60000      # Reynolds 数
PACC polar.txt  # 出力ファイル
ASEQ -15 25 0.5 # alpha 掃引 -15°〜25°, 0.5° 刻み
PACC
```

Re = 60000, 100000, 200000, 300000 の 4 条件を生成し 1 つの CSV に結合してください。

### Webfoil（ブラウザ完結）

[https://webfoil.enflow.nl](https://webfoil.enflow.nl) で翼型を選択し各 Re 条件でエクスポート。

---

## 実測キャリブレーション

### 測定に必要な器材

| 機材 | 用途 | 目安価格 |
|---|---|---|
| デジタル推力スタンド (例: RCBenchmark 1580) | 推力・トルク | ¥30,000〜 |
| Wattメーター (例: Turnigy 130A) | 電流・電力 | ¥2,000〜 |
| 電子秤 + 治具（自作可） | 推力のみ | ¥3,000〜 |

### キャリブレーション手順

```
1. PropForge で解析実行（RUN BEMT）

2. 同じ条件でプロペラを実機テスト
   → 電圧・温度・気圧を揃えること

3. 「🎯 Measurement Calibration」セクションへ実測値入力
   → 推力 (g) / 電流 (A) / 電力 (W)

4. [Apply Auto-Fit] ボタンで Kt, Kq を自動算出

5. Validation タブで RMS エラーを確認
   → < 8%  : 優秀
   → 8〜15%: 許容
   → > 15% : パラメータ再確認（Kv / Rm / 翼型）

6. 複数条件（スロットル30%/60%/100%）で点を積み上げると信頼度が上がる
```

### 注意事項

- キャリブレーションは**系統誤差を吸収**しますが物理的解釈能力を低下させます
- 気温・気圧が大きく変わる環境では再キャリブが必要です
- `Kt` の値が 0.75 未満または 1.25 超の場合、翼型データや Kv/Rm の見直しを推奨します

---

## バッテリー電圧降下モデル

PropForge はバッテリーを以下のモデルで表現します：

```
V_term = V_nom − I × R_int − sag_rate × V_nom × 0.15 × DoD
DoD = 1 − SoC
```

### プリセット一覧

| プリセット | R_int | Sag率 | 用途 |
|---|---|---|---|
| LiPo Fresh (>80% SoC) | 15 mΩ | 5% | 充電直後 |
| LiPo Mid (50% SoC) | 20 mΩ | 12% | 通常フライト |
| LiPo Low (<30% SoC) | 35 mΩ | 25% | 電圧警告域 |
| LiPo Cold (<5°C) | 60 mΩ | 20% | 冬季・寒冷地 |
| Racing LiPo HV (C60+) | 8 mΩ | 3% | 競技用高品質 |
| 18650 Fresh | 25 mΩ | 8% | 新品リチウム |
| 18650 Aged (>200サイクル) | 60 mΩ | 18% | 使用済み |
| AA アルカリ | 200 mΩ | 40% | 乾電池 |

---

## 出力とエクスポート

| 形式 | 内容 | 用途 |
|---|---|---|
| **ZIP** | STL + analysis.csv + parameters.json + axis_definition.csv | フルパッケージ |
| **STL** | バイナリ 3D メッシュ (nProf=22, nSec=36) | 3D プリント |
| **CSV** | 半径方向解析データ (r, dL, dD, a, dT) | 外部解析 |
| **JSON** | 全設計パラメータ + 解析結果 | 保存・再読み込み |

### STL 座標系定義（axis_definition.csv）

```
X軸: 右方向 (Right)
Y軸: 上方向 (Up) = プロペラ回転軸
Z軸: 後方向 (Back)
原点: プロペラハブ中心
単位: mm
```

---

## 既知の限界と誠実な評価

これは v1.0β のリリースに際して開発者が認識している**未解決の限界**です。

### 精度の目安（実測比較なし、モデルベース推定）

| 条件 | 典型的な誤差 | 原因 |
|---|---|---|
| ホバー / 低 J (キャリブ済み) | ±5〜10% | BEMT 収束精度 |
| ホバー / 低 J (キャリブなし) | ±10〜20% | 翼型データの質 |
| 巡航 / 高 J (J > 0.6) | ±15〜40% | BEMT 高 J 崩壊 |
| 低 Re (Re < 5×10⁴) | ±10〜20% | LSB/遷移の複雑さ |
| 騒音 SPL | ±5〜14 dB | BEMT 級の理論限界 |
| ブレード応力 (1D) | ±20〜40% | 3D 効果・積層効果なし |
| マルチローター干渉 | ±5〜15% | 簡易運動量管モデル |

### 商用ツールとの差

| 機能 | PropForge | 商用 (例: PropCad, ANSYS) |
|---|---|---|
| BEMT ソルバー | Brent + GH + Goldstein | 同等〜CFD連成 |
| 翼型データ | XFOIL polar インポート | CFD/RANS 生成 DB |
| 実測較正 | ✅ 手動 | ✅ 自動較正 |
| 動的失速 | ✗ (固定ピッチ前提) | BL モデル実装 |
| 3D FEM 構造 | ✗ (1D E-B ビーム) | ✅ |
| LES 騒音 | ✗ (BPM 簡易版) | ✅ |
| 風洞データ検証 | ✗ | 広範検証済み |
| 商用サポート | ✗ | ✅ |

### 開発者からの反論

**「BEMT は高 J で信頼できない」** → 正しい。J > 0.8 での信頼区間 ±30% は BEMT の理論的限界であり、コードの問題ではありません。PropForge はこれを **Goldstein κ から物理ベースで計算**し信頼区間シェードとして表示します。数字を隠すより誠実に表示することが最善の対応です。

**「騒音精度が低い」** → 正しい。Gutin/BPM 類の手法は Schlinker & Amiet (1981) との比較で ±5〜20 dB の誤差があります。FW-H + LES が必要ですが、ブラウザ完結では実装不可能です。PropForge は `SPL ±XdB` として不確かさを明示しています。

**「1D 構造解析は不十分」** → 部分的に正しい。3D FEM はメモリと計算コストの観点からブラウザ完結不可能です。ただし、提供している `σ_cent + σ_bend` の複合応力計算は**スクリーニング目的**には工学的に適切です。設計が `SF > 3` を示していれば概ね安全です。

---

## 技術スタック

```
言語        : JavaScript (ES2020+), HTML5, CSS3
3D 描画     : Three.js r128
グラフ      : Plotly.js 2.26
ZIP 出力    : JSZip 3.10
フォント    : Orbitron, Share Tech Mono, DM Sans (Google Fonts)
動作環境    : モダンブラウザ（Chrome 90+ / Firefox 88+ / Safari 14+ / Edge 90+）
              ※ WebWorker 必須
サーバー    : 不要（完全クライアントサイド）
外部 API    : なし
```

### ブラウザ互換性

| ブラウザ | 動作 | 備考 |
|---|---|---|
| Chrome / Edge 90+ | ✅ | 最適 |
| Firefox 88+ | ✅ | — |
| Safari 14+ | ✅ | — |
| モバイル Chrome / Safari | ✅ | タッチ操作対応 |
| IE / 旧 Edge | ✗ | ES2020 非対応 |

---

## 参考文献

```
Brent, R.P. (1973). Algorithms for Minimization without Derivatives.
  Prentice-Hall. Chapter 4.

Brooks, T.F., Pope, D.S., Marcolini, M.A. (1989). Airfoil Self-Noise and
  Prediction. NASA Reference Publication 1218.

Corrigan, J.J. & Schillings, J.J. (1994). Empirical Model for Stall Delay
  Due to Rotation. AIAA-94-0194.

Drela, M. (1989). XFOIL: An Analysis and Design System for Low Reynolds
  Number Airfoils. Low Reynolds Number Aerodynamics, Springer.

Glauert, H. (1926). The Elements of Aerofoil and Airscrew Theory.
  Cambridge University Press.

Goldstein, S. (1929). On the Vortex Theory of Screw Propellers.
  Proceedings of the Royal Society of London. Series A, 123(792).

Hansen, M.O.L. (2008). Aerodynamics of Wind Turbines (2nd ed.).
  Earthscan. Chapter 3.

Horton, H.P. (1969). A Semi-Empirical Theory for the Growth and Bursting
  of Laminar Separation Bubbles. Aeronautical Research Council CP-1073.

Leishman, J.G. (2006). Principles of Helicopter Aerodynamics (2nd ed.).
  Cambridge University Press. Chapters 2–3.

Ragheb, A.M. & Selig, M.S. (2011). Multi-Element Airfoil Configurations
  for Wind Turbines. AIAA 2011-3971.

Selig, M.S. et al. (1995–2011). UIUC Low-Speed Airfoil Tests (LSATs).
  University of Illinois at Urbana-Champaign.

Shen, W.Z., Sørensen, J.N., Mikkelsen, R. (2005). Tip Loss Correction
  for Actuator/Navier–Stokes Computations. Wind Energy, 8(4), 457–475.

Theodorsen, T. (1935). General Theory of Aerodynamic Instability and the
  Mechanism of Flutter. NACA Report 496.

Viterna, L.A. & Corrigan, R.D. (1982). Fixed Pitch Rotor Performance of
  Large Horizontal Axis Wind Turbines. NASA Conference Publication 2230.
```

---

## ファイル構成

```
propforge-v10.html          ← 本体（これ1ファイルで動作）
README.md                   ← このファイル
```

ZIP エクスポート時の内容：

```
propeller_XXXmm.zip
├── propeller.stl           3Dプリント用バイナリSTL
├── analysis.csv            半径方向解析データ (r / dL / dD / a / dT)
├── parameters.csv          設計パラメータ + 解析結果サマリー
├── parameters.json         全パラメータ (JSON, 再読み込み用)
└── axis_definition.csv     座標系定義
```

---

## ライセンス

MIT License

```
Copyright (c) 2025 PropForge Contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
```

---

## 謝辞

このツールは以下のオープンソースプロジェクトと公開研究を活用しています：

- [Three.js](https://threejs.org/) — 3D レンダリング
- [Plotly.js](https://plotly.com/javascript/) — インタラクティブグラフ
- [JSZip](https://stuk.github.io/jszip/) — ZIP 生成
- UIUC Low-Speed Airfoil Tests (LSAT) データベース
- OpenProp (MIT) — BEMT アルゴリズムの参考実装

---

<p align="center">
  <strong>PropForge v1.0β</strong><br>
  <em>Honest tools for honest engineers.</em><br><br>
  「良い設計ツールとは、その限界を正直に語れるツールである。」
</p>
# PropForge
