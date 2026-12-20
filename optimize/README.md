# Trajectory Optimization

往路軌跡と仮想復路軌跡を用いて，往路軌跡をオフラインで最適化するPythonスクリプト群である．
本リポジトリでは，往路のセンサデータを時間反転して生成した仮想復路を利用し，往路・復路から得られる相対位置姿勢拘束を統合することで，往路軌跡の累積誤差低減を試みる．

## Usage

分割型
```bash
python3 optimize/optimize_trajectory.py \
    --mode split \
    --forward-csv forward.csv \
    --reverse-csv reverse.csv \
    --time-metadata reverse_pointwise.bag.json \
    --output-prefix results/relative
```

非分割型
```bash
python3 optimize/optimize_trajectory.py \
    --mode roundtrip \
    --roundtrip-csv roundtrip.csv \
    --time-metadata reverse_pointwise.bag.json \
    --output-prefix results/roundtrip
```

---

## Method Overview

### 分割型：相対拘束による最適化

分割型は，往路と仮想復路を別々にSLAMして得た軌跡を使用する．

別々に推定した軌跡は，原点や初期姿勢が異なる可能性があるため，仮想復路の絶対位置姿勢は使用せず，隣接ノード間の相対変化量を拘束として利用する．

オプションで，仮想ループ拘束として追加できる．

### 非分割型：相対拘束と絶対拘束による最適化

非分割型は，往路と仮想復路を連続再生し，同一のSLAM実行から得た往復軌跡を使用する．

往路区間と復路区間が同一座標系で表されるため，相対拘束に加えて，対応する往路ノードと仮想復路ノードの絶対位置姿勢差を拘束として使用できる．

目的関数は，概念的には次の拘束で構成される．

1. 往路の隣接ノード間相対拘束
2. 仮想復路の隣接ノード間相対拘束
3. 対応する往復ノード間の絶対位置拘束
4. 任意の絶対姿勢拘束
5. 任意の仮想ループ拘束
