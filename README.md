# LSMCL (Line Segment Monte Carlo Localization)

## 概要
LSMCLは、2Dレーザスキャンと線分マップを用いたモンテカルロ局所化（Particle Filter）ノードです。ROS 2対応で、RViz上で粒子群の可視化や線分マップの表示が可能です。

---

## 特徴
- 線分マップCSVからマップ読み込み
- LiDARスキャンを利用した粒子フィルタによる局所化
- RVizで粒子群の可視化
- `/initialpose` トピックで初期位置設定可能
- リサンプリング自動実行（有効粒子数閾値）

---

## パラメータ

| パラメータ名 | デフォルト | 説明 |
| --- | --- | --- |
| `map_file` | `""` | 線分マップCSVファイルパス |
| `num_particles` | `100` | 粒子数 |
| `init_x` | `0.0` | 初期X座標 |
| `init_y` | `0.0` | 初期Y座標 |
| `init_yaw` | `0.0` | 初期Yaw角 |
| `sigma_pos` | `0.2` | 位置ノイズ標準偏差 |
| `sigma_yaw` | `0.1` | ヨーノイズ標準偏差 |
| `resample_threshold` | `0.5` | リサンプリング閾値（有効粒子比） |
| `laser_sigma` | `0.1` | LiDARセンサモデルσ |
| `laser_skip_steps` | `10` | ビーム間引き間隔 |
| `base_tf_frame` | `"base_link"` | ロボットTFフレーム |

---

## トピック

### 購読 (Subscribe)
- `/scan` (`sensor_msgs/msg/LaserScan`) : LiDARスキャン
- `/initialpose` (`geometry_msgs/msg/PoseWithCovarianceStamped`) : 初期位置設定

### 配信 (Publish)
- `/particles` (`geometry_msgs/msg/PoseArray`) : 粒子群
- `/map` (`visualization_msgs/msg/Marker`) : 線分マップ（RViz用）
- TF (`map` → `base_link`) : 推定姿勢

---

## CSVマップ形式
1行目はヘッダ（スキップされます）。  
各行は以下の形式で線分を表現：
```

x1, y1, x2, y2

```

例：
```

x1,y1,x2,y2
0.0,0.0,1.0,0.0
1.0,0.0,1.0,1.0

````

---

## 使用例

### ノード起動
```bash
ros2 run lsmcl lsmcl_node --ros-args -p map_file:=/path/to/map.csv
````

## RViz設定例

* Fixed Frame: `map`
* `/map` Markerで線分マップ表示
  mapトピックはDurability PolicyにTransient Localを設定
* `/particles` PoseArrayで粒子群表示
* 2D Pose Estimateで初期位置を設定可能

![alt text](image.png)

## 初期位置設定

```bash
ros2 topic pub /initialpose geometry_msgs/msg/PoseWithCovarianceStamped '{pose: {pose: {position: {x: 1.0, y: 2.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}'
```

---

## リサンプリング

* 有効粒子数 `n_eff / num_particles < resample_threshold` の場合、自動的に実行
* 離散分布に従ったリサンプリング

---

## 注意点

* マップは必ず線分形式で用意してください
* LiDARスキャンは `/scan` トピックに配信される必要があります
* 初期化前にスキャンが届くと `Waiting for initialization...` と表示されます


