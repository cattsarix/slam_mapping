# slam_mapping

ROS2 Humble launch 패키지. Intel RealSense D435i (RGB-D + IMU) 입력에서 RTAB-Map을 돌려 매핑 / 위치추정을 수행. 실제 SLAM 코드는 `rtabmap_*` 패키지가 담당하고, 이 패키지는 D435i 환경에 맞는 파라미터를 묶어 launch만 제공.

---

## 무엇을 하는가

세 가지 launch:

| Launch | 모드 | 입력 | 산출물 |
|---|---|---|---|
| `mapping.launch.py` | 라이브 매핑 | D435i USB 직결 | 새 `.db` 생성 |
| `mapping_from_bag.launch.py` | bag 재생 매핑 | rosbag (RGB+depth+IMU) | 새 `.db` (회귀 테스트용) |
| `localization.launch.py` | 위치추정만 | D435i + 사전 `.db` | TF (`map → odom → camera_link`), `.db` 변경 안 함 |

세 launch 공통 노드 구성:

```
RealSense 노드 ─┬─ /camera/camera/color/image_raw
                ├─ /camera/camera/aligned_depth_to_color/image_raw
                ├─ /camera/camera/color/camera_info
                └─ /camera/camera/imu (raw)
                        │
                        ▼
              imu_filter_madgwick → /imu/data (orientation 포함)
                        │
                        ▼
        rgbd_sync → rgbd_odometry → /odom + TF (odom→camera_link)
                        │
                        ▼
                    rtabmap (SLAM core)
                        │
                ┌───────┴───────┬───────────────┐
                ▼               ▼               ▼
              /map      /rtabmap/cloud_map    .db (SQLite)
        (OccupancyGrid)   (PointCloud2 RGB)
```

---

## 사용 알고리즘

RTAB-Map (Real-Time Appearance-Based Mapping) — graph-based RGB-D SLAM. 이 패키지가 활성화하는 핵심 컴포넌트:

### Visual Odometry (`rgbd_odometry`)

- **F2M (Frame-to-Map)**: 매 frame을 누적된 local feature map에 정합. F2F (Frame-to-Frame) 보다 drift 작음. (`Odom/Strategy 0`)
- **3D-3D Procrustes registration**: RGB-D depth 정보 직접 활용. PnP (`EstimationType 1`) 보다 RGB-D 환경에서 robust. depth pixel 두 frame을 3D 점으로 변환 후 SVD로 transform 추정. (`Vis/EstimationType 0`)
- **Feature**: GFTT detector + BRIEF descriptor (`Kp/DetectorStrategy 6`, `Vis/FeatureType 6`). Vocabulary는 incremental dictionary로 학습.
- **Matching**: FLANN nearest neighbor + ratio test 0.8 (`Vis/CorNNType 1`, `Vis/CorNNDR 0.8`)
- **RANSAC**: 300 iterations, inlier distance 0.1m
- **IMU prior**: madgwick filter의 `/imu/data` orientation을 motion guess + gravity 정렬에 사용 (`Mem/UseOdomGravity true`, `wait_imu_to_init true`)

### Mapping (`rtabmap` SLAM core)

- **Memory management**: STM (Short-Term Memory, 30 keyframe) + WM (Working Memory) + LTM (Long-Term Memory, SQLite). `Mem/IncrementalMemory true`
- **Keyframe 추가 임계**: 5cm 또는 3° 이동 시 (`RGBD/LinearUpdate 0.05`, `RGBD/AngularUpdate 0.05`)
- **Loop closure**: Bayesian filter + Proximity-based detection. `RGBD/ProximityBySpace true`로 재방문 시 loop closure 잡음. `Rtabmap/LoopThr 0.11`
- **Pose graph optimization**: g2o + Huber robust kernel, max 20 iterations (`Optimizer/Strategy 1`, `Optimizer/Robust true`). gravity constraint sigma 0.3 rad (`Optimizer/GravitySigma 0.3`)

### Grid / 점군 생성

- 2D occupancy grid: 5cm cell, depth ray-tracing으로 free space 명시 (`Grid/CellSize 0.05`, `Grid/RayTracing true`)
- 3D pointcloud: depth로 생성, 1/4 decimation (`Grid/3D true`, `Grid/DepthDecimation 4`)
- ground vs obstacle 분리: normal segmentation, max ground angle 45° (`Grid/NormalSegmentation true`, `Grid/MaxGroundAngle 45`)
- `Grid/RangeMax 5.0`m (D435i depth 신뢰 범위), `Grid/RangeMin 0.3`m
- `Grid/MaxObstacleHeight 1.8`m (천장 무시)

### IMU 처리

- D435i IMU (200Hz raw) → `imu_filter_madgwick` (gain 0.1, no magnetometer) → `/imu/data` (orientation 포함)
- world frame: ENU (East-North-Up)
- madgwick output을 RTAB-Map의 IMU prior로 입력
- `wait_imu_to_init true`: SLAM 시작 시 IMU 안정 orientation 받을 때까지 대기 → 좌표계 gravity-align

---

## 의존성

```bash
sudo apt install \
  ros-humble-rtabmap-ros \
  ros-humble-imu-filter-madgwick \
  ros-humble-realsense2-camera \
  ros-humble-realsense2-description
```

ROS2 Humble + Ubuntu 22.04. D435i는 USB 3.0 포트에 직결.

---

## 빌드

```bash
cd ~/ros2_ws/src
git clone <this-repo> slam_mapping
cd ..
colcon build --packages-select slam_mapping --symlink-install
source install/setup.bash
```

---

## 사용

### 라이브 매핑

```bash
ros2 launch slam_mapping mapping.launch.py \
  database_path:=/path/to/output.db
```

인자:
- `database_path`: 결과 `.db` 절대 경로 (default `/home/a/maps/floor1.db`)
- `delete_db`: `true`=새로 매핑 / `false`=기존 .db 누적 (default `true`)
- `use_rviz`: RViz 추가 실행 (default `false`. `rtabmap_viz` GUI는 항상 켜짐)

### bag 재생 매핑

⚠ **`--clock` 사용 + `--loop` 금지**

bag을 `--loop`로 재생하면 한 바퀴 도는 순간 timestamp가 과거로 점프. RTAB-Map odometry는 비단조 timestamp 메시지를 reject하므로 첫 사이클 이후 모든 데이터가 버려짐.

터미널 1:
```bash
ros2 bag play <bag_dir> --clock
```

터미널 2:
```bash
ros2 launch slam_mapping mapping_from_bag.launch.py \
  database_path:=/tmp/test.db
```

내부적으로 모든 노드가 `use_sim_time=true`로 동작 → bag의 `/clock` 사용. madgwick + 3개 정적 TF (camera_color/depth/imu_optical_frame ↔ camera_link) + RTAB-Map.

### Localization

```bash
ros2 launch slam_mapping localization.launch.py \
  database_path:=/path/to/existing.db
```

차이점:
- `Mem/IncrementalMemory false` → 새 keyframe 추가 안 함 (.db 변경 없음)
- `Mem/InitWMWithAllNodes true` → 시작 시 .db의 모든 keyframe을 WM에 로드
- `RGBD/StartAtOrigin false` → .db의 좌표계 그대로 시작
- `localization=true` → rtabmap_launch가 localization 모드 노드 구성

---

## 입출력 토픽

### 입력 (RealSense / madgwick이 발행)

| 토픽 | 타입 | 비고 |
|---|---|---|
| `/camera/camera/color/image_raw` | `sensor_msgs/Image` | 640×480 BGR8, 30Hz |
| `/camera/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | depth aligned to RGB frame |
| `/camera/camera/color/camera_info` | `sensor_msgs/CameraInfo` | factory intrinsic |
| `/camera/camera/imu` | `sensor_msgs/Imu` | raw, orientation 없음 |
| `/imu/data` | `sensor_msgs/Imu` | madgwick orientation 포함 |

### 출력

| 토픽 | 타입 | 발행자 |
|---|---|---|
| `/odom` | `nav_msgs/Odometry` | rgbd_odometry |
| `/map` | `nav_msgs/OccupancyGrid` | rtabmap (2D grid) |
| `/rtabmap/cloud_map` | `sensor_msgs/PointCloud2` | rtabmap (3D RGB 점군) |
| `/rtabmap/cloud_obstacles` | `sensor_msgs/PointCloud2` | rtabmap (장애물만 분리) |
| `/rtabmap/cloud_ground` | `sensor_msgs/PointCloud2` | rtabmap (지면만 분리) |
| `/rtabmap/grid_prob_map` | `nav_msgs/OccupancyGrid` | rtabmap (probabilistic grid) |
| `/rtabmap/info` | `rtabmap_msgs/Info` | loop closure 통계 |
| `/tf` | `tf2_msgs/TFMessage` | `map → odom → camera_link` |

### 출력 파일

`<database_path>` SQLite DB. 포함:
- 모든 keyframe RGB + depth (16-bit format)
- 추출된 feature descriptor (`Mem/RawDescriptorsKept true`)
- pose graph
- vocabulary
- 2D grid + 3D 점군

`rtabmap-databaseViewer <db>`로 GUI 검사 가능.

---

## 주요 launch 인자 (rtabmap_launch include로 전달)

세 launch 모두 `rtabmap_launch.py`를 include하며 다음을 전달:

| 인자 | 값 | 의미 |
|---|---|---|
| `frame_id` | `camera_link` | 단일 카메라 환경 표준. RealSense의 `camera_color_optical_frame` 토픽 header와 chain 호환. |
| `approx_sync` | `true` | RGB와 aligned_depth 간 33ms 갭 발생 (`enable_sync=true`여도) → 정확 sync는 모든 frame reject |
| `approx_sync_max_interval` | `0.05` | 50ms 윈도우. 33ms 갭 통과시키면서 spurious match 차단 |
| `qos` | `2` (Best Effort) | RealSense는 sensor_data QoS로 발행. Reliable로 두면 매칭 안 돼서 데이터 못 받음 |
| `subscribe_rgbd` | `false` | rgbd_sync 노드를 launch가 자동으로 띄움 |
| `wait_imu_to_init` | `true` | IMU 안정 orientation 받을 때까지 SLAM 시작 대기. false면 odom 잠깐 lock-on 후 영구 lost |
| `localization` | `false` (mapping) / `true` (localization) | RTAB-Map 모드 |

---

## 파라미터 분리: `rtabmap_args` vs `odom_args`

`rtabmap_launch.py`는 두 종류의 인자를 받음:

- **`args`** (rtabmap_args): 모든 노드 (rgbd_odometry, rtabmap_slam, rtabmap_viz)에 전달
- **`odom_args`**: odometry 노드에만 추가 전달

**중요**: `Odom/*` 와 `OdomF2M/*` 파라미터는 `rgbd_odometry` 노드만 declare함. `rtabmap_slam` 노드에 같이 전달하면 `rclcpp::exceptions::ParameterNotDeclaredException` throw하면서 즉시 죽음. 결과로 `/map`, `/rtabmap/cloud_map` 절대 안 발행됨.

이 패키지는 `RTABMAP_ODOM_PARAMS` (Odom/*, OdomF2M/*) 와 `RTABMAP_PARAMS` (나머지 전부) 로 분리해서 각각 `odom_args`, `rtabmap_args`로 전달.

---

## 코드 중복 방지 (importlib)

`mapping_from_bag.launch.py` 와 `localization.launch.py` 는 `mapping.launch.py` 의 `RTABMAP_PARAMS` / `RTABMAP_ODOM_PARAMS` 를 importlib로 동적 로드:

```python
import importlib.util, os
_p = os.path.join(os.path.dirname(__file__), 'mapping.launch.py')
_spec = importlib.util.spec_from_file_location('_m', _p)
_m = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_m)
RTABMAP_PARAMS = _m.RTABMAP_PARAMS
RTABMAP_ODOM_PARAMS = _m.RTABMAP_ODOM_PARAMS
```

파일명이 `mapping.launch.py` (점 포함)이라 일반 `from mapping import ...` 가 ImportError. 과거에 `try/except: RTABMAP_PARAMS=''` 로 silently swallow되던 버그 → 모든 튜닝이 무시되고 default로 동작. 이제 importlib로 강제 로드.

---

## 알려진 함정

### "DB가 98KB만 출력됨"

지금까지 발견된 3개 버그 (전부 fix):

1. **`Odom/*` 가 SLAM 노드에 전달** → `ParameterNotDeclaredException` crash → SLAM 노드 죽음 → `/map`, `/rtabmap/cloud_map` 발행 안 됨. **해결**: `RTABMAP_ODOM_PARAMS` 분리.
2. **`from mapping import RTABMAP_PARAMS` ImportError 무시** → 모든 튜닝 무시 → RTAB-Map 디폴트로 실행, odom 실패율 71%. **해결**: importlib.
3. **`wait_imu_to_init=false`** → odom 잠깐 lock-on 후 영구 lost (visual feature 따라잡기 실패). **해결**: `true`.

### "bag으로 매핑하면 첫 사이클 후 멈춤"

`ros2 bag play --loop` 사용 시 timestamp 역행 → odometry가 비단조 메시지 reject. **`--clock` 사용 + `--loop` 금지**.

### "회전 중 맵이 기울어짐"

빠른 회전에서 madgwick filter 응답 지연 → roll/pitch ±10° 흔들림. 검증 중인 대응:
- `madgwick gain` 0.1 → 0.15
- `madgwick zeta` 0 → 0.005 (gyro bias drift 보정 ON)
- IMU rate gyro 200 → 400Hz, accel 100 → 250Hz (D435i 최대)
- 최후: `rs-imu-calibration_tool.py` (Intel 공식, 5분짜리 IMU 재캘)

---

## 라이선스

MIT — `package.xml` 참고
