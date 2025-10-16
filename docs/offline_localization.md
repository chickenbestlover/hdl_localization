# Offline (파일 기반) HDL Localization

`hdl_localization_offline` 실행 파일을 이용하면 ROS 토픽 대신 파일로 제공되는 전역 지도, 초기 위치, 라이다 스캔을 입력으로 하여 오프라인 위치 추정을 수행할 수 있습니다. 이 문서는 필요한 입력, 실행 방법, 내부 처리 흐름을 설명합니다.

## 요구 입력

1. **전역 지도**: 사전에 구축된 포인트 클라우드 지도(PCD).
2. **초기 자세**: 초기 위치와 사원수 형태의 자세. 실행 인자로 직접 지정합니다.
3. **LiDAR 스캔**: 시간 순으로 정렬된 포인트 클라우드(PCD) 파일 집합.

## 사용 방법

패키지를 빌드한 뒤 다음과 같이 실행합니다.

```
rosrun hdl_localization hdl_localization_offline \
  --map path/to/global_map.pcd \
  --scans path/to/scan_directory \
  --trajectory output.csv \
  --init-x 0.0 --init-y 0.0 --init-z 0.0 \
  --init-qw 1.0 --init-qx 0.0 --init-qy 0.0 --init-qz 0.0 \
  --scan-period 0.1 --map-downsample 0.1 --scan-downsample 0.2
```

주요 인자 설명은 다음과 같습니다.

| 옵션 | 설명 |
| --- | --- |
| `--map` | 전역 지도 PCD 파일 경로. |
| `--scans` | `.pcd` 파일이 들어 있는 디렉터리. 파일명 순으로 처리되므로 타임스탬프 기반 정렬이 필요하면 미리 이름을 정렬하세요. |
| `--trajectory` | 추정된 궤적을 저장할 CSV 경로(기본값 `trajectory.csv`). |
| `--init-*` | 초기 위치(x, y, z)와 사원수(qw, qx, qy, qz). 반드시 모두 지정해야 합니다. |
| `--scan-period` | 연속 스캔 간 시간 간격(초). 기본값 0.1초. |
| `--start-time` | 첫 스캔의 타임스탬프 오프셋. |
| `--cool-time` | PoseEstimator가 예열 단계에서 predict를 생략하는 시간. 기본 0.5초. |
| `--map-downsample`, `--scan-downsample` | VoxelGrid 다운샘플링 해상도(0 이하이면 비활성화). |
| `--reg-method`, `--ndt-resolution`, `--ndt-neighbor`, `--ndt-neighbor-radius` | NDT 정합 설정을 세부 제어. `NDT_OMP`, `NDT_CUDA_*` 계열을 지원합니다. |

실행 결과는 `timestamp,x,y,z,qw,qx,qy,qz` 형식의 CSV로 저장되며, `evo_traj` 등 외부 도구로 시각화할 수 있습니다. 로그는 표준 출력에 각 스캔 처리 현황을 표시합니다.

## 내부 구조 개요

1. **지도 로딩 및 전처리**
   * PCD 파일을 읽고 필요하면 VoxelGrid로 다운샘플링합니다.
   * 선택한 정합 방법(NDT_OMP 또는 NDT_CUDA 변형)을 초기화하고 지도를 타깃으로 설정합니다.

2. **PoseEstimator 초기화**
   * CLI 인자로 받은 초기 위치/자세, 쿨타임을 사용해 `hdl_localization::PoseEstimator`를 구성합니다.
   * 오프라인 환경에서도 `ros::Time`을 사용하기 위해 가상의 시간 축을 생성합니다.

3. **스캔 반복 처리**
   * 스캔 디렉터리에서 `.pcd` 파일을 정렬하여 순서대로 읽습니다.
   * 필요 시 다운샘플링 후 `PoseEstimator::correct`를 호출해 지도가 기준인 정합을 수행합니다.
   * 추정된 4x4 포즈 행렬을 위치/사원수로 변환하여 CSV에 기록합니다.

이 구조는 기존 ROS 노드가 사용하는 정합 및 필터링 로직을 그대로 재사용하면서, 입력/출력만 파일 기반으로 치환하여 재현 가능한 오프라인 실험을 가능하게 합니다. 필요하면 CLI 파서를 확장해 YAML 설정 파일을 읽도록 변경하거나, IMU/odom 로그를 읽어 `predict` 단계를 활성화할 수 있습니다.

