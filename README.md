# MSF Localization Engine — MATLAB 프로토타입

> **우리 팀 (프론트엔드 융합) 범위만 격리해 검증하는 폐루프 시뮬레이터**
> 1팀(센서 전처리)과 3팀(Factor Graph)은 MATLAB 스크립트로 모킹.

## 빠른 실행

```matlab
>> cd /home/guest5/agent/dron/matlab_sim
>> main_simulation
```

끝나면 5개 Figure (3D 궤적 / 위치 오차 / 속도·자세 / 공분산 / Bias) 가 뜹니다.
터미널에는 ATE, 센서별 accept/reject 수, 백엔드 리셋 횟수가 찍힙니다.

## 시나리오 전환

`main_simulation.m` 첫 줄의 `scenario` 값을 바꾸세요.

| 값 | 설명 |
|----|------|
| `'normal'` | 4센서 정상 |
| `'gps_outage'` | 10–20 초 GPS 완전 차단 → Back-end 피드백이 드리프트 얼마나 잡는지 |
| `'vo_degrade'` | 8–14 초 VO 매칭 수 급감 → 적응형 R 이 작동하는지 |
| `'all_stress'` | 세 개 동시 |

## 파일 구성

| 파일 | 역할 | 1팀/3팀 대응 |
|------|------|--------------|
| `MsfEkf.m` | **ESKF 15-state** (우리 팀 구현) | — |
| `generateTrajectory.m` | Ground truth 궤적 (figure-8 / circle / hover) | — |
| `simulateIMU.m` | IMU specific force + 바이어스 램덤워크 | **1팀 Preintegration 입력** 흉내 |
| `simulateVO.m` | VO 포즈 + 매칭 수 메타데이터 | **1팀 VO 모듈 출력** 흉내 |
| `simulateLiDAR.m` | LiDAR 포즈 + ICP fitness | **1팀 LiDAR ICP 출력** 흉내 |
| `simulateGPS.m` | GPS + HDOP/CN0/valid | **1팀 GPS Validator 출력** 흉내 |
| `mockBackend.m` | GT 에 약한 노이즈 섞은 "최적화 결과" | **3팀 Factor Graph 출력** 흉내 |
| `main_simulation.m` | 전체 루프 오케스트레이터 | — |
| `plotResults.m` | 시각화 | — |

## EKF 구조 (MsfEkf.m 핵심)

```
Nominal state : p(3) v(3) q(4) b_a(3) b_g(3)        -> 16 값
Error state   : dp(3) dv(3) dth(3) db_a(3) db_g(3)  -> 15 (P는 15x15)
Coordinate    : NED (+Z는 아래)
Gravity       : [0;0;+9.81]

predict(a,w,dt)               : IMU propagation
updatePose(z7,R6)             : VO / LiDAR (6-DoF)
updateGPS(z3,R3)              : GPS (3-DoF position)
resetFromOptimized(p,q)       : Back-end 피드백으로 상태 리셋
adaptiveR_vo(n_match,n_nom)   : 매칭 수 기반 R 조정
adaptiveR_lidar(fitness)      : ICP fitness 기반 R 조정
adaptiveR_gps(hdop,cn0)       : GPS 품질 기반 R 조정
```

### 수치 안정성
- **Joseph form** 공분산 업데이트: `P = (I-KH)P(I-KH)' + KRK'`
- **Mahalanobis 체크** 로 outlier 자동 reject (chi-square 99%)
- 쿼터니언 업데이트 후 **정규화**

## 실무 포팅 로드맵

이 MATLAB 코드는 **프로토타입**. 실제 산출물은 C++ 입니다.

1. `MsfEkf.m` 의 predict / update 수식을 Eigen + C++ 로 직역
2. 센서 큐 (`vo_idx`, `lidar_idx`, `gps_idx`) → ROS2 콜백 + lock-free queue 로 교체
3. `mockBackend` → **GTSAM iSAM2** 실제 factor graph 로 교체 (3팀 결과)
4. `simulateIMU` 등 → 1팀이 publish 하는 실제 ROS 토픽으로 교체
5. `plotResults` → rviz2 + Foxglove 연동

## 검증 목표 (PDF 기준)

- 단기 드리프트 ≤ 1 %
- 상태 추정 ≥ 10 Hz (목표 ≥ 30 Hz)
- GPS 차단 15 초 → 드리프트 감당, 복원 시 소급 보정
- 개별 센서 비활성화 시 적응형 가중 자동 작동

## 다음 확장 아이디어

- EuRoC MAV 데이터셋 리더를 붙여 `generateTrajectory` 대체
- Monte Carlo 100 회 돌려 평균 ATE / RTE 산출
- `scenarios/` 폴더로 여러 설정 자동 배치 실행
- MATLAB Coder 로 `MsfEkf.m` → C++ 자동 변환 시도
