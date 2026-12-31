# C++ 기반 Multi-AMR 경로 계획 및 교착상태(Deadlock) 제어 시뮬레이터

물류 창고 환경에서 여러 대의 AMR이 서로 부딪히거나 좁은 통로에서 멈추지 않고 이동할 수 있도록, C++17로 경로 계획(`A*`)과 시간-공간 예약 기반 교통 제어 로직을 직접 구현해 본 개인 프로젝트입니다.

- **개발 기간**: 2026.12 ~ 진행 중
- **사용 기술**: `C++17`, `Python (OpenCV, Pandas, Matplotlib)`, `Ubuntu 22.04`, `Git`
- **추후 확장**: 작업 할당(`Task Allocation`), `ROS 2 Humble` 연동

---

## 1. 시뮬레이션 데모 & 성능 비교

![Multi-AMR Demo](multi_amr_demo.gif)

![Benchmark Comparison](benchmark.png)

### 8대 동시 주행 통행량·병목 히트맵 (`fleet_heatmap.cpp`)
![8-Robot Traffic Heatmap](heatmap.png)

### 작업 할당 및 6건 연속 배달 데모 (`task_allocation.cpp`)
![Task Allocation Demo](task_demo.gif)

### A* 경로 + Pure Pursuit 바퀴 제어 연동 (`pure_pursuit_demo.py`)
![Pure Pursuit Demo](pursuit_demo.gif)

#### 동적 긴급도 점수 기반 양보 우선순위 (임의 가중치 설정)
고정 번호(`A > B > C`) 대신, 교차로에서 마주칠 때 매 순간 아래 기준으로 **긴급도 점수**를 계산해 점수가 낮은 로봇이 정지 양보하도록 설정해 보았습니다.

| 평가 항목 | 조건 및 임의 점수 | 설정 이유 |
| --- | --- | --- |
| **배터리 긴급도** | `<= 25%`: **+100점**, `<= 45%`: **+30점** | 통로 한가운데 방전 정지(마비) 예방 |
| **적재 상태** | `LOADED` (짐 실음): **+40점**, `EMPTY`: **0점** | 화물 흔들림 방지 및 빈 로봇의 가벼운 양보 |
| **남은 거리** | `max(0, (15 - 남은거리) × 2)` (최대 **+30점**) | 도착 직전 로봇을 먼저 보내 길목 빠르게 비우기 |
| **동점 처리** | 점수 동일 시 로봇 번호(`A < B < C`) | 영구 교착(Deadlock) 방지 |

- **실제 테스트 결과 (`./amr_demo 42` + `pure_pursuit_demo.py`)**:
  - `[step 28]` 로봇 B (`50점`: 배터리 `30` + 거리 `20`, `EMPTY`) → 로봇 C (`53점`: 적재 `40` + 거리 `13`, `LOADED`)에게 양보 정지
  - `[step 55]` 로봇 A (`18점`: 거리 `18`, `EMPTY`) → 로봇 C (`59점`: 적재 `40` + 거리 `19`, `LOADED`)에게 양보 정지
  - 기존 고정 ID 방식에서는 꼴찌였던 로봇 C가 적재 상태(`LOADED`) 가중치 덕분에 우선 통과하며 선반 충돌 0건으로 `3/3` 안전 완주 (`99`스텝)

| 테스트 조건 | 작업 완료율 | 충돌 / 데드락 횟수 | 로봇별 스텝 (A / B / C) |
| --- | --- | --- | --- |
| 기본 A*만 적용 (제어 없음) | 0% (실패) | 2회 | 9 / 9 / 10 |
| 교통 제어 (`Time-Space A*`) 적용 | 100% (3/3대) | 0회 | 9 / 11 / 13 |

---

## 2. 파일 구성

- `GridMap.hpp` : 2D 창고 격자 지도 (`0`: 이동 가능, `1`: 선반/장애물)
- `AStar.hpp` : 8방향(직진 `10`, 대각선 `14`) 및 모서리 스침 방지 조건을 적용한 단일 로봇 최단 경로 탐색기
- `TrafficManager.hpp` : 시간 축(`t`)과 제자리 대기(`0, 0`)를 포함한 `TimeSpaceAStar` 및 `ReservationTable`
- `main.cpp` : 제어 전/후 충돌 횟수 비교, 랜덤 지도·돌발 장애물 재계획·충전소 복귀 시뮬레이션
- `task_allocation.cpp` : 6개 물류 주문(Pick→Drop)을 가장 가까운 유휴 로봇 3대에게 자동 배정 및 연속 처리
- `fleet_heatmap.cpp` : 로봇 8대 동시 주행 시뮬레이션 및 통행량(`traffic_map.csv`), 대기(`wait_map.csv`) 로그 생성
- `visualize.py` : `OpenCV`를 이용해 로봇 3대의 이동·회피 애니메이션 및 `multi_amr_demo.gif` 생성
- `analyze.py` : `Pandas`/`Matplotlib`으로 전/후 비교 그래프(`benchmark.png`) 생성
- `heatmap.py` : `Matplotlib`으로 8대 동시 주행 통행량 및 병목 히트맵(`heatmap.png`) 생성
- `pure_pursuit_demo.py` : 관제(`A*`) 경로를 `linear, angular` 바퀴 제어(Pure Pursuit)로 추종하는 자율주행 시뮬레이션 및 `pursuit_demo.gif` 생성

---

## 3. 실행 방법

```bash
# 1. C++ 시뮬레이터 빌드 및 실행
g++ -std=c++17 -O2 main.cpp -o amr_demo
./amr_demo

# 2. OpenCV 실시간 애니메이션 (r: 다시 재생, q: 종료)
python3 visualize.py

# 3. 데모 GIF 및 성능 비교 그래프 생성
python3 visualize.py gif
python3 analyze.py
```
