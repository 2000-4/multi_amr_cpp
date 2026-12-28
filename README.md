# C++ 기반 Multi-AMR 경로 계획 및 교착상태(Deadlock) 제어 시뮬레이터

물류 창고 환경에서 여러 대의 AMR이 서로 부딪히거나 좁은 통로에서 멈추지 않고 이동할 수 있도록, C++17로 경로 계획(`A*`)과 시간-공간 예약 기반 교통 제어 로직을 직접 구현해 본 개인 프로젝트입니다.

- **개발 기간**: 2026.12 ~ 진행 중
- **사용 기술**: `C++17`, `Python (OpenCV, NumPy)`, `Ubuntu 22.04`, `Git`
- **추후 확장**: `Pandas / Matplotlib` 성능 분석, `ROS 2 Humble` 연동

---

## 1. 파일 구성

- `GridMap.hpp` : 2D 창고 격자 지도 (`0`: 이동 가능, `1`: 선반/장애물)
- `AStar.hpp` : 8방향(직진 `10`, 대각선 `14`) 및 모서리 스침 방지 조건을 적용한 단일 로봇 최단 경로 탐색기
- `TrafficManager.hpp` : 시간 축(`t`)과 제자리 대기(`0, 0`)를 포함한 `TimeSpaceAStar` 및 `ReservationTable`
- `main.cpp` : 로봇 3대(`A`, `B`, `C`)의 충돌 없는 경로를 계산해 `map.csv`, `paths.csv`로 저장
- `visualize.py` : `OpenCV`를 이용해 로봇 3대의 이동 및 회피 과정을 실시간 2D 애니메이션으로 시각화

---

## 2. 실행 방법

```bash
# 1. C++ 시뮬레이터 빌드 및 실행 (map.csv, paths.csv 생성)
g++ -std=c++17 -O2 main.cpp -o amr_demo
./amr_demo

# 2. OpenCV 2D 애니메이션 확인 (r: 다시 재생, q: 종료)
python3 visualize.py
```

---

## 3. 테스트 결과 요약

| 테스트 조건 | 작업 완료율 | 충돌 / 데드락 횟수 | 비고 |
| --- | --- | --- | --- |
| 기본 A*만 적용 (제어 없음) | 실패 | `t=5`에서 정면 충돌 | 로봇 B가 A와 4번 줄에서 맞부딪힘 |
| 교통 제어 (`TimeSpaceAStar`) 적용 | 100% (3/3대) | 0회 | 로봇 A `9칸`, B `11칸`(우회), C `13칸` 안전 통과 |
