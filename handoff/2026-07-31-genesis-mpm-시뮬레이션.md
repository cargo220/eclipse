# Genesis World 갯벌 MPM 시뮬레이션 핸드오프

> 작성: 2026-07-31 | 브랜치: `ley` | 상태: 조사 완료, 구현 미착수

## 1. 목표

TARS 갯벌 구조 로봇의 **바퀴-갯벌 상호작용**을 MPM(Material Point Method)으로
시뮬레이션하여, 트랙션 데이터 보강·주행 전략 검증·RL 훈련 환경으로 활용한다.

Isaac Sim/Lab에는 MPM 솔버가 없어, **Genesis World**를 물리 연구·프로토타이핑
도구로 선정. 배포·검증·ROS2 통합은 Isaac Sim과 역할 분담.

## 2. 현재 상태

| 항목 | 상태 |
|---|---|
| Genesis World 조사·분석 | ✅ 완료 |
| `sand_wheel.py` 예제 확인 (TARS와 직접 유사) | ✅ 확인 |
| Lee 하드웨어 평가 | ✅ 완료 |
| NVIDIA 드라이버 설치 | ❌ 대기 (다른 세션 작업 후 재시작) |
| `pip install genesis-world` | ❌ 미실행 |
| 프로토타입 구현 | ❌ 미착수 |
| ROS2 브리지 | ❌ 미착수 |

## 3. Genesis World 핵심 정보

- **설치**: `pip install genesis-world` (Python 3.10~3.13, PyTorch 사전 설치)
- **GitHub**: https://github.com/Genesis-Embodied-AI/Genesis (29.7k stars, Apache-2.0)
- **문서**: https://genesis-world.readthedocs.io (MPM 전용 페이지 아직 404)
- **구조**: Python 라이브러리, 미들웨어 없음. `scene.step()` 루프로 직접 구동.
- **MPM 솔버**: 네이티브. 재료: Sand, ElastoPlastic(von Mises), Elastic, Snow, Liquid, Muscle
- **핵심 예제**: `examples/coupling/sand_wheel.py` — Rigid 바퀴 4개 + MPM 과립 커플링, **CPU 백엔드 동작 확인**

### 백엔드
```python
gs.init(backend=gs.cpu)   # CPU (소규모 프로토타입)
gs.init(backend=gs.gpu)   # CUDA GPU (대규모 병렬)
```
- **GPU+CPU 하이브리드 불가** — 단일 백엔드 선택, 전체 솔버+렌더 동일 백엔드
- 런타임 중 입자 생성(CPU) + 물리 연산(GPU) 분할 불가

### 갯벌 재료
- 기본 재료에 **cohesion(점착력) 파라미터 없음**
- 1차 전략: `ElastoPlastic`의 `yield_stress`로 점착 거동 근사 (파라미터 튜닝)
- 2차 전략: 커스텀 재료 (`Base` 상속, `_update_stress` 오버라이드)
  - Mohr-Coulomb / Drucker-Prager 구현 — 연속체역학 이해 필요
  - 난이도: 기초 있으면 2~3일, 없으면 1~2주

### ROS2
- **네이티브 ROS2 지원 없음** (코드베이스 0건)
- Python rclpy 브리지 노드 별도 작성 필요
- URDF 로드 지원 → 기존 TARS URDF 재사용 가능

## 4. Lee 하드웨어

| 항목 | 사양 | 판정 |
|---|---|---|
| CPU | i5-10300H (4C/8T, 2.5GHz) | CPU 모드 소규모 가능 |
| RAM | 16GB | 최소 충족 |
| GPU | GTX 1650 Mobile (4GB VRAM) | GPU MPM 제한적 |
| NVIDIA 드라이버 | 미설치 (nvidia-smi 실패) | 설치 필요 |

**결정: CPU 전용 전략.** 동적 도메인(moving window)으로 입자 수를 수만 개로
묶으면 i5 CPU로 충분. GPU 불필요.

## 5. 동적 도메인 (Moving Window) 접근

갯벌 전체가 아니라 **로봇 주변 1~2m만** MPM 그리드로 유지:

- 로봇 이동 시 도메인도 따라 이동
- 뒤에서 나간 입자 재활용, 앞에 새 입자 배치
- 입자 총량 항상 수만 개 수준 → CPU로 스텝당 수 초 이내

### Genesis 확인 포인트 (Phase 1에서 검증)
- `MPMOptions`의 `lower_bound`/`upper_bound`가 `scene.build()` 시점 고정인지,
  런타임 이동 가능한지
- 고정 시 우회:
  1. **로봇 원점 고정 + 지형을 뒤로 흘려보내는 방식** (풍동 실험) ← 우선 검토
  2. 주기적 scene rebuild (비용 확인 필요)

## 6. 단계별 계획

| 단계 | 내용 | 기간 추정 |
|---|---|---|
| **Phase 0** | NVIDIA 드라이버 설치, `pip install genesis-world`, `sand_wheel.py` CPU 실행 확인 | 1일 |
| **Phase 1** | TARS URDF 로드 + MPM ElastoPlastic 지형 프로토타입. 동적 도메인可行性 확인. 바퀴-지형 커플링 검증 | 2~3일 |
| **Phase 2** | 갯벌 재료 튜닝: yield_stress, friction_angle을 실차 토양 데이터(전단강도, 함수비)와 대조 | 1~2주 |
| **Phase 3** | ROS2 브리지 작성: Genesis 센서(접촉력, IMU) → ROS2 토픽. 기존 EKF 파이프라인 연결 | 1주 |
| **Phase 4** | RL 훈련 또는 데이터 보강: Genesis 시뮬 → 트랙션 데이터 생성 → 실차 데이터와 결합 | 지속 |

## 7. 알려진 리스크·한계

1. **갯벌 점착성**: 기본 재료에 cohesion 없음. ElastoPlastic 근사가 부정확할 수 있음
2. **CPU 성능**: i5-10300H에서 MPM 10k+ 입자 실시간보다 느림. 프로토타입 검증용
3. **CPU 멀티스레드 버그**: 4스레드가 1스레드보다 느린 이슈 (Genesis #3092)
4. **접촉 안정성**: 복잡한 접촉에서 미끄러짐/글리치 보고
5. **문서 부족**: MPM 전용 페이지 404, 예제 코드가 실질적 학습 자료
6. **동적 도메인**: Genesis가 런타임 도메인 이동을 지원하는지 미확인

## 8. Isaac Sim vs Genesis 역할 분담

| 용도 | 도구 |
|---|---|
| 물리 연구·프로토타이핑 (MPM 갯벌-바퀴) | **Genesis World** |
| 배포·검증·sim-to-real (ROS2, 시각 충실도) | Isaac Sim/Lab |
| RL 훈련 (대규모 병렬) | Genesis (경량) 또는 Isaac Lab (생태계) |

## 9. 다음 세션에서 할 일

1. NVIDIA 드라이버 설치 (Lee 확인 후)
2. `pip install genesis-world`
3. `sand_wheel.py`를 CPU 백엔드로 실행
4. TARS URDF(`src/eclipse_pkg/urdf/robot.urdf`)로 교체 테스트
5. `MPMOptions` lower/upper_bound 런타임 변경 가능 여부 확인
6. 결과에 따라 동적 도메인 또는 풍동 방식 결정

## 10. 참고 파일

| 파일 | 위치 |
|---|---|
| Genesis 분석 메모 | `memo/2026-07-31-genesis-world-분석.md` (gitignore) |
| 세션 기록 메모 | `memo/2026-07-31-세션기록.md` (gitignore) |
| TARS URDF | `src/eclipse_pkg/urdf/robot.urdf` |
| 실차 검증 핸드오프 | `handoff/2026-07-31-실차검증.md` |
| Genesis 예제 (설치 후) | `examples/coupling/sand_wheel.py` |
| Genesis MPM 재료 (설치 후) | `genesis/engine/materials/MPM/` |
