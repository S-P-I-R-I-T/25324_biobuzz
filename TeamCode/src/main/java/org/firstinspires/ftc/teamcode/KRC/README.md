# KRC 로봇 코드

25324 BioBuzz 팀의 새 로봇 코드입니다. 이전 로봇(`KLA` 폴더)과 기능은 거의 같지만
**NextFTC v2** 구조(Robot + Mechanism + Command)로 새로 작성했습니다.

- 참고: [NextFTC 문서](https://nextftc.dev/), [13201 Hazmat BioBuzz-RI30h](https://github.com/13201Hazmat/BioBuzz-RI30h)
- 라이브러리: `dev.nextftc.v2:robot:0.3.0`, Pedro Pathing + Ivy(커맨드), Panels(`@Configurable` 실시간 값 수정)

---

## 폴더 구조

```
KRC/
├── Robot/KrcRobot.java        로봇 전체 (메커니즘 묶음 + 위치 공급 + 복합 동작)
├── Mechanisms/                하드웨어 단위 부품
│   ├── Drivetrain.java        메카넘 드라이브 (필드 기준 + 헤딩 스냅 + 슬루 리미터)
│   ├── Shooter.java           발사 모터 2개 속도 제어 (RPM)
│   ├── Intake.java            인테이크 모터
│   ├── Blocker.java           블로커 서보 (인테이크 시 닫힘 / 발사 시 열림)
│   ├── Flower.java            플라워 서보 2개 (좌우 대칭)
│   ├── Turret.java            터렛 서보 자동 조준
│   └── Hood.java              후드 서보 (지금은 고정 위치)
├── Opmodes/
│   ├── Teleop/                KRC Blue / KRC Red (공통: KrcTeleop)
│   ├── Auto/                  KRC Blue Auto / KRC Red Auto (공통: KrcAuto)
│   └── Calib/                 튜너: Shooter / Turret / Hood / Blocker / Flower
│                              (ServoTuner = 위치 서보 튜너 공통)
└── Util/
    ├── Alliance.java          진영별 목표 셀 위치
    ├── Field.java             필드 중앙선 / 중앙 데드존
    ├── PoseStore.java         오토 마지막 위치 → TeleOp으로 넘기기
    └── HubLed.java            허브 LED (평소 무지개, 발사 준비되면 초록)
```

---

## NextFTC 구조 한눈에 보기

| 개념 | 역할 | KRC에서 |
|---|---|---|
| `NextRobot` | 로봇 전체. 프로젝트에 **딱 하나**만 있어야 함. NextFTC가 자동으로 만들어서 OpMode 생성자에 넣어 줌 | `KrcRobot` |
| `Mechanism` | 하드웨어 부품. `periodic()`이 매 루프 자동 호출, **기본 커맨드**(아무것도 안 할 때 동작)를 가짐 | `Shooter`, `Intake` … |
| `NextMotor` / `NextServo` | 모터/서보 래퍼. 속도·위치 제어, 값이 바뀔 때만 하드웨어에 씀 | 모든 하드웨어 |
| Command (Ivy) | 동작 단위. `instant`(한 번), `infinite`(취소될 때까지), `sequential` / `parallel` / `deadline` 조합 | `robot.shoot()` 등 |
| `CommandGamepad` | 버튼 → 커맨드 연결 (`whileTrue`, `onTrue`, `toggleOnTrue`) | TeleOp `start()` |
| `@NextTeleop` / `@NextAutonomous` | OpMode 등록. 생성자 = INIT, `start()` = PLAY, `periodic()` = 매 루프 | Opmodes 폴더 |

**커맨드와 기본 커맨드:** 같은 메커니즘을 쓰는 커맨드가 실행되면 기본 커맨드는 잠시 멈추고,
커맨드가 끝나면(버튼을 떼면) 자동으로 기본 커맨드로 돌아갑니다.
예) 발사 버튼을 떼면 → 슈터는 예열 속도, 블로커는 닫힘, 인테이크는 정지로 자동 복귀.

> ⚠ `NextRobot`은 하나만 있어야 하므로 KLA의 `Robot`은 `@Disabled` 상태입니다.
> KLA TeleOp을 다시 쓰려면 KLA `Robot`의 `@Disabled`를 지우고 `KrcRobot`에 `@Disabled`를 붙이세요.
> (KLA 오토 `BlueFinal`/`RedFinal`은 일반 LinearOpMode라 그대로 동작합니다.)

---

## 하드웨어 설정 이름 (Driver Station Configuration)

| 이름 | 종류 | 설명 |
|---|---|---|
| `fl`, `fr`, `rl`, `rr` | 모터 | 메카넘. `fl`, `rl` REVERSE |
| `shooterL`, `shooterR` | 모터 | 발사. `shooterR` REVERSE (서로 반대로 회전) |
| `intake` | 모터 | 흡입 (REVERSE) |
| `blocker` | 서보 | 블로커 |
| `flowerL`, `flowerR` | 서보 | 플라워. `flowerR` REVERSE (대칭 동작) |
| `turret` | 서보 | Axon MAX MK2 (위치 모드) |
| `hood` | 서보 | 후드 (발사 각도) |
| `pinpoint` | I2C | goBILDA Pinpoint 오도메트리 (`pedro/Constants.java`) |

---

## 메커니즘 동작

### Drivetrain
- **왼쪽 스틱**: 필드(드라이버) 기준 이동
- **오른쪽 스틱**: 기울인 방향으로 로봇 헤딩 스냅 (KLA IMU 드라이브와 같은 방식, Pinpoint heading 사용)
- **D-pad 좌/우**: 제자리 회전 (오른쪽 스틱보다 우선)
- **감속**: LT = 느리게(`SLOW_LT`), RT = 더 느리게(`SLOW_RT`), 둘 다 = 더 더 느리게(`SLOW_BOTH`)
- **슬루 레이트 리미터**: 바퀴 파워 변화량을 초당 `SLEW_RATE_PER_SEC`로 제한 → 급가속·급반전 시 전압 강하(브라운아웃) 방지
- 기본 커맨드가 없어서 오토에서는 Pedro가 모터를 직접 제어

### Shooter
- 두 모터가 **같은 목표 RPM**을 각자 엔코더로 속도 제어 (NextFTC `NextMotor` 속도 모드)
- `파워 = kP × 오차 + kV × 목표RPM + kS`, kV·kS는 배터리 전압으로 12V 기준 보정
- 기본 커맨드: TeleOp = `IDLE_RPM` 예열, 오토 = `SHOOT_RPM` 계속 회전
- `atSpeed()`: 두 모터 모두 목표 ± `TOLERANCE_RPM` 안
- RPM = ticks/s × 60 / `TICKS_PER_REV` (KLA 1300 ticks/s ≈ 2786 RPM)

### Intake / Blocker / Flower / Hood
- **Intake**: 기본 정지, `intake()` / `outtake()` / `feed()`는 실행되는 동안만 동작
- **Blocker**: 기본 = 닫힘, 발사 커맨드가 잡고 있는 동안만 열림
- **Flower**: `flowerR`을 REVERSE로 두고 같은 값을 넣어 좌우 대칭. `init` / `open` / `close` 위치, `R_TRIM`으로 오른쪽만 미세 보정
- **Hood**: 기본 커맨드가 `Hood.POSITION`에 **고정** (TeleOp / 오토 / 슈터 튜너 모두).
  나중에 거리별 자동 조절을 붙일 때는 `hood.hold(거리 → 위치)`를 스케줄하면 되고, 그때 `MIN`~`MAX`로 제한됨
- 서보 캐시 허용오차를 0.0005로 낮춰서 튜너의 0.001 단위 변경이 실제 서보에 바로 써짐

### 복합 동작 (`KrcRobot`)
- `intakeBalls()`: 인테이크 정방향 + 블로커 닫힘
- `shoot()`: 슈터 `SHOOT_RPM` + 블로커 열림 → **두 모터가 목표 속도에 도달하면** 인테이크로 급탄
- `readyToShoot()`: 슈터 속도 OK + 터렛 추적 중 → 게임패드 진동 + LED 초록

---

## 터렛 (Turret)

### 기어비
```
서보(Axon MAX MK2) 48T ─▶ 15T          ×48/15 = 3.2  (방향 반전)
                         15T 같은 축 60T ─▶ 터렛 150T  ×60/150 = 0.4 (방향 다시 반전)

터렛 각도 = 서보 각도 × 1.28  (회전 방향은 서보와 같음)
서보 355° 전체 = 터렛 약 454° (±227°)
```
- 서보 위치 = `SERVO_CENTER + 터렛각도 / 454°`
- 0° = 로봇 정면, + = 반시계. 소프트 리밋 `MAX_TURRET_DEG`(±200°)
- 목표가 뒤로 넘어가면 ±360° 후보 중 지금 각도에서 가장 가까운 쪽을 골라 한 바퀴 도는 것 방지

### 자동 조준
- 기본 커맨드 = 진영 셀 추적 (TeleOp: Pinpoint 위치, 오토: Pedro Follower 위치)
- 로봇과 같은 쪽(`Field.HALF_LINE_Y` 기준)에 있는 셀(Garden / Flower)을 목표로 함
- **중앙 타일 데드존**: `|y − HALF_LINE_Y| < MID_ZONE_HALF_WIDTH`(기본 12in = 타일 1장 폭)이면
  목표가 두 셀 사이에서 계속 바뀌어 흔들리므로 **추적을 멈추고 마지막 각도 유지**.
  중앙 두 줄 타일 전체를 막으려면 24로.
- 서보에 엔코더가 없으므로 조립 후 `SERVO_CENTER`(정면일 때 서보 값)를 반드시 맞출 것 (`KRC Turret Tuner`).
  +각도인데 시계로 돌면 `SERVO_REVERSED = true` (각도 계산 부호만 뒤집으므로 `SERVO_CENTER`는 그대로 유효).

---

## OpMode

### TeleOp: `KRC Blue` / `KRC Red`
INIT 때 Pinpoint 로컬라이저를 만들고, 같은 진영 오토가 2분 안에 끝났으면 그 위치를 이어받습니다
(아니면 OPTIONS 위치에서 시작).

**gamepad1 (드라이버)**

| 입력 | 동작 |
|---|---|
| 왼쪽 스틱 | 필드 기준 이동 |
| 오른쪽 스틱 | 헤딩 스냅 |
| D-pad 좌/우 | 제자리 회전 |
| LT / RT / 둘 다 | 느리게 / 더 느리게 / 더 더 느리게 |
| L3 | 지금 방향을 "앞"으로 |
| OPTIONS / SHARE | 로컬라이저 위치 리셋 (로봇을 해당 모서리에 두고) |

**gamepad2 (오퍼레이터)**

| 입력 | 동작 |
|---|---|
| A (누르는 동안) | 흡입 (블로커 닫힘) |
| B (누르는 동안) | 역방향 |
| RT (누르는 동안) | 발사 (속도 도달 후 급탄) |
| D-pad 위 / 아래 | Flower 열기 / 닫기 |
| Y | 터렛 추적 끄기(정면 고정) / 다시 켜기 |
| OPTIONS / SHARE | 로컬라이저 위치 리셋 |

### Auto: `KRC Blue Auto` / `KRC Red Auto`
KLA `BlueFinal` / `RedFinal`과 같은 경로·순서입니다. 끝나면 해당 진영 TeleOp이 자동 선택됩니다.

1. 시작 위치에서 발사
2. Flower 열고 흡입하며 Flower 수집 → 대기
3. 발사 위치로 이동 → 발사
4. Flower 수집 2
5. 발사 위치로 이동 → 발사, Flower 닫기
6. 주차

- 슈터는 오토 내내 `SHOOT_RPM`으로 회전, 터렛은 이동 중에도 셀 추적
- 발사: 속도 도달(최대 `SPINUP_TIMEOUT_MS` 대기) 후 `SHOOT_TIME_MS` 동안 급탄
- 경로 좌표는 `KrcBlueAuto` / `KrcRedAuto`의 `route()`, 시간 값은 `KrcAuto`에서 수정

### Calib: `KRC Shooter Tuner`
슈터 속도 제어 튜닝용 (gamepad1, 로봇은 제자리).

| 입력 | 동작 |
|---|---|
| A | 슈터 켜기 / 끄기 |
| RT (누르는 동안) | 실제 발사 (연발 회복 확인) |
| D-pad 좌/우 | 바꿀 값 선택 (목표RPM → kV → kP → kS → kI) |
| D-pad 위/아래 | 선택 값 + / − |
| RB / LB | 스텝 ×10 / ÷10 |
| B | kV 자동 보정 (`kV ← kV × 목표 / 측정`) |
| Y | 최저 RPM / 회복 시간 기록 초기화 |

후드는 `Hood.POSITION`에 고정된 상태로 튜닝합니다.

### Calib: 서보 튜너 (`KRC Blocker / Flower / Hood Tuner`)
공통 버튼 (gamepad1, 로봇은 제자리). B로 저장하면 해당 static 값이 바로 바뀌고, 화면의 **"코드에 복사"** 줄을 .java 기본값에 옮겨 적으면 됩니다.

| 입력 | 동작 |
|---|---|
| D-pad 위/아래 | 위치 + / − |
| RB / LB | 스텝 ×10 / ÷10 (0.001 ~ 0.1) |
| D-pad 좌/우 | 프리셋 선택 |
| A | 선택한 프리셋 위치로 이동 |
| B | 지금 위치를 선택한 프리셋에 저장 |

| 튜너 | 프리셋 | 추가 버튼 |
|---|---|---|
| Blocker | `CLOSE`, `OPEN` | RT 누르는 동안 인테이크 → 닫힘 위치에서 공이 막히는지 확인 |
| Flower | `INIT`, `OPEN`, `CLOSE` | Y / X = `R_TRIM` + / − (좌우 대칭 맞추기), RT 인테이크 |
| Hood | `POSITION`, `MIN`, `MAX` | RT 누르는 동안 실제 발사 → 지금 후드 위치로 슛 확인. 튜너에서는 MIN/MAX 제한 없이 움직임 |

### Calib: `KRC Turret Tuner`
Y로 모드 전환. 배선이 당기지 않는지 보면서 천천히.

| 입력 | [서보 위치] 모드 | [터렛 각도] 모드 |
|---|---|---|
| D-pad 위/아래 | 서보 위치 + / − | 각도 + / − (+ = 반시계) |
| RB / LB | 스텝 ×10 / ÷10 | 각도 스텝 1 / 5 / 15 / 45 / 90° |
| A | `SERVO_CENTER`로 | 0°로 |
| B | 지금 위치를 `SERVO_CENTER`로 저장 | - |
| X | `SERVO_REVERSED` 토글 | `SERVO_REVERSED` 토글 |
| D-pad 좌/우 | - | `SERVO_RANGE_DEG` − / + 1° |

- 각도 모드에서 90° 명령 → 실제로 90° 도는지 확인. 덜 돌면 `SERVO_RANGE_DEG`를 줄이고, 더 돌면 늘림
  (`새 값 = 현재 × 실제각 / 명령각`)
- `AIM_OFFSET_DEG`(조준 미세 보정)는 위치 정보가 필요해서 TeleOp 중 Panels에서 조정

---

## 튜닝 순서 (처음 조립 후)

모든 `public static` 값은 **Panels에서 실시간 수정** 가능합니다.
찾은 값은 반드시 코드 기본값에 옮겨 적으세요 (앱 재시작하면 사라짐).

1. **방향 확인**: 드라이브 각 바퀴, 슈터 L/R이 둘 다 + RPM인지, 인테이크 방향
2. **슈터** (`KRC Shooter Tuner`)
   1. `TICKS_PER_REV`가 모터와 맞는지 확인 (goBILDA 1:1 = 28)
   2. kP = kS = 0 → A로 켜고 B 2~3번 → kV 완성
   3. 낮은 RPM에서만 모자라면 kS 조금씩
   4. kP를 올리며 RT 연발 → 회복이 빠르고 출렁이지 않는 값 (출렁이기 직전 값의 70%)
   5. 실제 슛으로 `SHOOT_RPM`, `TOLERANCE_RPM`, `Intake.FEED_POWER` 결정
3. **서보 위치**
   - `KRC Blocker Tuner`: `CLOSE` / `OPEN`
   - `KRC Flower Tuner`: `R_TRIM` 먼저 → `INIT` / `OPEN` / `CLOSE`
   - `KRC Hood Tuner`: `MIN` / `MAX` (기구 끝 직전) → RT로 쏴 보며 `POSITION`
4. **터렛** (`KRC Turret Tuner`): `SERVO_CENTER` (정면) → 각도 모드에서 `SERVO_REVERSED`, `SERVO_RANGE_DEG` 확인
   → TeleOp에서 빗나가면 `AIM_OFFSET_DEG`, 데드존 `Field.MID_ZONE_HALF_WIDTH`
5. **드라이브**: `SLOW_*` 감속 비율, 헤딩 스냅 `HEADING_SLOW_DEG`, 전압이 떨어지면 `SLEW_RATE_PER_SEC` 낮추기
6. **오토**: 경로 좌표와 `SHOOT_TIME_MS`, `INTAKE_WAIT_MS`

> 튜닝은 충전된 배터리(12.5V 이상)로 하세요.
