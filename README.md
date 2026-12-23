# Daekhon | 대곤 AMR 카메라 도킹과 자동 충전

**v84 · SEER AMR · RealSense / OpenCV · VDA5050 · Microsoft SQL Server**

대곤 설비가 SQL에 목적지를 기록하면 Lab2M 제어 프로그램이 자율이동로봇(AMR)에 작업을 전달합니다. 일반 목적지는 지도 경로로 이동하고, **`Dock`** 요청은 충전 설비 앞에서 카메라로 위치를 맞춘 뒤 충전 상태까지 확인합니다. 배터리 잔량이 낮을 때는 자동 충전 서비스가 같은 도킹 절차를 시작할 수 있습니다.

## 도킹 시연

[![대곤 AMR이 도킹 설비에 접근해 간격을 좁히고 정지하는 장면의 빠른 미리보기](docs/media/docking-preview.gif)](docs/media/daekhon-docking.mp4)

**[▶ 대곤 도킹 영상 원본 열기 · MP4 · 58초](docs/media/daekhon-docking.mp4)**

위 미리보기는 원본을 빠르게 재생한 GIF입니다. 원본 기준 0 ~ 20초에는 차체가 설비 쪽으로 접근하고, 20 ~ 39초에는 중앙 가이드와의 간격이 줄어듭니다. 후반부에는 차체가 한 번 더 전진한 뒤 멈춥니다. 이 영상에서 볼 수 있는 것은 차체의 움직임입니다. 실제 충전 여부는 아래의 `charging` 피드백으로 확인합니다.

## 세 기능이 연결되는 방식

| 기능 | 입력 | 완료를 판단하는 기준 |
| --- | --- | --- |
| [카메라 도킹](seer_client/src/seer_client/docking_action.py) | 마커 영상, 저장한 기준 자세, 도킹 방식 | 방식별 위치·각도 오차와 정지 조건을 확인합니다. |
| [자동 충전](seer_client/src/seer_client/auto_charge.py) | 배터리 잔량(SOC), 현재 위치, 작업 상태 | 충전 시작은 실제 충전 신호로 확인합니다. 상한 SOC에 도달하면 충전 종료를 처리합니다. |
| [SQL 브리지](seer_client/src/seer_client/sql_bridge.py) | `TB_AMR`의 이동 요청과 목적지 | 일반 이동은 도착과 정지, `Dock`은 도킹 작업 종료와 충전 확인을 거쳐 완료를 기록합니다. |

```mermaid
flowchart TD
    S["대곤 설비 · TB_AMR"] --> B["SQL 브리지"]
    B -->|일반 목적지| N["SEER 경로 이동"]
    B -->|Dock| D["카메라 도킹 작업"]
    A["자동 충전 · Low SOC"] --> P{"충전 지점에 정차 중인가?"}
    P -->|예| C["현재 위치에서 충전 시작"]
    P -->|아니요 · 카메라 모드| D
    D --> M["접근 지점 이동과 마커 정렬"]
    M --> T["방식별 접촉 및 정지 확인"]
    T --> F["현재 충전 신호 확인"]
    C --> F
    F --> H["충전 유지와 High SOC 감시"]
    F -->|SQL Dock 성공| R["SQL 완료 보고 후 ACK 대기"]
    N -->|도착 및 정지| R
```

다이어그램은 정상 경로를 보여줍니다. SQL과 자동 충전이 같은 로봇에 도킹을 동시에 요청하면 [작업 조정 모듈](seer_client/src/seer_client/dock_coordination.py)이 진행 중인 작업의 결과를 공유합니다. 두 번째 요청이 충전기 준비나 접근 주행을 다시 시작하지 않도록 합니다.

## 1. 카메라 도킹

### PREVIEW에서 기준 자세 저장하기

카메라 화면의 **정답**은 작업자가 원하는 도킹 위치에서 저장한 마커의 기준 자세입니다. 지도상의 절대 좌표와 별개로, 카메라에서 마커를 바라본 상대 위치와 각도를 저장합니다.

1. 대상 로봇과 카메라를 선택하고 **PREVIEW**에서 마커 ID, 크기, 영상 방향과 카메라 보정값을 확인합니다.
2. 사용할 방식의 기준 위치에서 마커가 안정적으로 검출되는지 확인한 뒤 정답을 저장합니다. 예를 들어 3번은 핀 삽입 직전, 5번은 진입 전과 완전 삽입 후 두 위치가 필요합니다.
3. **LIVE**에서 사용할 방식과 저장한 기준이 일치하는지 확인합니다. 미리보기용 선택과 실제 주행에 쓰는 선택은 따로 저장됩니다. LIVE는 실물 주행 명령을 보낼 수 있습니다.

로봇별 `marker-targets/` 아래에 방식별 기준 파일을 분리해 저장합니다. 2번의 완전 삽입 기준을 3번의 진입 전 기준으로 대신 사용하지 않습니다. 카메라 장착 위치, 회전, 마커 크기나 보정값이 바뀌면 기준을 다시 확인하세요.

### 현재 자세와 기준 자세 비교

OpenCV가 ArUco 마커의 모서리를 검출하고 PnP로 카메라 기준의 상대 자세를 계산합니다. 제어기는 **현재 측정값에서 저장한 기준값을 뺀 오차**를 사용합니다.

| 화면 값 | 의미 | 정렬 중 용도 |
| --- | --- | --- |
| `ΔX` | 좌우 편차(mm) | 마커 중심에 맞도록 주행 방향을 보정합니다. |
| `ΔZ` | 전후 거리 편차(mm) | 접근 단계와 최종 정지 지점을 판단합니다. |
| `ΔYaw` | 수평 회전각 편차(°) | 차체가 도킹 설비와 이루는 각도를 보정합니다. |

[기준 자세 모듈](seer_client/src/seer_client/marker_target.py)에 정의된 기본 허용 오차는 X 1.5mm, Z 1.0mm, Yaw 1.0°입니다. 실제 적용값은 로봇별 설정을 확인하세요. 이 수치는 소프트웨어 판정 기준이며 실측 정밀도를 보증하지 않습니다. Y축은 진단에 사용합니다.

미리보기는 마커가 잠시 사라져도 직전 값을 화면에 남길 수 있습니다. 이때 표시된 과거 값이나 관심 영역(ROI)의 대략적인 거리만으로 정렬을 통과시킬 수 없습니다. 제어기는 새 PnP 측정값과 정지 상태를 확인합니다.

### 도킹 방식 선택

| WebUI 방식 | 동작 |
| --- | --- |
| 1 · 기존 도킹 | LiDAR와 카메라를 함께 사용해 접근합니다. |
| 2 · 카메라 정렬 | 완전 삽입 위치에서 저장한 기준 자세에 맞춰 정지합니다. |
| 3 · 직진 삽입 | 핀 진입 전 자세를 맞추고 충전 출력을 확인한 뒤 목표 `ΔZ`까지 직진합니다. SQL Dock의 기본 방식입니다. |
| 4 · 핀 삽입 보정 | 진입 후에도 `ΔX`와 각도를 보정하면서 핀을 삽입합니다. |
| 5 · 2단계 도킹 | 1차 기준에 정렬하고 충전 준비를 거쳐 2차 완전 삽입 기준까지 이동합니다. |
| 6 · 재접근 | 설정한 `ΔZ`까지 접근한 뒤 한 번 복귀하고 최종 위치로 다시 도킹합니다. |
| 7 · 시작각 정렬 | 지도상에 저장한 시작 각도를 먼저 맞춘 뒤 3번 절차를 진행합니다. |

**3번에서 충전 신호가 먼저 들어오면** 제어기는 설정한 최종 `ΔZ`와 정지 조건을 계속 확인합니다. 반대로 차체가 목표에서 멈춰도 `charging=true`를 확인하지 못하면 도킹·충전 작업은 성공으로 끝나지 않습니다.

[마커 검출](seer_client/src/seer_docking/vision.py) · [저속 접근과 조향](seer_client/src/seer_client/marker_creep.py) · [최종 자세 판정](seer_client/src/seer_client/final_marker_pose.py) · [도킹과 충전 순서](seer_client/src/seer_client/dock_charge.py)

## 2. 자동 충전

자동 충전은 배터리 잔량의 **하한(Low SOC)**과 **상한(High SOC)**을 따로 사용합니다. 예를 들어 하한 70%, 상한 80%로 설정하면 69%에서 충전을 요청할 수 있고, 충전 중 75%가 되어도 유지합니다. 80%에 도달하면 종료를 처리합니다. 이 예시는 실행 인자의 기본값을 사용한 것으로 현장 설정에 따라 달라집니다.

| 단계 | 프로그램이 확인하는 내용 |
| --- | --- |
| 시작 판단 | 최신 SOC가 하한 이하인지, 자동 충전이 켜져 있는지, 다른 작업이 진행 중인지 확인합니다. 오래되거나 유효하지 않은 배터리 값은 다시 조회합니다. |
| 현재 위치 확인 | 지정 충전 지점(CP)에서 정차한 상태가 확인되면 그 자리에서 충전을 시도합니다. 위치가 불확실하면 재확인을 기다립니다. |
| 충전 지점으로 접근 | `classic`은 충전 지점으로 이동합니다. `dock_charge`는 접근 지점(랜드마크)과 선택한 카메라 방식을 이용해 정렬과 접촉을 진행합니다. |
| 충전 확인 | 기본 할당에서 DO2는 충전 제어 출력이고 DO5는 도킹 상태 출력입니다. 실제 충전은 AMR 배터리 API 1007의 `charging` 값으로 확인합니다. |
| 유지와 종료 | 충전 신호가 끊기거나 SOC 갱신이 멈추면 감시 기록을 남깁니다. 상한 SOC에 도달하면 충전 출력을 해제하고, 출발 요청이 오면 충전기와 도킹 출력을 정리한 뒤 이동을 준비합니다. |

**충전이 시작되지 않을 때** · WebUI에서 충전 판단 사유, 최신 SOC 수신 시각, 충전 CP, 접근 랜드마크, 실제 DO2와 `charging`을 차례로 확인하세요. 저잔량 상태로 CP에 정차한 경우에는 [제자리 재시도](seer_client/src/seer_client/low_soc_cp_retry.py)가 적용될 수 있습니다. 카메라 도킹 오류가 잠긴 경우에는 실패 원인과 실물 위치를 확인해야 합니다.

[배터리 피드백](seer_client/src/seer_client/charge_feedback.py) · [충전 유지 감시](seer_client/src/seer_client/verified_charge_keep.py) · [방전 위험과 통신 이상 기록](seer_client/src/seer_client/discharge_supervision.py)

## 3. MS SQL Server 연동

기본 연동 대상은 `DB_AMR.dbo.TB_AMR`이며 제공된 [테스트 스키마](MSSQL_AMR_BRIDGE_SCHEMA.sql)는 `amr_id='Lab2m'` 행을 준비합니다. SQL 브리지는 이 행을 주기적으로 읽어 대곤 설비의 요청을 확인하고, AMR 상태와 수행 결과를 같은 행에 기록합니다.

### 컬럼별 역할

| 컬럼 | 기록 주체 | 의미 |
| --- | --- | --- |
| `amr_id` | 초기 구성 | 로봇과 연결할 행의 기본 키 |
| `amr_move` | 대곤 설비 | `1`이면 요청, `0`이면 요청 해제 |
| `amr_targetP` | 대곤 설비 | 지도상의 목적지 이름 또는 예약어 `Dock` |
| `amr_docking` | 대곤 설비 | `1`이면 새 이동·도킹 요청을 차단하는 인터록 |
| `amr_moving` | Lab2M | 이동 또는 도킹 작업 진행 상태. 도킹 중 잠깐 멈춰도 유지됩니다. |
| `amr_move_complete` | Lab2M | 정상 완료 후 대곤 설비가 확인할 때까지 유지하는 응답 |
| `amr_currentP` | Lab2M | 현재 위치 이름 |
| `amr_charge` | Lab2M | 배터리 잔량(%). 충전 중 여부는 별도 피드백으로 판정합니다. |

### 한 건의 요청과 응답

1. **연결 직후** · 브리지는 `amr_move=0`, 빈 `amr_targetP`, `amr_moving=0`인 중립 상태를 먼저 확인합니다. 이전 세션에 남은 요청은 바로 실행하지 않습니다.
2. **요청** · 대곤 설비가 `amr_docking=0`에서 목적지를 지정하고 `amr_move=1`을 설정합니다. `amr_docking`은 도킹을 시작하는 스위치가 아닙니다.
3. **수행** · 일반 목적지에는 SEER 경로 이동을 요청합니다. `Dock` 요청에는 WebUI의 **SQL Dock 도킹 방식**에서 선택한 3~7번 중 하나로 `seerCameraDock` 작업을 발행하고 작업 ID를 추적합니다.
4. **완료** · 일반 이동은 목표 도달을 연속 확인하고 정차한 뒤 완료됩니다. `Dock`은 해당 작업이 `FINISHED`이고 결과에 실제 충전 확인이 있어야 `amr_moving=0`과 `amr_move_complete=1`을 함께 기록합니다. 실패·취소·시간 초과만으로 완료를 올리지 않습니다.
5. **수신 확인(ACK)** · 대곤 설비가 `amr_move=0`과 빈 `amr_targetP`를 기록하면 Lab2M이 `amr_move_complete`를 0으로 되돌립니다. 이후 다음 요청을 구분할 수 있습니다.

**예시 · 정상적인 `Dock` 1회**  
아래 값은 흐름을 설명하기 위한 예시입니다. `amr_docking`은 이 예시에서 0으로 유지됩니다.

| 시점 | `amr_move` | `amr_targetP` | `amr_moving` | `amr_move_complete` |
| --- | --- | --- | --- | --- |
| 대기 | 0 | 빈 값 | 0 | 0 |
| 설비 요청 | 1 | `Dock` | 0 | 0 |
| 도킹 수행 | 1 | `Dock` | 1 | 0 |
| 충전 확인 후 ACK 대기 | 1 | `Dock` | 0 | 1 |
| 설비 ACK 처리 후 | 0 | 빈 값 | 0 | 0 |

### 상태만 조회하기

```sql
SELECT amr_id, amr_move, amr_targetP, amr_docking,
       amr_moving, amr_move_complete, amr_currentP, amr_charge
FROM [DB_AMR].[dbo].[TB_AMR]
WHERE amr_id = 'Lab2m';
```

브리지 로그에서 `SQL_STARTUP_COMMAND_BLOCKED`는 연결 전 요청이 남아 있음을, `MOVE_REJECT_DOCKING`은 인터록이 켜져 있음을 뜻합니다. `DOCK_SENT` 이후 결과가 없다면 해당 작업 ID의 카메라 상태와 `WAIT_CHARGING` 여부를 확인하세요.

## 4. Windows에서 시작하기

1. **실행 환경** · Windows용 64비트 Python 3.11~3.14를 준비합니다. [설치 스크립트](install_windows.bat)는 프로젝트의 `.venv`와 [의존성](requirements.txt)을 구성합니다. 카메라 도킹에는 NumPy, OpenCV contrib, RealSense SDK의 Python 패키지가 필요합니다. SQL 연결에는 `pyodbc`와 SQL Server용 ODBC 드라이버가 필요합니다.
2. **로컬 설정** · [WebUI 실행 코드](seer_client/run_webui.py)는 `seer_client/webui_credentials.toml`의 `[webui]` 설정 또는 `SEER_WEBUI_USERNAME`과 `SEER_WEBUI_PASSWORD` 환경 변수를 사용합니다. 파일의 계정값이 환경 변수보다 우선합니다. SQL 메뉴에서 서버, 인증 방식, DB, 테이블, 로봇 ID와 실제 연결할 AMR을 확인합니다.
3. **실행 방식** · 아래 표의 실행 인자와 저장된 로봇 설정을 함께 확인합니다. WebUI 기본 주소는 [127.0.0.1:9010](http://127.0.0.1:9010/)입니다.
4. **첫 확인** · 장비와 분리된 시험 환경에서 SQL 조회 결과와 중립 상태, 로봇별 충전 설정, 카메라 PREVIEW 순으로 확인합니다. LIVE 도킹과 SQL 명령은 실제 로봇을 움직일 수 있습니다.

| 실행 파일 | 시작할 때 전달하는 옵션 |
| --- | --- |
| [START_WEBUI.bat](START_WEBUI.bat) | [기본 실행 스크립트](START_WEBUI_MSSQL_WINDOWS_AUTH.bat)를 호출해 `--auto-charge --charge-cp CP7`을 전달합니다. |
| [START_WEBUI_SAFE_SQL_TEST.bat](START_WEBUI_SAFE_SQL_TEST.bat) | `--auto-charge` 인자를 생략합니다. SQL을 읽기 전용으로 제한하거나 실물 주행을 차단하는 실행 모드는 아닙니다. |

> **기존 로봇을 다시 연결할 때**  
> 동일 IP의 저장값이 있으면 `seer_client/runtime/robots.toml`에 있는 자동 충전 활성화 여부, CP, SOC 기준 등이 실행 인자보다 우선할 수 있습니다. 실행 전 저장값과 대상 IP를 확인하고 실행 후에는 WebUI의 적용값을 대조하세요. v84의 위 실행 스크립트들은 외부 WebUI Watchdog을 시작하지 않습니다. [내부 Adapter 복구](seer_client/src/seer_client/adapter_recovery.py)는 별도로 동작합니다.

## 개발 참고

[카메라 통합 테스트](seer_client/tests/test_camera_docking_integration.py) · [자동 충전 테스트](seer_client/tests/test_auto_charge.py) · [SQL 요청·응답 테스트](seer_client/tests/test_sql_bridge_tb_amr.py) · [SQL과 자동 도킹 동시 요청 테스트](seer_client/tests/test_auto_sql_dock_sync_v41.py)

현장별 계정과 접속 정보가 담긴 `webui_launch_config.json`, `seer_client/webui_credentials.toml`, 로봇별 지도·로그·보정값이 담긴 `seer_client/runtime/`은 Git 추적에서 제외하세요. 로봇별 보정값과 레시피는 현장 복구에 필요하므로 별도로 백업하세요.
