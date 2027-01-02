# 와이어 하네스 통합 스위트 (`wire-harness-suite`)

SolidCraft(`0.80.0+` 전용)용 3D 와이어 하네스 설계·라우팅·DRC·전개도·BOM 통합 플러그인입니다.

- **플러그인 ID**: `wire-harness-suite`
- **최신 버전**: `v1.39.5` ([Releases](https://github.com/nihaou/wire-harness-suite/releases/latest))
- **지원 호스트**: SolidCraft `0.80.0+` 전용 (31/32 엔트리 한도 준수, `0.80.0` `plugin check` 검증 완료)
- **변경 이력**: [CHANGES.md](./CHANGES.md)

### 빠른 설치 명령어 (`solidcraft-cli`)

**Windows PowerShell** (최신 릴리즈 다운로드 → 드라이런 승인 정보 확인):

```powershell
Invoke-WebRequest -Uri "https://github.com/nihaou/wire-harness-suite/releases/download/v1.39.5/wire-harness-suite-v1.39.5-install.zip" -OutFile "wire-harness-suite-v1.39.5-install.zip"
solidcraft-cli exec plugin.install '{\"path\":\"wire-harness-suite-v1.39.5-install.zip\",\"dry_run\":true}'
```

**macOS / Linux**:

```bash
curl -LO "https://github.com/nihaou/wire-harness-suite/releases/download/v1.39.5/wire-harness-suite-v1.39.5-install.zip"
solidcraft-cli exec plugin.install '{"path":"wire-harness-suite-v1.39.5-install.zip","dry_run":true}'
```

> 드라이런 결과의 `approval`, `archive`, `approve` 값을 넣어 실행하면 설치가 완료됩니다. (SolidCraft `0.80.0+`에서는 `Max plugin host calls`를 **`768` 이상**으로 설정하세요. 자세한 설명은 아래 참고.)

---

## 설치 방법

### 1. SolidCraft 데스크톱 앱에서 설치 (권장)

1. [최신 릴리즈 페이지](https://github.com/nihaou/wire-harness-suite/releases/latest)에서 **`wire-harness-suite-v1.39.5-install.zip`** (또는 `wire-harness-suite-v1.39.5.zip`)을 다운로드합니다.
2. SolidCraft를 실행한 뒤 플러그인 설정 화면을 엽니다.
   - **Windows / Linux**: `File` → `Settings` → `Plugins` (또는 `Preferences` → `Plugins`)
   - **macOS**: `SolidCraft` → `Preferences...` → `Plugins`
3. **`Install plugin...`** 버튼을 클릭하고 내려받은 `.zip` 파일을 선택합니다.
4. 권한·런타임 한도 확인 창을 승인한 뒤, 설치된 플러그인 카드의 스위치를 **켜기(Enable)** 합니다.

> **참고**: `plugin.json`에 `"updates": { "github": "nihaou/wire-harness-suite" }`가 설정되어 있어 이후 버전 업데이트 확인에 GitHub 저장소를 참조합니다.

### 2. `solidcraft-cli` 명령어로 설치 (CLI / 헤드리스)

1. 먼저 **드라이런(`dry_run: true`)** 으로 매니페스트·권한·승인 토큰을 확인합니다.

```bash
solidcraft-cli exec plugin.install '{"path":"wire-harness-suite-v1.39.5-install.zip","dry_run":true}'
```

**Windows PowerShell**에서는 따옴표 이스케이프를 아래처럼 사용하세요.

```powershell
solidcraft-cli exec plugin.install '{\"path\":\"wire-harness-suite-v1.39.5-install.zip\",\"dry_run\":true}'
```

2. 위 명령 결과에 포함된 승인 값(`approval`, `archive`, `approve`)을 넣어 실제로 설치합니다.

```bash
solidcraft-cli --keep-plugin-approvals exec plugin.install '{"path":"wire-harness-suite-v1.39.5-install.zip","approval":"<DRY_RUN_APPROVAL>","archive":"<DRY_RUN_ARCHIVE>","approve":{...}}'
```

**Windows PowerShell**:

```powershell
solidcraft-cli --keep-plugin-approvals exec plugin.install '{\"path\":\"wire-harness-suite-v1.39.5-install.zip\",\"approval\":\"<DRY_RUN_APPROVAL>\",\"archive\":\"<DRY_RUN_ARCHIVE>\",\"approve\":{...}}'
```

- 별도 플러그인 폴더를 지정하려면 `--plugins-dir <DIR>` 옵션을 추가합니다.
- **SolidCraft 0.80.0 안내**: `0.80.0` 기본 호스트 호출 천장(`max_host_calls`)은 `256`입니다. 본 플러그인은 양단 VG95234·다심 탈피 배선을 위해 `runtime.limits.host_calls: 768`을 요청하므로, `Preferences` → `Plugins`에서 **`Max plugin host calls`를 `768` 이상**(예: `1024`)으로 설정한 뒤 설치·실행하세요. (`--plugin-limits` 파일 사용 시에도 동일하게 `max_host_calls >= 768` 필요)

---

## 주요 기능

### 리본 메뉴 (4개 그룹)

#### 1. 배선 라우팅
- **`auto-spline-harness`** (원클릭 3D 스플라인): 시작·끝점 선택만으로 중력 자연 안착 / 단순 우회 / 장애물 회피 3D 배선 생성
- **`branch-harness`** (이어연결·분기·스플라이스): 기존 하네스 기반 트리 분기 및 스플라이스 구성
- **`edit-route-points`** (경로 편집·드래그·정렬): 3D 제어점 `M` 이동 편집 스케치 생성/동기화, 점 추가·삭제, 겹침 순서(아래→위) 조정, 단자 1클릭 조준, 병렬 정렬(Bunch)
- **`route-between-ports`** (포트↔포트 자동배선): 등록된 커넥터 포트 간 자동 배선
- **`route-harness`** (스케치·모서리 배선): 기존 스케치 곡선·바디 모서리 기반 배선
- **`connect-points`** (점·모서리 3D 연결선): 점·꼭짓점·모서리·면 혼합 연결선 생성

#### 2. 편집·피복·DRC
- **`edit-harness`** (하네스 규격·단자 수정): 규격, 심수, 길이, 곡률반경, 양단 단자/커넥터(암수, 쉘 크기, 회전각/CW·CCW 단계), 중력·장애물 설정 일괄 수정
- **`add-sleeve-cover`** (보호피복·그로밋·타이): 열수축 튜브, 편조 메쉬, 주름관(Loom), 테이프, 케이블타이, 마커 슬리브 추가·삭제
- **`check-harness-drc`** (하네스 DRC 검증): 굽힘반경, 간섭, 하네스별 부하 전류(`harness_currents`), 전압 강하, 절연재질별 온도 보정, EMI 선분 간 최단 거리 검사 (미검사 항목은 `INCOMPLETE`/`검사불가`로 구분, 경고색 자동 원복)
- **`route-split-cores`** (극성(+/-) 하네스): XT30/XT60/XT90 등 극성 분리 배선
- **`add-branch-core`** (극성 분기심선 추가): 기존 하네스에 개별 분기 가닥(`AddedCore`) 추가
- **`delete-harness`** (하네스 일괄 삭제): 하네스 본체·스케치·추가 가닥·기록 함께 정리

#### 3. BOM·전개도
- **`create-formboard`** (하네스 펼침 전개도): 2D/3D 펼침 전개도 및 핀아웃 표 생성
- **`export-harness-bom`** (BOM·절단 CSV 출력): 절단 길이·부품 수량·마커 CSV 출력 (`bom-export`)
- **`inspect-harness`** (하네스 길이·규격): 길이, 규격, 판정 상태 조회
- **`import-wire-netlist`** (넷리스트 CSV 배선·대조표): `작업 선택`(`netlist_mode`)으로 두 가지 모드를 지원
  - **가져오기 · 일괄 배선**: UTF-8 / 한글 엑셀 CP949 CSV 임포트, 규격별 자동 배선 분할, 전선별 색/번호/핀 기록 및 경고 검사
  - **넷리스트·3D 대조표 비교 (읽기 전용)**: 저장된 넷리스트, 붙여넣은 CSV, `bom-export` CSV와 3D 배선을 비교해 `netlist_check.csv` / 인쇄용 `netlist_check.html` 생성
- **`manage-wire-specs`** (전선 규격 관리): 기본 18종 181규격 + 사용자 커스텀 전선 규격(도체 허용 온도 포함) 등록/관리

#### 4. 커넥터·클립
- **`create-vg95234`** (커넥터·글랜드·단자대): VG95234 군용 커넥터, XT30/XT60/XT90, 글랜드, 단자대 생성
- **`register-port`** (포트·클립 등록/삭제): 배선용 포트·클립 등록 및 관리
- **`mate-connectors`** / **`unmate-connectors`**: 커넥터 결합·분리
- **`list-ports`**: 등록된 포트·클립 목록 조회

### 하네스 관리 도킹 패널
- 테이블에서 하네스를 다중 선택해 **빠른 규격·심수·외피 색상·단자·레이어(↑/↓)·부트 회전(↺/↻ 5°~90°)** 즉시 수정
- **외피 색상 변경**은 재스윕 없이 기존 바디 색상만 즉시 변경해 경로를 100% 보존
- **`경로 편집(M이동)` → 스케치 종료 시 반영 확인 팝업 자동 오픈** 및 `[반영/완료]` 실행 시 드래그 X/Y 궤적 유지 + 장애물 밀어내기 + 레이어 기준 교차 아치 + 최소 곡률반경 재라운딩 자동 적용
- `design.changed` 리스너(`sync-harness-panel`)는 도면 지문·경량 캐시 기반으로 동작해 SolidCraft 고정 `1,000,000 fuel` 한도 내에서 안전하게 동기화

---

## 권한 및 런타임 한도

| 항목 | 값 |
|---|---|
| Capabilities | `commands@0.2`, `storage@0.1`, `dialog@0.1`, `user-storage@0.1`, `ui@0.1`, `forms@0.1`, `design@0.1` |
| 파일 권한 | `bom-export` (읽기 / 쓰기) |
| 명령 그룹 | `file` |
| 엔트리 수 | `31 / 32` |
| Limits | `fuel: 2,000,000,000`, `memory_mib: 64`, `host_calls: 768`, `deadline_ms: 25,000` |

---

## 소스에서 직접 빌드

사전 준비: Rust (`wasm32-unknown-unknown` 타깃), [`wasm-tools`](https://github.com/bytecodealliance/wasm-tools)

```bash
rustup target add wasm32-unknown-unknown
cargo test
cargo build --release --target wasm32-unknown-unknown
wasm-tools component new target/wasm32-unknown-unknown/release/harness_suite.wasm -o plugin.wasm
wasm-tools validate --features component-model plugin.wasm
```

---

## 라이선스

[MIT License](./LICENSE)
