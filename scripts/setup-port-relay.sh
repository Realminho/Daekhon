#!/usr/bin/env bash
# 이 호스트를 경유해 외부 접속을 내부 대상으로 넘기는 TCP 포트 릴레이 1개를 systemd 로 등록한다.
#
# 왜 systemd-socket-proxyd 인가:
#   릴레이용 데몬을 새로 만들거나 socat 을 설치하지 않는다. systemd 패키지에 이미 들어 있어
#   오프라인 로봇 호스트에도 항상 존재하고, 리슨은 .socket 유닛이 잡으므로 프록시가 죽어도
#   포트가 비지 않는다(다음 접속에서 다시 뜬다).
#
# 사용:
#   scripts/setup-port-relay.sh --listen 7273 --target 192.168.3.10:7273
#   scripts/setup-port-relay.sh --listen 8080 --target 10.0.0.5:80 --dry-run
#   scripts/setup-port-relay.sh --status
#   scripts/setup-port-relay.sh --remove
#
# 릴레이는 하나만 유지한다. 다른 --listen 으로 다시 실행하면 기존 릴레이를 교체하고
# 이전 리슨 포트는 닫힌다. 여러 포트를 동시에 열어야 하면 이 스크립트를 복사하지 말고
# 유닛 이름을 템플릿(amr-port-relay@.socket)으로 바꾸는 편이 맞다.
#
# 릴레이는 암호화하지 않는다. 원문이 그대로 지나가고, 대상이 보는 접속자는 항상 이 호스트다.
set -euo pipefail

SERVICE_NAME="amr-port-relay"

UNIT_DIR="${UNIT_DIR:-/etc/systemd/system}"
SYSTEMCTL_BIN="${SYSTEMCTL_BIN:-systemctl}"
SUDO_BIN="${SUDO_BIN:-sudo}"
PROXYD_BIN="${PROXYD_BIN:-}"

SOCKET_UNIT="$SERVICE_NAME.socket"
SERVICE_UNIT="$SERVICE_NAME.service"
SOCKET_FILE="$UNIT_DIR/$SOCKET_UNIT"
SERVICE_FILE="$UNIT_DIR/$SERVICE_UNIT"

ACTION="install"
LISTEN_PORT=""
TARGET=""
DRY_RUN=0

usage() {
  sed -n '2,19p' "$0" | sed 's/^#\{1,\} \{0,1\}//'
  cat <<'USAGE'

Options:
  --listen <port>        외부가 접속할 이 호스트의 리슨 포트
  --target <host[:port]> 넘길 대상. 포트를 생략하면 --listen 과 같은 값
  --status               등록된 릴레이 상태 출력
  --remove               릴레이 제거(소켓 disable + 유닛 파일 삭제)
  --dry-run              유닛 내용과 실행할 명령만 출력, 아무것도 바꾸지 않음
  -h, --help             이 도움말
USAGE
}

die() {
  echo "오류: $*" >&2
  exit 1
}

need_value() {
  [[ -n "${2:-}" ]] || die "$1 에 값이 필요함"
}

run_privileged() {
  if [[ "$(id -u)" == "0" ]]; then
    "$@"
  else
    "$SUDO_BIN" "$@"
  fi
}

run_systemctl() {
  if [[ $DRY_RUN -eq 1 ]]; then
    echo "  [dry-run] systemctl $*"
    return 0
  fi
  run_privileged "$SYSTEMCTL_BIN" "$@"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --listen) need_value "$1" "${2:-}"; LISTEN_PORT="$2"; shift 2 ;;
    --target) need_value "$1" "${2:-}"; TARGET="$2"; shift 2 ;;
    --status) ACTION="status"; shift ;;
    --remove) ACTION="remove"; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "알 수 없는 옵션: $1" ;;
  esac
done

# ---------------------------------------------------------------- 공통 도우미

assert_port() {
  local value="$1" label="$2"
  [[ "$value" =~ ^[0-9]+$ ]] && (( value >= 1 && value <= 65535 )) \
    || die "$label 는 1~65535 정수여야 함: $value"
}

resolve_proxyd() {
  [[ -n "$PROXYD_BIN" ]] && return 0
  local candidate
  for candidate in \
      /usr/lib/systemd/systemd-socket-proxyd \
      /lib/systemd/systemd-socket-proxyd \
      "$(command -v systemd-socket-proxyd 2>/dev/null || true)"; do
    if [[ -n "$candidate" && -x "$candidate" ]]; then
      PROXYD_BIN="$candidate"
      return 0
    fi
  done

  cat >&2 <<'HINT'
[PortRelay] systemd-socket-proxyd 를 찾지 못함
  - 조회 경로: /usr/lib/systemd/systemd-socket-proxyd, /lib/systemd/systemd-socket-proxyd, PATH
  - 힌트:
    원인 후보: systemd 패키지가 없거나(비 systemd 호스트) 배포판이 다른 경로에 설치함
    설명: 릴레이는 별도 데몬 없이 systemd 에 딸려오는 systemd-socket-proxyd 로 동작함. 이 파일이 없으면 등록할 수 없음
    조치 1: 설치 여부 확인 `apt-cache policy systemd`
    조치 2: 실제 경로 탐색 `dpkg -L systemd | grep socket-proxyd`
    조치 3: 경로가 다르면 직접 지정 `PROXYD_BIN=<찾은 경로> scripts/setup-port-relay.sh --listen <포트> --target <대상>`
    확인: `PROXYD_BIN` 지정 후 --dry-run 으로 유닛 내용 재확인
HINT
  exit 1
}

write_unit() {
  local path="$1" content="$2" dir
  dir="$(dirname "$path")"
  mkdir -p "$dir" 2>/dev/null || run_privileged mkdir -p "$dir"
  if [[ -w "$dir" ]]; then
    printf '%s\n' "$content" > "$path"
  else
    local tmp
    tmp="$(mktemp)"
    printf '%s\n' "$content" > "$tmp"
    run_privileged install -m 0644 "$tmp" "$path"
    rm -f "$tmp"
  fi
}

# 등록된 유닛에서 현재 릴레이 구성을 읽는다. --status/--remove 는 인자 없이도 동작해야 함
read_installed_listen() {
  [[ -f "$SOCKET_FILE" ]] || return 0
  awk -F= '/^ListenStream=/ {print $2; exit}' "$SOCKET_FILE"
}

read_installed_target() {
  [[ -f "$SERVICE_FILE" ]] || return 0
  awk '/^ExecStart=/ {print $NF; exit}' "$SERVICE_FILE"
}

# ------------------------------------------------------------------- status

status_relay() {
  if [[ ! -f "$SOCKET_FILE" ]]; then
    echo "릴레이가 등록돼 있지 않음 (없는 파일: $SOCKET_FILE)"
    return 0
  fi

  local listen target
  listen="$(read_installed_listen)"
  target="$(read_installed_target)"
  echo "릴레이: ${listen:-?} → ${target:-?}"
  echo ""
  # 소켓 활성화라서 프록시 서비스는 접속이 없으면 inactive 다. 릴레이가 살아 있는지는
  # 소켓 유닛으로 판정해야 하며, 서비스 상태만 보면 정상인데 죽은 것으로 오진한다
  echo "소켓 (리슨 담당 · 이 값이 릴레이 상태)"
  echo "  is-active  : $("$SYSTEMCTL_BIN" is-active "$SOCKET_UNIT" 2>/dev/null || true)"
  echo "  is-enabled : $("$SYSTEMCTL_BIN" is-enabled "$SOCKET_UNIT" 2>/dev/null || true)"
  echo "프록시 (현재 연결을 처리 중일 때만 active)"
  echo "  is-active  : $("$SYSTEMCTL_BIN" is-active "$SERVICE_UNIT" 2>/dev/null || true)"

  if [[ -n "$listen" ]] && command -v ss >/dev/null 2>&1; then
    echo ""
    echo "리슨 확인 (ss -lntp)"
    ss -lntp 2>/dev/null | grep -w ":${listen##*:}" || echo "  리슨 없음 — 소켓 유닛 상태 확인 필요"
  fi

  echo ""
  echo "로그: journalctl -u $SERVICE_UNIT -f"
}

# ------------------------------------------------------------------- remove

remove_relay() {
  echo "릴레이 제거: ${SERVICE_NAME}"
  # 소켓을 먼저 내려야 한다. 서비스만 stop 하면 소켓이 계속 리슨해 다음 접속에서 되살아난다
  run_systemctl disable --now "$SOCKET_UNIT" || true
  run_systemctl stop "$SERVICE_UNIT" || true

  if [[ $DRY_RUN -eq 1 ]]; then
    echo "  [dry-run] rm -f $SOCKET_FILE $SERVICE_FILE"
  else
    for path in "$SOCKET_FILE" "$SERVICE_FILE"; do
      [[ -f "$path" ]] || continue
      if [[ -w "$(dirname "$path")" ]]; then rm -f "$path"; else run_privileged rm -f "$path"; fi
    done
  fi

  run_systemctl daemon-reload
  echo "제거 완료"
}

# ------------------------------------------------------------------ install

install_relay() {
  [[ -n "$LISTEN_PORT" ]] || die "--listen 이 필요함 (예: --listen 7273 --target 192.168.3.10:7273)"
  [[ -n "$TARGET" ]] || die "--target 이 필요함 (예: --target 192.168.3.10:7273)"
  assert_port "$LISTEN_PORT" "리슨 포트"

  local target_host target_port
  if [[ "$TARGET" == *:* ]]; then
    target_host="${TARGET%:*}"
    target_port="${TARGET##*:}"
  else
    target_host="$TARGET"
    target_port="$LISTEN_PORT"
  fi
  # IPv6 리터럴은 콜론이 겹쳐 구분할 수 없으므로 받지 않는다. 필요해지면 [주소]:포트 표기를 추가한다
  [[ "$target_host" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]] || die "대상 호스트 형식이 올바르지 않음: $target_host"
  assert_port "$target_port" "대상 포트"

  resolve_proxyd

  echo "릴레이: $LISTEN_PORT → $target_host:$target_port"
  echo "프록시: $PROXYD_BIN"
  echo ""

  # 대상이 아직 안 떠 있어도 등록 자체는 유효하므로 경고만 한다
  if timeout 3 bash -c "exec 3<>/dev/tcp/$target_host/$target_port" 2>/dev/null; then
    echo "  대상 도달 확인: $target_host:$target_port"
  else
    echo "  경고: 지금은 대상에 닿지 않음 ($target_host:$target_port)"
    echo "    - 대상이 아직 기동 전이면 정상. 계속 안 닿으면 아래를 확인"
    echo "    - 경로 확인: ip route get $target_host"
    echo "    - 대상 확인: nc -vz $target_host $target_port"
  fi
  echo ""

  local socket_content service_content
  socket_content="$(cat <<UNIT
[Unit]
Description=AMR port relay socket ($LISTEN_PORT -> $target_host:$target_port)

[Socket]
# ponytail: 모든 랜카드에서 받는다. 특정 주소로 제한하려면 ListenStream=<주소>:$LISTEN_PORT
ListenStream=$LISTEN_PORT

[Install]
WantedBy=sockets.target
UNIT
)"

  service_content="$(cat <<UNIT
[Unit]
Description=AMR port relay ($LISTEN_PORT -> $target_host:$target_port)
Requires=$SOCKET_UNIT
After=$SOCKET_UNIT

[Service]
# PrivateNetwork=yes 는 넣지 않는다. man 예제는 대상이 같은 호스트의 유닉스 소켓일 때이고,
# 원격 TCP 대상에 쓰면 네트워크 네임스페이스가 분리돼 대상에 닿지 못한다
ExecStart=$PROXYD_BIN $target_host:$target_port
# Restart= 를 두지 않는다. 소켓 활성화라 대상이 죽어 프록시가 종료돼도 다음 접속에서 다시 뜬다.
# on-failure 를 붙이면 대상이 계속 죽어 있을 때 저널만 재시작 로그로 채운다
UNIT
)"

  if [[ $DRY_RUN -eq 1 ]]; then
    echo "--- $SOCKET_FILE ---"
    printf '%s\n\n' "$socket_content"
    echo "--- $SERVICE_FILE ---"
    printf '%s\n\n' "$service_content"
  else
    write_unit "$SOCKET_FILE" "$socket_content"
    write_unit "$SERVICE_FILE" "$service_content"
  fi

  run_systemctl daemon-reload
  # 포트를 다시 잡도록 기존 소켓을 먼저 내린다. 리슨 포트가 바뀌면 옛 포트가 남는다
  run_systemctl stop "$SOCKET_UNIT" || true
  run_systemctl enable --now "$SOCKET_UNIT"

  echo ""
  echo "등록 완료: $SOCKET_UNIT ($LISTEN_PORT → $target_host:$target_port)"
  echo "  릴레이는 암호화하지 않음. 필요 없어지면 --remove 로 제거"
  echo "  방화벽이 켜져 있으면 개방 필요: sudo ufw allow $LISTEN_PORT/tcp"
  echo ""
  [[ $DRY_RUN -eq 1 ]] || status_relay
}

case "$ACTION" in
  status) status_relay ;;
  remove) remove_relay ;;
  install) install_relay ;;
esac
