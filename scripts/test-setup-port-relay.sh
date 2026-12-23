#!/usr/bin/env bash
# setup-port-relay.sh 가 만드는 유닛 내용과 systemctl 호출 순서를 고정한다.
# 실제 systemd 없이 돌도록 systemctl/sudo/proxyd 를 가짜로 주입한다.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

UNIT_DIR="$TMP_DIR/systemd"
BIN_DIR="$TMP_DIR/bin"
mkdir -p "$UNIT_DIR" "$BIN_DIR"

cat > "$BIN_DIR/fake-systemctl" <<'FAKE_SYSTEMCTL'
#!/usr/bin/env bash
printf 'systemctl'
for arg in "$@"; do
  printf ' [%s]' "$arg"
done
printf '\n'
FAKE_SYSTEMCTL

cat > "$BIN_DIR/fake-sudo" <<'FAKE_SUDO'
#!/usr/bin/env bash
exec "$@"
FAKE_SUDO

cat > "$BIN_DIR/fake-proxyd" <<'FAKE_PROXYD'
#!/usr/bin/env bash
exit 0
FAKE_PROXYD

chmod +x "$BIN_DIR"/fake-*

run_relay() {
  UNIT_DIR="$UNIT_DIR" \
  SYSTEMCTL_BIN="$BIN_DIR/fake-systemctl" \
  SUDO_BIN="$BIN_DIR/fake-sudo" \
  PROXYD_BIN="$BIN_DIR/fake-proxyd" \
  bash "$ROOT_DIR/scripts/setup-port-relay.sh" "$@"
}

assert_contains() {
  local file="$1" expected="$2"
  if ! grep -Fq "$expected" "$file"; then
    echo "Expected to find in $file: $expected" >&2
    echo "--- $file ---" >&2
    cat "$file" >&2
    exit 1
  fi
}

assert_missing_directive() {
  local file="$1" directive="$2"
  if grep -Eq "^$directive" "$file"; then
    echo "Expected NOT to find directive in $file: $directive" >&2
    cat "$file" >&2
    exit 1
  fi
}

assert_missing() {
  local file="$1" unexpected="$2"
  if grep -Fq "$unexpected" "$file"; then
    echo "Expected NOT to find in $file: $unexpected" >&2
    cat "$file" >&2
    exit 1
  fi
}

# 대상은 즉시 거절되는 주소로 둔다. 도달 확인이 테스트를 늦추면 안 됨
INSTALL_LOG="$TMP_DIR/install.log"
run_relay --listen 7273 --target 127.0.0.1:1 > "$INSTALL_LOG"

SOCKET_FILE="$UNIT_DIR/amr-port-relay.socket"
SERVICE_FILE="$UNIT_DIR/amr-port-relay.service"
[[ -f "$SOCKET_FILE" ]] || { echo "Missing generated socket unit: $SOCKET_FILE" >&2; exit 1; }
[[ -f "$SERVICE_FILE" ]] || { echo "Missing generated service unit: $SERVICE_FILE" >&2; exit 1; }

assert_contains "$SOCKET_FILE" "ListenStream=7273"
assert_contains "$SOCKET_FILE" "WantedBy=sockets.target"

assert_contains "$SERVICE_FILE" "Requires=amr-port-relay.socket"
assert_contains "$SERVICE_FILE" "After=amr-port-relay.socket"
assert_contains "$SERVICE_FILE" "ExecStart=$BIN_DIR/fake-proxyd 127.0.0.1:1"
# 원격 TCP 대상에서 네임스페이스를 분리하면 대상에 닿지 못한다. 실수로 다시 들어오면 실패시킴
assert_missing_directive "$SERVICE_FILE" "PrivateNetwork"

assert_contains "$INSTALL_LOG" "systemctl [daemon-reload]"
assert_contains "$INSTALL_LOG" "systemctl [enable] [--now] [amr-port-relay.socket]"

# 도달 실패는 경고일 뿐 등록을 막지 않는다
assert_contains "$INSTALL_LOG" "경고: 지금은 대상에 닿지 않음"

# 상태 판정은 서비스가 아니라 소켓 유닛으로 한다(소켓 활성화라 서비스는 평소 inactive)
STATUS_LOG="$TMP_DIR/status.log"
run_relay --status > "$STATUS_LOG"
assert_contains "$STATUS_LOG" "릴레이: 7273 → 127.0.0.1:1"
assert_contains "$STATUS_LOG" "systemctl [is-active] [amr-port-relay.socket]"
assert_contains "$STATUS_LOG" "systemctl [is-enabled] [amr-port-relay.socket]"

# 포트를 바꿔 다시 등록하면 릴레이가 교체된다(유닛이 1쌍만 남음)
run_relay --listen 8080 --target 127.0.0.1:1 > /dev/null
assert_contains "$SOCKET_FILE" "ListenStream=8080"
assert_missing "$SOCKET_FILE" "ListenStream=7273"

# 서비스만 stop 하면 소켓이 남아 다음 접속에서 되살아난다. 소켓 disable 이 먼저여야 함
REMOVE_LOG="$TMP_DIR/remove.log"
run_relay --remove > "$REMOVE_LOG"
assert_contains "$REMOVE_LOG" "systemctl [disable] [--now] [amr-port-relay.socket]"
assert_contains "$REMOVE_LOG" "systemctl [stop] [amr-port-relay.service]"
DISABLE_LINE="$(grep -n 'disable' "$REMOVE_LOG" | head -1 | cut -d: -f1)"
STOP_LINE="$(grep -n 'stop] \[amr-port-relay.service' "$REMOVE_LOG" | head -1 | cut -d: -f1)"
if (( DISABLE_LINE > STOP_LINE )); then
  echo "socket disable must run before service stop" >&2
  cat "$REMOVE_LOG" >&2
  exit 1
fi
[[ ! -f "$SOCKET_FILE" && ! -f "$SERVICE_FILE" ]] || { echo "Unit files not removed" >&2; exit 1; }

run_relay --status | grep -Fq "릴레이가 등록돼 있지 않음" || { echo "status after remove must report not installed" >&2; exit 1; }

echo "PASS setup-port-relay"
