#!/usr/bin/env bash
# CP-2 재확인 — "released 구간 끝 하나로 goto" 가 FMS 가 승인한 노드 시퀀스를
# 그대로 지나가는지 실기에서 본다. 2026-09-03 아침 실행용.
#
# 배경: 08-28 에 CP-2 를 폐기한 근거는 "로봇이 경로를 자기선택한다" 였는데,
# 09-02 사용자 정정으로 그건 그래프 edge 가 그렇게 그려진 결과(정상 동작)임이 확인됨.
# 그래서 남은 질문은 하나다 — **그래프 경로 == FMS 릴리즈 시퀀스인가?**
# 같으면 점유 관제 위반이 아니고 CP-2 를 되살릴 수 있다.
#
# 사용법:  ./cp2-recheck.sh 0     # 통신 확인만 (모션 명령 0건, 안전)
#          ./cp2-recheck.sh 1     # p59 에서 p63 으로 goto 1발
#          ./cp2-recheck.sh 2     # p63 에서 p59 로 goto 1발
#          ./cp2-recheck.sh down  # 어댑터 내리기
#          ./cp2-recheck.sh up    # 어댑터 올리기
set -euo pipefail

IP=192.168.101.50
PORT=7274              # 7273 은 TCP 만 붙고 UmConnect 부터 전부 타임아웃함 (08-28 실측)
SSH=amr2
PROBE="$(cd "$(dirname "$0")/../.." && pwd)/scripts/probe-jibot-route-goto.py"
OUT="$(cd "$(dirname "$0")" && pwd)"

step="${1:-}"

case "$step" in
  down)
    ssh "$SSH" "sudo systemctl stop 'amr-adaptor*.service'; systemctl is-active amr-adaptor.service || true"
    ;;
  up)
    ssh "$SSH" "sudo systemctl start amr-adaptor.service; sleep 2; systemctl is-active amr-adaptor.service"
    ;;
  0)
    # 모션 명령을 하나도 안 보냄. 어댑터 안 내려도 됨.
    "$PROBE" --ip "$IP" --port "$PORT" --node p63 --status-only
    ;;
  1)
    echo "전제: 로봇이 p59 에 있고 어댑터가 내려가 있어야 함 (./cp2-recheck.sh down)"
    echo "경로에 사람/장애물 없는지 확인하고 엔터. 중단은 Ctrl-C."
    read -r _
    "$PROBE" --ip "$IP" --port "$PORT" \
      --plain-goto --node p63 \
      --enable-motor --interval 0.3 --duration 120 --apply \
      2>&1 | tee "$OUT/cp2-p59-to-p63.log"
    ;;
  2)
    echo "전제: 로봇이 p63 에 있고 어댑터가 내려가 있어야 함"
    echo "경로 확인하고 엔터."
    read -r _
    "$PROBE" --ip "$IP" --port "$PORT" \
      --plain-goto --node p59 \
      --enable-motor --interval 0.3 --duration 120 --apply \
      2>&1 | tee "$OUT/cp2-p63-to-p59.log"
    ;;
  *)
    sed -n '1,20p' "$0"
    exit 2
    ;;
esac
