"""WebUI settings for mode 7; saving never sends robot commands."""
from pathlib import Path
from .heading_docking import load_settings


def panel(web,key,csrf,render,runtime_paths,robot_ip):
    settings=dict(heading_deg=None,speed_deg_s=2.,tolerance_deg=.3);error=''
    try:
        status,_=runtime_paths(web,key)
        if status is not None:settings=load_settings(Path(status).parent,robot_ip=robot_ip(web,key))
    except (ValueError,OSError,TypeError) as exc:error=str(exc)
    heading='' if settings['heading_deg'] is None else f"{settings['heading_deg']:g}"
    return (
        '<div class="section"><h3>7번 · 도킹 시작각 정렬 설정</h3>'
        '<p>Auto Charge에 지정한 도킹 직전 랜드마크에서 맵 기준 AMR 방향각을 확인합니다. '
        '아래 시작각과 다르면 짧은 방향으로 천천히 제자리 회전하고, 각도와 실제 정지를 확인한 뒤 기존 3번 도킹을 실행합니다. '
        '시작각은 RoboShop 맵 방향각을 도(°)로 입력하세요. 위치추정·오도메트리를 초기화하지 않습니다.</p>'
        '<p>7번은 <strong>3번 정답 마커·카메라 정렬·DO2 이후 ΔZ 전진 설정을 공유</strong>합니다. '
        '미리보기와 정답 저장은 3번을 선택하세요. 시작각 미저장 또는 현재 각도 확인 실패 시 도킹을 시작하지 않습니다.</p>'
        '<form method="post" action="/seer/docking/heading-start/save" style="display:flex;gap:8px;flex-wrap:wrap;align-items:end">'
        f'<input type="hidden" name="csrf_token" value="{render.esc(csrf)}"><input type="hidden" name="robot" value="{render.esc(key)}">'
        f'<label>7번 · 도킹 시작각 (°)<input type="number" name="heading_deg" value="{heading}" min="-180" max="180" step="0.01" required></label>'
        f'<label>7번 · 회전 최대속도 (°/s)<input type="number" name="speed_deg_s" value="{settings["speed_deg_s"]:g}" min="0.2" max="5" step="0.1" required></label>'
        f'<label>7번 · 각도 허용오차 (°)<input type="number" name="tolerance_deg" value="{settings["tolerance_deg"]:g}" min="0.05" max="2" step="0.05" required></label>'
        '<label>WebUI 비밀번호<input type="password" name="reauth_password" required autocomplete="current-password"></label>'
        '<button class="btn" type="submit">7번 시작각 저장</button></form>'
        f'<small class="muted">{render.esc(error) if error else "AMR별 저장 · 다음 7번 LIVE/SQL/자동충전부터 적용 · 저장 버튼은 이동 명령을 보내지 않습니다"}</small></div>'
    )
