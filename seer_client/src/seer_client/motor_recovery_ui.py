"""Adapter dashboard controls for opt-in motor recovery and operator requests."""
from html import escape
import json
from pathlib import Path
from .motor_recovery import load_settings


def render_panel(*, key, runtime, robot_ip, csrf, status):
    error = ''
    strategy='soft_estop_pulse'
    try:
        settings=load_settings(runtime,robot_ip=robot_ip)
        enabled=settings['enabled'];strategy=settings['strategy']
    except (OSError, ValueError, TypeError) as exc:
        enabled, error = False, str(exc)
    esc = lambda s: escape(str(s), quote=True)
    hidden = f'<input type="hidden" name="csrf_token" value="{esc(csrf)}"><input type="hidden" name="robot" value="{esc(key)}">'
    recovery = (status or {}).get('motor_fault_recovery', {})
    signals = (status or {}).get('safety_inputs', recovery.get('safety_inputs', {})) or {}
    show = lambda value:'ON' if value is True else 'OFF' if value is False else '미수신'
    signal_text = '비상정지 버튼 '+show(signals.get('emergency'))+' · 소프트 비상정지 '+show(signals.get('soft_emc'))+' · 드라이버 EMC '+show(signals.get('driver_emc'))
    attempt = recovery.get('attempt', 0)
    attempt_text = f' · 누적 {attempt}회' if attempt else ''
    if attempt and recovery.get('retry_until_driver_clear') and recovery.get('state') in {
            'STOPPING','DISABLING','CLEARING_FAULT','ENABLING','VERIFYING','ATTEMPT_FAILED',
            'RETRY_CHECK','RETRY_WAIT','WAIT_DRIVER_FEEDBACK'}:
        attempt_text += ' · EMC 해제까지 재시도'
    description=('정확한 Motor / Motor1의 52135·0x2000 감지 → 기존 주행 취소·실정지 확인 → 감지 후 5초 대기 → 소프트 비상정지 ON 5초 → OFF → 15초 안정화 관찰 후 최종 실상태 확인을 총3회 시도합니다. '
        'DO2·DO5·충전기 기존 상태를 보존합니다. 자동/수동 모두 이 한 가지 방식이며 별도 모터 disable/enable·오류 초기화 복구는 없습니다. '
        '설정된 Motor·Motor1은 같은 복구 그룹이며, 두 모터의 0x2000이 시간차로 들어와도 같은 사건으로 처리합니다. 다른 모터·다른 오류 코드는 구분합니다. '
        '모터 복구 중 soft_emc=True이면 소프트정지 OFF를 전송합니다. emergency/driver_emc 동반 ON은 소프트 OFF를 막지 않습니다. '
        '이미 soft_emc=True이면 ON을 반복하지 않고 OFF부터 확인합니다. 물리 비상정지는 별도이며, 복구 중 새 사용자 STOP·취소가 우선하고 기존 주행은 재개하지 않습니다. '
        '0x2000 복구 후 DO2/충전기를 복원하고 실제 충전을 5초 연속 확인하면 이번 복원 감시를 종료합니다. 이후 같은 모터 복구 건으로 ON/START를 재전송하지 않습니다. High SOC·출발·사용자 중지 등 정상 종료 조건이면 재시작하지 않습니다.')
    return f'''<section class="panel" id="seer-motor-recovery-panel" data-motor-robot="{esc(key)}" style="padding:16px;margin-bottom:16px;border:1px solid var(--border);border-radius:12px">
<h3 style="margin-top:0">모터 오류 복구 · 0x2000</h3>
<form method="post" action="/seer/motor-recovery/settings" data-motor-recovery-form="settings" style="display:flex;align-items:center;gap:12px;flex-wrap:wrap">
{hidden}<label><input type="checkbox" name="enabled" value="on" {'checked' if enabled else ''}> 0x2000 모터 오류 자동 해제 + 모터 활성화</label>
<button class="btn" type="submit">자동 복구 설정 저장</button></form>
<p class="muted">{esc(description)}</p>
<form method="post" action="/seer/motor-recovery/run" data-motor-recovery-form="run">{hidden}<button class="btn warning" type="submit">모터 오류 해제 + 활성화</button></form>
<p class="muted">자동 복구를 꺼도 위 버튼은 사용할 수 있습니다. 수동 버튼의 Motor Disable(54025) 복구도 위와 같은 방식입니다. 소프트 OFF 전송 후 실제 soft_emc=False를 확인하며, 물리 비상정지가 남으면 주행은 차단합니다.</p>
<p data-motor-result role="status">{esc(error or '설정은 AMR별로 저장되며 Adapter 상태 갱신 때 적용됩니다.')}</p>
<p data-motor-state>{esc(recovery.get('state','상태 대기'))} · {esc(recovery.get('message','Adapter 상태 수신 대기'))}{esc(attempt_text)}</p>
<p data-motor-safety>{esc(signal_text)}</p>
<p data-motor-charge>충전 복구: {esc((recovery.get('charger_start_recovery') or {}).get('stage','정보 대기'))} · START 요청 {esc((recovery.get('charger_start_recovery') or {}).get('start_requests',0))}회</p>
<p class="muted">드라이버 EMC는 버튼 비상정지와 별도 신호입니다. 개별 모터 상태를 확인한 복구만 시도하며, EMC가 실제로 해제될 때까지 주행은 정지합니다.</p>
<details><summary>복구 결과 / 실패 이유 / API 응답</summary><pre data-motor-details style="white-space:pre-wrap;overflow-wrap:anywhere;max-height:360px;overflow:auto">{esc(json.dumps(recovery,ensure_ascii=False,indent=2))}</pre></details>
</section>'''


SCRIPT = r'''<script>(function(){
if(window.__seerMotorRecoveryUi)return;window.__seerMotorRecoveryUi=true;
function panel(){return document.getElementById('seer-motor-recovery-panel');}
function text(p,selector,value){var e=p.querySelector(selector);if(e)e.textContent=value;}
async function poll(){var p=panel();if(!p)return;try{
 var r=await fetch('/seer/motor-recovery/status?robot='+encodeURIComponent(p.dataset.motorRobot)+'&_t='+Date.now(),{cache:'no-store',credentials:'same-origin'});
 var d=await r.json();if(!r.ok||!d.ok)return;var s=d.recovery||{};
 var attempts=s.max_attempts?' · '+(s.attempt||0)+'/'+s.max_attempts+'회':s.attempt?' · 누적 '+s.attempt+'회'+(d.active&&s.retry_until_driver_clear?' · EMC 해제까지 재시도':''):'';
 text(p,'[data-motor-state]',(d.stale?'이전 상태 · ':'')+(s.state||'상태 대기')+' · '+(s.message||'Adapter 상태 수신 대기')+attempts);
 text(p,'[data-motor-details]',JSON.stringify(s,null,2));
 var i=d.safety_inputs||s.safety_inputs||{};function flag(v){return v===true?'ON':v===false?'OFF':'미수신';}
 text(p,'[data-motor-safety]','비상정지 버튼 '+flag(i.emergency)+' · 소프트 비상정지 '+flag(i.soft_emc)+' · 드라이버 EMC '+flag(i.driver_emc));
 var ch=s.charger_start_recovery||{},obs=ch.readback||{};
 text(p,'[data-motor-charge]','충전 복구: '+(ch.stage||'정보 대기')+' · START 요청 '+(ch.start_requests||0)+'회 · 전류 '+(obs.output_current==null?'미수신':obs.output_current+' A')+' · '+(ch.message||''));
 var b=p.querySelector('form[data-motor-recovery-form="run"] button');if(b&&!b.dataset.pending)b.disabled=Boolean(d.active);
}catch(e){text(p,'[data-motor-state]','복구 상태 조회 실패 · '+String(e.message||e));}}
document.addEventListener('submit',async function(event){var form=event.target.closest&&event.target.closest('form[data-motor-recovery-form]');if(!form)return;
event.preventDefault();var p=panel(),b=form.querySelector('button');if(!p||b.disabled)return;
var body=new URLSearchParams(new FormData(form));b.disabled=true;b.dataset.pending='1';
try{var r=await fetch(form.action,{method:'POST',body:body.toString(),credentials:'same-origin',cache:'no-store',headers:{'Content-Type':'application/x-www-form-urlencoded;charset=UTF-8'}});
 if(form.dataset.motorRecoveryForm==='settings'){var d=await r.json();if(!r.ok||!d.ok)throw new Error(d.error||('HTTP '+r.status));text(p,'[data-motor-result]',d.message);}
 else{var u=new URL(r.url,location.href),err=u.searchParams.get('err');if(!r.ok||err)throw new Error(err||('HTTP '+r.status));text(p,'[data-motor-result]','수동 모터 복구 요청 접수 · 아래 상태와 API 결과를 확인하세요');}
 await poll();
}catch(e){text(p,'[data-motor-result]','요청 실패 · '+String(e.message||e));}
finally{delete b.dataset.pending;b.disabled=false;}});
poll();setInterval(poll,1000);
})();</script>'''
