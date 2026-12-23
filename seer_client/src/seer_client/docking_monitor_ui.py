"""Global WebUI floating camera monitor for real LIVE camera docking sessions.

Only observes server-reported status and MJPEG. Never sends robot motion commands.
"""
from __future__ import annotations
import json


def docking_monitor_html(robot_keys) -> str:
    keys = json.dumps(sorted({str(k) for k in robot_keys if str(k)}), ensure_ascii=False).replace('</', '<\\/')
    return _ASSETS.replace('__VALID_SEER_KEYS__', keys)


_ASSETS = r'''<style id="seer-global-dock-monitor-style">
#seer-global-dock-monitor{position:fixed;bottom:14px;right:14px;z-index:3500;width:min(460px,calc(100vw - 24px));background:#0e1824;color:#eef5ff;border:1px solid #526279;border-radius:12px;box-shadow:0 8px 42px #0008;display:none;overflow:hidden;font-family:system-ui,sans-serif}
#seer-global-dock-monitor[data-visible="true"]{display:block}
#seer-global-dock-monitor[data-camera-docked="true"]{border:4px solid #20d36a;box-shadow:0 0 0 3px #0d8b3e55,0 8px 42px #0008}
#seer-global-dock-monitor[data-camera-docked="true"] .seer-dock-monitor-bar{background:#126b35}
#seer-global-dock-monitor .seer-dock-monitor-bar{display:flex;align-items:center;justify-content:space-between;gap:9px;padding:9px 12px;background:#203043}
#seer-global-dock-monitor .seer-dock-monitor-bar strong{font-size:13px}
#seer-global-dock-monitor button,#seer-global-dock-reopen{cursor:pointer;padding:5px 9px;background:#233c52;color:#fff;border:1px solid #8090a3;border-radius:7px;font-size:12px}
#seer-global-dock-monitor img{display:block;width:100%;aspect-ratio:16/10;object-fit:contain;background:#080e16}
#seer-global-dock-monitor .seer-dock-monitor-info{padding:8px 12px;font-size:12px;line-height:1.5;overflow-wrap:anywhere}
#seer-global-dock-reopen{display:none;position:fixed;right:14px;bottom:14px;z-index:3500}
#seer-global-dock-reopen[data-visible="true"]{display:block}
@media(max-width:600px){#seer-global-dock-monitor{left:10px;right:10px;bottom:10px;width:calc(100vw - 20px)}}
</style>
<div id="seer-global-dock-monitor" data-visible="false" data-camera-docked="false" role="region" aria-label="실시간 카메라 도킹 영상">
  <div class="seer-dock-monitor-bar"><strong id="seer-global-dock-title">카메라 도킹 중</strong><button type="button" id="seer-global-dock-close" aria-label="카메라 영상창 닫기">닫기 ×</button></div>
  <img id="seer-global-dock-video" alt="180도 회전된 카메라 마커 도킹 실시간 화면">
  <div class="seer-dock-monitor-info" id="seer-global-dock-state" role="status" aria-live="polite">실시간 영상 연결 중</div>
  <div class="seer-dock-monitor-info" id="seer-global-dock-delta" style="border-top:1px solid #43566c;color:#b0f0ff" aria-live="off">PnP 목표와 현재값 비교 대기</div>
</div>
<button type="button" id="seer-global-dock-reopen" data-visible="false" aria-label="도킹 카메라 다시 열기">도킹 카메라 보기</button>
<script id="seer-global-dock-monitor-script">
(function(){
 'use strict';
 if(window.__seerGlobalDockMonitorLoaded)return;
 window.__seerGlobalDockMonitorLoaded=true;
 var ROBOTS=__VALID_SEER_KEYS__;
 if(!ROBOTS.length)return;
 var panel=document.getElementById('seer-global-dock-monitor'), image=document.getElementById('seer-global-dock-video');
 var state=document.getElementById('seer-global-dock-state'),title=document.getElementById('seer-global-dock-title');
 var delta=document.getElementById('seer-global-dock-delta');
 var reopen=document.getElementById('seer-global-dock-reopen'),close=document.getElementById('seer-global-dock-close');
 if(!panel||!image||!state||!reopen||!close)return;
 var session='',currentKey='',seenSession='',manuallyClosed=false,successAt=0,requestInProgress=false;
 var active=true;
 function explicitKey(){
   var key='';
   try{var m=location.pathname.match(/^\/adapter\/([^/]+)/);key=new URL(location.href).searchParams.get('robot')||(m?decodeURIComponent(m[1]):'');}catch(_e){}
   if(!key){try{key=localStorage.getItem('seer.webui.selectedRobot.v1')||'';}catch(_e){}}
   return ROBOTS.indexOf(key)>=0?key:'';
 }
 function imgUrl(key){return '/seer/docking/stream.mjpg?robot='+encodeURIComponent(key)+'&_t='+Date.now();}
 function statusUrl(key){return '/seer/docking/status.json?robot='+encodeURIComponent(key)+'&_t='+Date.now();}
 function isLive(d){var mode=String(d&&d.run_mode||'').toUpperCase();return mode==='LIVE'||mode==='MARKER_LIVE';}
 function isRunning(d){return d&&(d.status==='starting'||d.status==='running');}
 function succeeded(d){return d&&d.status==='finished'&&String(d.phase||'').toUpperCase()==='DOCKED';}
 function show(){panel.dataset.visible='true';reopen.dataset.visible='false';}
 function hide(allowReopen){panel.dataset.visible='false';reopen.dataset.visible=allowReopen?'true':'false';image.removeAttribute('src');}
 close.addEventListener('click',function(){manuallyClosed=true;hide(!!session);});
 reopen.addEventListener('click',function(){manuallyClosed=false;if(session){image.src=imgUrl(currentKey);show();}});
 function mm(v){return v!==null&&v!==undefined&&v!==''&&Number.isFinite(Number(v))?Number(v).toFixed(2):'-';}
 function updatePnP(d){
   if(!delta)return;
   var g=d.marker_display_gate||d.marker_target_gate||{},t=d.marker_target_saved||{};
   if(!g.enabled){delta.textContent='정답 마커 없음 / CLASSIC 도킹';return;}
   var dx=g.dx_mm==null?NaN:Number(g.dx_mm),dz=g.dz_mm==null?NaN:Number(g.dz_mm);
   var pos=Number.isFinite(dx)?(dx>1?'목표 X는 현재보다 왼쪽':dx< -1?'목표 X는 현재보다 오른쪽':'X 정렬 범위'):'마커 재측정 대기';
   delta.textContent='정답(보라) X '+mm(t.x_m==null?null:Number(t.x_m)*1000)+' Z '+mm(t.z_m==null?null:Number(t.z_m)*1000)+
      'mm / 현재(초록) X '+mm(d.marker_cam_x_m==null?null:Number(d.marker_cam_x_m)*1000)+' Z '+mm(d.marker_cam_z_m==null?null:Number(d.marker_cam_z_m)*1000)+
      'mm | ΔX '+mm(g.dx_mm)+'mm, ΔZ '+mm(g.dz_mm)+'mm, Δ각 '+mm(g.dyaw_deg)+'° | '+
      (d.marker_display_held?('HOLD 마지막 유효 PnP '+mm(d.marker_display_age_ms)+'ms 전 (제어/PASS 금지) · '):'')+
      (d.marker_yaw_provisional?'원거리/잠정 각도(최종 완료 판정 불가) · ':'')+
      (d.marker_approach_stage==='APPROACH_XZ_YAW'?'원거리 접근 X/Z/각도 저게인 보정 · ':d.marker_approach_stage==='PRECISION_XZ_YAW'?'540mm 이내 정밀 X/Z/각도 보정 · ':'측정 확보 중 · ')+
      (d.marker_steer_yaw_usable===false?'각도 흔들림: 해당 프레임 회전 보정 보류 · ':'')+pos+
      ((d.marker_roi_estimate_valid&&!d.marker_tracking_frame_valid)?(' | ROI 대략 ΔX '+mm(d.marker_roi_approx_dx_mm)+'mm, ΔZ '+mm(d.marker_roi_approx_dz_mm)+'mm (각도 추정 불가, 주행/PASS 금지)'):'')+
      ' | X조향 '+mm(d.marker_steer_x_component_rps)+' + 각도조향 '+mm(d.marker_steer_yaw_component_rps)+
      'rad/s | X 추세 '+String(d.marker_steer_direction_check||'관찰 대기')+
      ' | PnP '+String(d.marker_pnp_rejection_reason||'-')+' | 도킹상태 '+String(d.marker_proposal_reason||'측정 대기')+
      ' / 차단 '+String(d.marker_safety_gate_reason||'확인 대기')+
      ' | 계획 '+mm(d.marker_proposed_v_mps==null?null:Number(d.marker_proposed_v_mps)*1000)+
      'mm/s → 전송 '+mm(d.sent_v_mps==null?null:Number(d.sent_v_mps)*1000)+'mm/s';
 }
 function activate(key,d){
   updatePnP(d);
   var id=String(d.session_id||'');if(!id)return;
   var unique=key+'|'+id;
   if(session!==unique){session=unique;currentKey=key;manuallyClosed=false;successAt=0;panel.dataset.cameraDocked='false';image.src=imgUrl(key);show();}
   var cameraDone=succeeded(d);
   // Physical camera alignment and actual battery charging are distinct facts.
   // Only a DOCKED camera result turns the border green, independent of charging.
   panel.dataset.cameraDocked=cameraDone?'true':'false';
   title.textContent=(cameraDone?'✓ 카메라 도킹 완료 · ':'카메라 도킹 중 · ')+key+' · '+(String(d.run_mode||'LIVE')==='MARKER_LIVE'?'정답 마커':'기존 방식');
   state.textContent=String(d.phase||'RUNNING')+' · '+String(d.message||'정렬 중');
   // Match the action ID; a previous dock_charge must not mask a new camera run.
   var dc=d.dock_charge||{}, isCharge=!!(dc.action_id&&d.action_id&&String(dc.action_id)===String(d.action_id));
   if(isCharge&&dc.state==='failed'){
     successAt=0;
     state.textContent=(cameraDone?'✓ 카메라 도킹 성공 / ✕ 충전 연결 또는 확인 실패':'✕ 카메라 도킹 또는 충전 절차 실패')+
       ' ['+String(dc.error_code||'UNKNOWN')+'] · '+String(dc.message||'원인 확인 필요');
     show();return; // Preserve camera-docked green border for charge-only failures.
   }
   if(isCharge&&dc.state==='cancelled'){
     successAt=0;state.textContent=(cameraDone?'✓ 카메라 도킹 완료 / 충전 절차 취소':'도킹 취소')+' · '+String(dc.message||'');show();return;
   }
   if(cameraDone&&isCharge&&dc.state!=='success'){
     // Camera succeeded; DO2/charging may still be pending. Keep green border
     // and the window visible so charging timeout is diagnosable.
     successAt=0;
     state.textContent='✓ 카메라 도킹 완료 / 충전 확인 대기 · '+String(dc.message||'charging=true 대기');
     if(!manuallyClosed)show();return;
   }
   if(isRunning(d)){successAt=0;if(!manuallyClosed&&panel.dataset.visible!=='true'){image.src=imgUrl(key);show();}return;}
   if(cameraDone && (!isCharge || dc.state==='success')){
     if(!successAt)successAt=Date.now();
     var seconds=Math.max(0,Math.ceil((5000-(Date.now()-successAt))/1000));
     state.textContent=(isCharge?'✓ 카메라 도킹 완료 / ✓ 충전 확인됨 · ':'✓ 카메라 도킹 완료 · ')+seconds+'초 후 자동 닫힘 · '+String(isCharge?dc.message:d.message||'');
     if(Date.now()-successAt>=5000){hide(false);seenSession=session;session='';successAt=0;}
   }else if(d.status==='stale'||d.status==='failed'||d.status==='stopped'||d.status==='finished'){
     successAt=0;
     state.textContent='카메라 도킹 미완료 / 점검 필요 · '+String(d.phase||d.status||'')+' · '+String(d.message||'');
   }
 }
 async function one(key){
   try{var r=await fetch(statusUrl(key),{cache:'no-store',credentials:'same-origin'});if(!r.ok)return null;return {key:key,data:await r.json()};}catch(_e){return null;}
 }
 async function tick(){
   if(!active||requestInProgress)return;
   requestInProgress=true;
   try{
     // Retain an active session even if the operator navigates to another robot menu.
     var preferred=explicitKey();var keys=currentKey?[currentKey].concat(ROBOTS.filter(function(k){return k!==currentKey;})):(preferred?[preferred].concat(ROBOTS.filter(function(k){return k!==preferred;})):ROBOTS);
     var responses=await Promise.all(keys.map(one));
     if(session){
       var existing=responses.find(function(x){return x&&x.key===currentKey;});
       if(existing&&isLive(existing.data)&&String(existing.data.session_id||'')===session.split('|').slice(1).join('|')){activate(currentKey,existing.data);return;}
       // Keep abnormal termination visible rather than silently claiming success.
       if(!existing){state.textContent='카메라 상태 연결 실패 · 통신 확인 필요';return;}
       hide(false);seenSession=session;session='';successAt=0;
     }
     var candidates=responses.filter(function(x){return x&&isLive(x.data)&&isRunning(x.data)&&x.data.session_id;});
     candidates.sort(function(a,b){return Number(b.data.started_at||0)-Number(a.data.started_at||0);});
     var next=candidates.find(function(x){return x.key+'|'+x.data.session_id!==seenSession;});
     if(next)activate(next.key,next.data);
   }finally{requestInProgress=false;}
 }
 document.addEventListener('visibilitychange',function(){if(!document.hidden)tick();});
 window.addEventListener('beforeunload',function(){active=false;image.removeAttribute('src');});
 tick();setInterval(tick,750);
})();
</script>'''
