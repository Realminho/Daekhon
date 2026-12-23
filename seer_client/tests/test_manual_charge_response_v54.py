import json
import shutil
import subprocess

import pytest

from seer_client.webui import _SEER_PRESERVE_FORM_INTERACTION_JS


@pytest.mark.parametrize(('action', 'stage'), [
    ('start_charge', 'CHARGE_START_REQUESTED'),
    ('stop_charge', 'CHARGE_STOP_REQUESTED'),
    ('stop_charge', 'MODE3_STOP_REQUESTED'),
])
def test_pending_charger_json_does_not_enter_html_rendering(tmp_path, action, stage):
    node = shutil.which('node')
    if not node:
        pytest.skip('Node.js is needed for the browser handler regression test')
    case = json.dumps({'action': action, 'stage': stage})
    harness = '''
const assert = require('node:assert/strict');
const scenario = CASE;
const listeners = {}, toasts = [], posts = [];
const status = {}, detail = {};
const submitter = {name:'action',value:scenario.action,setAttribute(){},removeAttribute(){}};
const form = {
  dataset:{}, classList:{contains:x=>x==='autocharge-manual-form'},
  closest(){return form;}, matches(){return false;},
  getAttribute:name=>name==='method'?'post':'/seer/auto-charge',
  querySelector:selector=>({
    'input[name="key"]':{value:'seer:R1'},
    '[data-charger-manual-result]':status, '[data-charger-control-detail]':detail
  })[selector],
  querySelectorAll:selector=>selector.startsWith('button')?[submitter]:[]
};
global.window = {
  location:{pathname:'/auto-charge',href:'http://127.0.0.1/auto-charge'},
  setTimeout(){}, requestAnimationFrame:callback=>callback(), scrollTo(){}
};
global.document = {
  body:{appendChild:el=>toasts.push(el.textContent)},
  addEventListener:(type,callback)=>listeners[type]=callback,
  createElement:()=>({style:{},setAttribute(){}}), contains:()=>true,
  querySelectorAll:()=>[], getElementById:()=>null
};
global.FormData = class {
  forEach(callback){callback('charger_manual','operation');callback('seer:R1','key');}
};
let parserCalls = 0;
global.DOMParser = class { parseFromString(){parserCalls++;return {getElementById:()=>null};} };
global.fetch = async function(url, options){
  if (!options.method) return {ok:true,json:async()=>({ok:true,do:{known:true,state:true}})};
  posts.push(new URLSearchParams(options.body).get('action'));
  return {ok:true,status:202,text:async()=>JSON.stringify({
    ok:true,pending:true,response_stage:scenario.stage,message:'Adapter 응답 대기'
  })};
};
'''
    run = '''
(async function(){
  await listeners.submit({target:form,submitter,preventDefault(){}});
  await new Promise(resolve=>setImmediate(resolve));
  assert.equal(parserCalls,0);
  assert.deepEqual(posts,[scenario.action]);
  assert.deepEqual(toasts,['Adapter 응답 대기']);
  assert.equal(status.textContent,'Adapter 응답 대기');
  assert.equal(JSON.parse(detail.textContent).response_stage,scenario.stage);
  assert.equal(window.__seerFormPending,false);
  assert.equal(submitter.disabled,false);
})().catch(error=>{console.error(error);process.exitCode=1;});
'''
    script = tmp_path / 'pending-charger.js'
    script.write_text(harness.replace('CASE', case) + _SEER_PRESERVE_FORM_INTERACTION_JS + run, encoding='utf-8')
    result = subprocess.run([node, str(script)], capture_output=True, text=True, encoding='utf-8', timeout=10)
    assert result.returncode == 0, result.stderr
