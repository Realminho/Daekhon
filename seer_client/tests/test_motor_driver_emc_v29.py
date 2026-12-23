"""Documented API1040/1012/4151/6201 driver-stop recovery, never real hardware."""
import asyncio
import copy
from types import SimpleNamespace
import pytest

from seer_client.protocol import ApiNumber,ApiPort
from seer_client.commands import COMMAND_CATALOG
from test_motor_recovery_v20 import make_client,alarm,motor_writes


def driver_case(monkeypatch, *, fault=False, stuck=False):
    c,w=make_client(monkeypatch)
    w.enabled={'Motor':True,'Motor1':False}
    w.alarms=alarm('Motor1-0x2000') if fault else dict(alarm(),errors=[])
    request=w.request
    def sync():
        w.safety['driver_emc']=not all(w.enabled.values())
        w.alarms['warnings']=[{'code':54025,'desc':'Motor Disable:'+','.join(n for n,v in w.enabled.items() if not v)+','}] if w.safety['driver_emc'] else []
    async def wire(api,body,**kw):
        sync()
        if int(api) in (4151,6201) and (int(api)==4151 or body['enable'] and stuck):
            pre=kw.get('before_send');veto=pre() if pre else None
            if veto is not None:return veto
            w.sent.append((int(api),dict(body)))
            if int(api)==4151:w.alarms['errors']=[]
            return {'ret_code':0}
        reply=await request(api,body,**kw)
        sync()
        return reply
    w.request=wire;sync();c.status_service.apply(1050,w.alarms)
    c.status_service.apply(1012,w.safety)
    return c,w


def test_1040_exact_vendor_catalog():
    spec=COMMAND_CATALOG['query_motor']
    assert spec.api==1040 and spec.port==ApiPort.STATE
    assert spec.optional==('motor_names',)








@pytest.mark.asyncio
@pytest.mark.parametrize('key',['emergency','soft_emc'])
async def test_physical_or_software_estop_never_gets_reset_even_with_matching_motor_emc(monkeypatch,key):
    c,w=driver_case(monkeypatch);w.safety[key]=True
    result=await c.motor_recovery.recover_now()
    assert not motor_writes(w) and not any(api==4151 for api,_ in w.sent)
    if key=='soft_emc':
        assert result['state']=='RECOVERED' and w.safety[key] is False
        assert [b['status'] for a,b in w.sent if a==6004]==[False]
    else:
        assert result['state']=='FAILED' and w.safety[key] is True
        assert not any(api==6004 for api,_ in w.sent)








@pytest.mark.asyncio
async def test_old_queued_motion_is_vetoed_even_after_recovery_has_finished(monkeypatch):
    c,w=driver_case(monkeypatch,fault=True)
    c.status_service.apply(1050,dict(alarm(),errors=[]))
    w.queue_event,w.queue_release=asyncio.Event(),asyncio.Event()
    queued=asyncio.create_task(c.send_command('motion',vx=.01,vy=0.,w=0.))
    await asyncio.wait_for(w.queue_event.wait(),1.)
    c.status_service.apply(1050,w.alarms)
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED'
    w.queue_release.set()
    with pytest.raises(RuntimeError,match='MOTOR_RECOVERY_HOLD'):await queued
    assert not any(api==2010 for api,_ in w.sent)


