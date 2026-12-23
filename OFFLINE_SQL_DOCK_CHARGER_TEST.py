"""Offline regression for Oct10 SQL Dock + Charger merge; no real AMR commands."""
import importlib.util,sys,types,tempfile,pathlib
PACKAGE=pathlib.Path(__file__).resolve().parent / 'seer_client/src/seer_client'
pkg=types.ModuleType('seer_client'); pkg.__path__=[str(PACKAGE)];sys.modules['seer_client']=pkg

def load(name):
 spec=importlib.util.spec_from_file_location('seer_client.'+name,PACKAGE/(name+'.py'))
 module=importlib.util.module_from_spec(spec)
 sys.modules[spec.name]=module
 spec.loader.exec_module(module)
 return module
sql=load('sql_bridge')
ch=load('charger_app_manual')
st=load('charger_status_20204')

assert ch.build_charger_control_payload('start_charge')['request']['start_charging'] is True
assert ch.build_charger_control_payload('stop_charge')['request']['stop_charging'] is True
assert ch.build_charger_control_payload('automatic_mode')['request']['manual_mode_switching'] is False
pkt=ch.build_robokit16_control_packet(ch.build_charger_control_payload('stop_charge'))
assert pkt[:2] == b'Z\x01' and int.from_bytes(pkt[8:10],'big') == 1001
assert pkt[16:] and b'"stop_charging":true' in pkt[16:]
print('CHARGER_PAYLOAD_AND_RBK16_PASS')

class FakeCursor:
 def __init__(self, db):self.db=db;self._one=None;self.calls=[]
 def execute(self, stmt,params=()):
  statement=' '.join(stmt.split());lo=statement.lower();params=tuple(params or ())
  self.calls.append((statement,params))
  if 'select amr_move_complete from' in lo:
   self._one=(self.db['amr_move_complete'],)
  elif 'select amr_docking, amr_move, amr_moving, amr_move_complete' in lo:
   self._one=tuple(self.db[name] for name in ('amr_docking','amr_move','amr_moving','amr_move_complete','amr_currentP','amr_targetP','amr_charge'))
  elif 'update ' in lo and ' set ' in lo:
   if 'amr_currentp=coalesce' in lo:
    self.db['amr_moving']=bool(params[0]); self.db['amr_currentP']=params[1] or self.db['amr_currentP'];self.db['amr_charge']=params[2] if params[2] is not None else self.db['amr_charge']
   elif 'set amr_moving=1, amr_move_complete=0' in lo:
    self.db['amr_moving']=True;self.db['amr_move_complete']=False
   elif 'set amr_moving=0, amr_move_complete=1' in lo:
    self.db['amr_moving']=False;self.db['amr_move_complete']=True
   elif 'set amr_move_complete=?' in lo:
    self.db['amr_move_complete']=bool(params[0])
   else:
    raise AssertionError('Unmodeled SQL '+statement)
  else:
   raise AssertionError('Unmodeled SQL '+statement)
  return self
 def fetchone(self):return self._one

class FakeConn:
 def __init__(self,db):self.cur=FakeCursor(db);self.commits=0
 def cursor(self):return self.cur
 def commit(self):self.commits+=1
 def rollback(self):raise AssertionError('rollback')

with tempfile.TemporaryDirectory() as td:
 cmds=[]
 db={'amr_id':'AMR01','amr_docking':0,'amr_move':1,'amr_moving':0,'amr_move_complete':0,'amr_currentP':'LM2','amr_targetP':'Dock','amr_charge':50}
 flags={'driving':False,'instant_action_states':[]}
 idle={'online':True,'status':'IDLE','task_status':4,'target_id':'','current_position':'LM2','emergency':'NONE','order_id':'','battery':50}
 def provider(_):return dict(idle,**flags)
 bridge=sql.SqlBridge(config_path=pathlib.Path(td)/'bridge.json', state_provider=provider, command_sender=lambda *a: (_ for _ in ()).throw(AssertionError('PathNav called')),dock_sender=lambda key:(cmds.append(key) or True,'sent','DCK-1'))
 bridge._ensure_robot_row=lambda *args:None
 cfg=sql.SqlBridgeConfig(server='localhost', database='DB_AMR', robot_key='seer:1',robot_id='AMR01')
 conn=FakeConn(db)
 bridge._cycle(conn,cfg)
 assert cmds==['seer:1'] and (db['amr_moving'],db['amr_move_complete'])==(True,False),db
 flags['driving']=False
 for i in range(5):
  bridge._cycle(conn,cfg)
  assert db['amr_moving'] is True and db['amr_move_complete'] is False,db
 flags['instant_action_states']=[{'actionId':'DCK-1','actionStatus':'RUNNING','actionResult':''}]
 for v in (False,True,False,True):
  flags['driving']=v;bridge._cycle(conn,cfg)
  assert db['amr_moving'] is True and db['amr_move_complete'] is False,db
 flags['instant_action_states']=[{'actionId':'DCK-1','actionStatus':'FINISHED','actionResult':'dock_charge 완료: charging=true 확인, DO2 ON · DO5 도킹 상태 반영'}]
 bridge._cycle(conn,cfg)
 assert (db['amr_moving'],db['amr_move_complete'])==(False,True),db
 for v in (False,True,False,True):
  flags['driving']=v;bridge._cycle(conn,cfg)
  assert (db['amr_moving'],db['amr_move_complete'])==(False,True),db
 assert len(cmds)==1
 flags['driving']=False;db['amr_move']=0;db['amr_targetP']=''
 bridge._cycle(conn,cfg)
 assert db['amr_move_complete'] is False
 print('SQL_DOCK_MOVING_LATCH_AND_ATOMIC_COMPLETE_PASS',conn.commits,'commits')

with tempfile.TemporaryDirectory() as td:
 db={'amr_id':'AMR01','amr_docking':0,'amr_move':1,'amr_moving':0,'amr_move_complete':0,'amr_currentP':'LM2','amr_targetP':'Dock','amr_charge':50}
 flags={'instant_action_states':[]}
 b=sql.SqlBridge(config_path=pathlib.Path(td)/'bridge.json',state_provider=lambda key:dict(idle,**flags,driving=False),command_sender=lambda *args:None,dock_sender=lambda key:(True,'sent','DCK-2'))
 b._ensure_robot_row=lambda *args:None
 conn=FakeConn(db);b._cycle(conn,cfg)
 flags['instant_action_states']=[{'actionId':'DCK-2','actionStatus':'FAILED','actionResult':'CONTACT_PUSH_STOP_FAILED'}]
 b._cycle(conn,cfg)
 assert db['amr_move_complete'] is False,db
 print('SQL_DOCK_FAILURE_NEVER_COMPLETE_PASS')
