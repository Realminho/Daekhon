"""Offline-only protocol tests. NEVER connects to actual charger."""
import importlib.util, pathlib, socket, struct, json, unittest
from unittest.mock import patch
BASE=pathlib.Path(__file__).resolve().parent
HERE=BASE if (BASE/'charger_app_manual.py').is_file() else BASE/'seer_client/src/seer_client'
spec=importlib.util.spec_from_file_location('charger_app_manual', HERE/'charger_app_manual.py')
ch=importlib.util.module_from_spec(spec)
spec.loader.exec_module(ch)

class FakeSocket:
    def __init__(self,ret_code):
        self.sent=b''; body=json.dumps({'ret_code':ret_code,'status':{'is_manual':True,'charging':False}}).encode()
        self.data=struct.pack('!BBHIH6s',0x5A,1,1,len(body),11001,b'\0'*6)+body
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def settimeout(self,timeout):self.timeout=timeout
    def sendall(self,packet):self.sent=packet
    def recv(self,count):
        a,self.data=self.data[:count],self.data[count:]
        return a

class Tests(unittest.TestCase):
    def test_19106_getstatus_readonly_ack(self):
        sock=FakeSocket(0)
        with patch.object(ch.socket,'create_connection',return_value=sock) as connect:
            r=ch.read_charger_app_status('192.168.58.105')
        connect.assert_called_once_with(('192.168.58.105',19106),timeout=2.0)
        self.assertTrue(r['read_only'])
        self.assertFalse(r['command_sent'])
        self.assertTrue(r['acknowledged'])
        hdr=struct.unpack('!BBHIH6s',sock.sent[:16]); self.assertEqual(hdr[4],1001)
        self.assertEqual(json.loads(sock.sent[16:]),{'node_name':'AppCharger','service_name':'getStatus','request':{}})
    def test_19106_getstatus_rejection_never_success(self):
        sock=FakeSocket(40002)
        with patch.object(ch.socket,'create_connection',return_value=sock):
            r=ch.read_charger_app_status('192.168.58.105')
        self.assertFalse(r['acknowledged'])
        self.assertEqual(r['ret_code'],40002)
        self.assertEqual(r['response_json']['status']['is_manual'],True)
        self.assertEqual(r['response_stage'],'API_NOT_ACKNOWLEDGED')
    def test_existing_control_payload_unchanged(self):
        r=ch.build_charger_control_payload('stop_charge')['request']
        self.assertTrue(r['stop_charging']); self.assertFalse(r['start_charging'])

if __name__ == '__main__': unittest.main()
