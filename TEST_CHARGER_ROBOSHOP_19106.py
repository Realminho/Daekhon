"""OFFLINE tests only: local 127.0.0.1 simulated charger, no external device."""
import importlib.util
import json
import socket
import struct
import threading
import unittest
from pathlib import Path

src = Path(__file__).parent / 'charger_app_manual.py'
spec = importlib.util.spec_from_file_location('charger_app_manual_under_test', src)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
HEADER = struct.Struct('!BBHIHHHH')

START_REQ_HEX='5A010000000000E203E903E900E20000'
STATUS_REQ_HEX='5A0100000000004C03E903E9004C0000'
CONTROL_RESP_HEX='5A0100000000011B2AF903E900E20000'
STATUS_RESP_HEX='5A010000000004D02AF903E9004C0000'
CONTROL_DATA=b'{"create_on":"2026-10-20T09:11:10.656+0800","ret_code":0}'
assert len(CONTROL_DATA)==57


def recvn(sock,n):
    out=b''
    while len(out)<n:
        p=sock.recv(n-len(out))
        if not p:raise RuntimeError('connection closed')
        out+=p
    return out

class LocalCharger:
    def __init__(self, response, response_serial=0, echo_request=True, delay=0):
        self.response=response
        self.response_serial=response_serial
        self.echo_request=echo_request
        self.sock=socket.socket()
        self.sock.bind(('127.0.0.1',0))
        self.sock.listen(1)
        self.port=self.sock.getsockname()[1]
        self.record={}
        self.thread=threading.Thread(target=self.run,daemon=True)
        self.thread.start()
    def run(self):
        try:
            conn,addr=self.sock.accept()
            with conn:
                conn.settimeout(3)
                raw=recvn(conn,16)
                sync,v,serial,length,t,request_type,request_json_length,reserved=HEADER.unpack(raw)
                body=recvn(conn,length)
                self.record.update({'sync':sync,'v':v,'serial':serial,'type':t,
                                    'payload':json.loads(body),'tail':(request_type,request_json_length,reserved),
                                    'request_header_hex':raw.hex().upper(), 'request_body':body})
                encoded=self.response if isinstance(self.response,bytes) else json.dumps(self.response).encode()
                response_head=HEADER.pack(0x5A,1,self.response_serial,len(encoded)+len(body),11001,1001,len(body),0)
                conn.sendall(response_head+encoded+(body if self.echo_request else b''))
                self.record['response_header_hex']=response_head.hex().upper()
        finally:self.sock.close()
    def wait(self):self.thread.join(timeout=5)

class TestRoboShopExactCapture(unittest.TestCase):
    def test_start_control_packet_matches_exact_robo_shop_capture(self):
        p=mod.build_robokit16_control_packet(mod.build_charger_control_payload('start_charge'))
        self.assertEqual(len(p[16:]),226)
        self.assertEqual(p[:16].hex().upper(),START_REQ_HEX)
        self.assertEqual(json.loads(p[16:])['request']['start_charging'],True)
        self.assertEqual(json.loads(p[16:])['request']['line_charging '],False)
    def test_get_status_packet_matches_exact_robo_shop_capture(self):
        p=mod.build_robokit16_control_packet({'node_name':'AppCharger','service_name':'getStatus','request':{}})
        self.assertEqual(len(p[16:]),76)
        self.assertEqual(p[:16].hex().upper(),STATUS_REQ_HEX)
    def test_control_reply_captured_header_and_data_len(self):
        server=LocalCharger(CONTROL_DATA)
        result=mod.send_charger_control('127.0.0.1','start_charge',port=server.port)
        server.wait()
        self.assertEqual(server.record['request_header_hex'],START_REQ_HEX)
        self.assertEqual(server.record['response_header_hex'],CONTROL_RESP_HEX)
        self.assertEqual(result['response_header']['header_hex'],CONTROL_RESP_HEX)
        self.assertEqual(result['response_header']['body_length'],283)
        self.assertEqual(result['response_header']['request_json_length'],226)
        self.assertEqual(result['response_header']['data_length'],57)
        self.assertEqual(result['ret_code'],0)
        self.assertEqual(result['response_json']['create_on'],'2026-10-20T09:11:10.656+0800')
        self.assertTrue(result['acknowledged'])
        self.assertFalse(result['verified'])
    def test_status_without_ret_code_and_with_echoed_request(self):
        response={'status':{'is_manual':True,'is_auto':False,'charging_mode':'MANUAL_ELECTRODE_CHARGING','output_current':10,'output_voltage':54.7},
                  'init_status':{'manual_mode_switching':True,'start_charging':True}}
        server=LocalCharger(response)
        result=mod.read_charger_app_status('127.0.0.1',port=server.port)
        server.wait()
        self.assertEqual(server.record['request_header_hex'],STATUS_REQ_HEX)
        self.assertTrue(result['read_success'])
        self.assertEqual(result['response_header']['request_json_length'],76)
        self.assertEqual(result['response_header']['api_number'],11001)
        self.assertEqual(result['status']['output_voltage'],54.7)
        self.assertEqual(result['response_json']['init_status']['start_charging'],True)
    def test_exact_status_response_header_from_user_capture(self):
        obj={'status':{'is_manual':True,'is_auto':False,'charging_mode':'MANUAL_ELECTRODE_CHARGING','output_current':10,'output_voltage':54.7}}
        data=json.dumps(obj,separators=(',',':')).encode()
        data+=b' '*(1156-len(data))
        server=LocalCharger(data)
        result=mod.read_charger_app_status('127.0.0.1',port=server.port)
        server.wait()
        self.assertEqual(server.record['response_header_hex'],STATUS_RESP_HEX)
        self.assertTrue(result['read_success'])
        self.assertEqual(result['response_header']['data_length'],1156)
    def test_status_does_not_need_trailing_echo_to_avoid_6s_timeout(self):
        server=LocalCharger({'status':{'is_manual':True,'output_voltage':54.7}},echo_request=False)
        result=mod.read_charger_app_status('127.0.0.1',port=server.port,response_timeout_s=0.3)
        self.assertTrue(result['read_success'])
    def test_40002_error_retained_as_original_json(self):
        server=LocalCharger({'ret_code':40002,'detail':'denied'})
        result=mod.send_charger_control('127.0.0.1','manual_mode',port=server.port)
        self.assertEqual(result['ret_code'],40002)
        self.assertEqual(result['response_stage'],'API_REJECTED')
        self.assertFalse(result['acknowledged'])
        self.assertEqual(result['response_json']['detail'],'denied')
    def test_invalid_status(self):
        server=LocalCharger({'status':{}})
        result=mod.read_charger_app_status('127.0.0.1',port=server.port)
        self.assertFalse(result['read_success'])
        self.assertEqual(result['response_stage'],'STATUS_INVALID')
    def test_status_retcode_nonzero_rejected(self):
        server=LocalCharger({'ret_code':40002,'status':{'is_manual':True,'output_voltage':54.7}})
        result=mod.read_charger_app_status('127.0.0.1',port=server.port)
        self.assertFalse(result['read_success'])
        self.assertEqual(result['ret_code'],40002)
    def test_response_number_mismatch_detected(self):
        server=LocalCharger({'status':{'is_manual':True,'output_voltage':54.7}},response_serial=1)
        result=mod.read_charger_app_status('127.0.0.1',port=server.port)
        self.assertFalse(result['read_success'])
        self.assertEqual(result['response_stage'],'RESPONSE_HEADER_MISMATCH')
        self.assertEqual(result['response_header']['serial'],1)
    def test_stop_only_sets_stop_charging_boolean(self):
        req=mod.build_charger_control_payload('stop_charge')['request']
        self.assertTrue(req['stop_charging'])
        self.assertFalse(req['start_charging'])
        self.assertTrue(req['manual_mode_switching'])
    def test_button_manual_mode_does_not_start_charging(self):
        p=mod.build_charger_control_payload('manual_mode')
        self.assertTrue(p['request']['manual_mode_switching'])
        self.assertFalse(p['request']['start_charging'])
        self.assertFalse(mod.compare_roboshop_control_payload(p)['request_matches_example'])

class TestWebuiAnnotations(unittest.TestCase):
    def test_markup_and_safety_remain(self):
        s=(Path(__file__).parent/'webui.py').read_text()
        for token in ('data-charger-status-19106-fields','output_voltage','charging_mode',
                      'AMR_ONLINE_NOT_CONFIRMED','WEBUI_SAFETY_INTERLOCK',
                      'roboshop_comparison','command_sent',
                      'read_charger_status(charger_ip)','data-charger-status-check'):
            self.assertIn(token,s)

if __name__=='__main__':unittest.main(verbosity=2)
