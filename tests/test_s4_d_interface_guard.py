import os
from pathlib import Path
import socket
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from s4_d_interface_guard import assigned_ipv4, unassigned_bindings, verify_process_ipv4


def test_old_wifi_address_is_rejected_even_with_zero_kernel_drops():
    old=dict(address='192.168.0.51',drops=0)
    assert unassigned_bindings([old],['127.0.0.1','192.168.0.149'])==[old]


def test_wildcard_and_current_loopback_are_valid():
    assert not unassigned_bindings([dict(address='0.0.0.0'),dict(address='127.0.0.1')],['127.0.0.1'])


def test_other_current_interfaces_remain_valid():
    assert not unassigned_bindings([dict(address='172.17.0.1'),dict(address='192.168.0.149')],['172.17.0.1','192.168.0.149'])


def test_real_read_only_socket_inspection_reports_live_loopback():
    assert '127.0.0.1' in assigned_ipv4().values()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM)as probe:
        probe.bind(('127.0.0.1',0))
        result=verify_process_ipv4(os.getpid())
        assert any(v['address']=='127.0.0.1' and v['port']==probe.getsockname()[1] for v in result['ipv4_sockets'])
        assert not result['network_settings_changed']
