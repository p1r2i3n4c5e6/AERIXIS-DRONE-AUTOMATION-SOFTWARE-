"""Hardware profile (2026-12-24): only what the chosen parts can do is shown, and flight controls never depend on it."""
import pytest

import hardware as hw


def test_before_the_first_choice_everything_is_shown(tmp_path):
    p = hw.HardwareProfile(tmp_path).snapshot()
    assert p['set_up'] is False and set(p['on']) >= {'camera', 'payload', 'swarm', 'simulation', 'serial', 'network', 'ai', 'lora'}
    assert set(p['off']) <= {'compact'}


def test_a_choice_hides_what_the_parts_cannot_do(tmp_path):
    profile = hw.HardwareProfile(tmp_path)
    p = profile.save(dict(link=['radio'], onboard='pi5', camera='none', payload='none', fleet='one', mesh=['lora'], sim='off', computer='light'), 'Field laptop')
    assert p['set_up'] and p['on'] == ['onboard', 'radio', 'serial']        # one drone: no LoRa; no camera: no detection
    assert hw.HardwareProfile(tmp_path).snapshot() == p                       # kept for the next start
    assert profile.reset()['set_up'] is False


def test_no_part_may_hide_flight_or_safety():
    for word in ('emergency', 'arm', 'kill', 'telemetry', 'warnings', 'abort', 'battery'):
        assert word not in hw.FUNCTIONS


def test_bad_input_and_damaged_file(tmp_path):
    with pytest.raises(ValueError): hw.HardwareProfile(tmp_path).save(dict(link=[]))
    p = hw.HardwareProfile(tmp_path).save(dict(link='hm30', camera='rocket', junk=1))
    assert p['chosen']['link'] == ['hm30'] and p['chosen']['camera'] == 'a8mini' and 'junk' not in p['chosen']
    (tmp_path / 'hardware.json').write_text('[1'); assert hw.HardwareProfile(tmp_path).snapshot()['set_up'] is False


def test_recommendation():
    assert hw.recommend(2, 4, []) == 'light' and hw.recommend(4, 8, ['Intel UHD 620']) == 'balanced'
    assert hw.recommend(8, 16, ['AMD Radeon Graphics']) == 'full' and hw.recommend(4, 8, ['NVIDIA GeForce GTX 1650']) == 'full'


def test_detection_from_what_answers():
    networks = dict(networks=[dict(kind='router', adapter='Wi-Fi', device='wlan0', devices=[
        dict(kind='mk15', ip='192.168.1.33', status='on', drone=dict(drone_id='drone1', version='1.4.19', host='pi'), behind=[dict(kind='camera', status='on')]),
        dict(kind='mk15', ip='192.168.1.34', status='missing', drone=dict(drone_id='drone2'), behind=[])])])
    ports = [dict(device='COM7', description='Silicon Labs CP210x USB to UART Bridge (COM7)', hwid='USB VID:PID=10C4:EA60', is_usb=True)]
    out = hw.detect(networks, ports)
    assert out['found']['link'] == ['mk15', 'radio'] and out['found']['camera'] == 'a8mini' and out['found']['onboard'] == 'pi5_hailo'
    assert '192.168.1.33' in out['why']['link.mk15'] and out['found']['computer'] in ('full', 'balanced', 'light')


def test_this_computer():
    s = hw.specs()
    assert s['processor'] and s['cores'] and s['recommended'] in ('full', 'balanced', 'light')
