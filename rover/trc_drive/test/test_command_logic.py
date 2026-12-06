import pytest

from trc_drive import command_logic as cl


def test_parse_mode():
    assert cl.parse_mode('auto') == cl.AUTO
    assert cl.parse_mode(' TELEOP ') == cl.TELEOP
    assert cl.parse_mode('Stop') == cl.STOP
    with pytest.raises(ValueError):
        cl.parse_mode('manual')


def test_buttons_switch_on_press_only():
    m = cl.ModeManager(cl.STOP, cl.ModeButtons(auto=0, teleop=1, stop=2))
    assert m.on_joy([0, 1, 0], 0.0)
    assert m.mode == cl.TELEOP
    # 押しっぱなしでは何も起きない
    assert not m.on_joy([0, 1, 0], 0.1)
    assert m.on_joy([1, 1, 0], 0.2)       # auto を新たに押した（teleop は押しっぱなし）
    assert m.mode == cl.AUTO


def test_stop_button_wins():
    m = cl.ModeManager(cl.AUTO, cl.ModeButtons(auto=0, teleop=1, stop=2))
    assert m.on_joy([0, 1, 1], 0.0)
    assert m.mode == cl.STOP


def test_unused_buttons_and_short_arrays():
    m = cl.ModeManager(cl.AUTO, cl.ModeButtons())      # ボタンを決めていない
    assert not m.on_joy([1, 1, 1], 0.0)
    m = cl.ModeManager(cl.AUTO, cl.ModeButtons(stop=5))
    assert not m.on_joy([1, 1], 0.0)                     # ボタンの数が足りない
    assert m.mode == cl.AUTO


def test_teleop_stops_when_joy_lost_and_stays_stopped():
    m = cl.ModeManager(cl.STOP, cl.ModeButtons(teleop=1), joy_timeout=0.5)
    m.on_joy([0, 1], 0.0)
    assert not m.update(0.4)
    assert m.update(0.6)
    assert m.mode == cl.STOP and '途絶' in m.reason
    # 入力が戻っても、押し直すまでは STOP のまま
    m.on_joy([0, 1], 1.0)
    assert m.mode == cl.STOP
    m.on_joy([0, 0], 1.1)
    m.on_joy([0, 1], 1.2)
    assert m.mode == cl.TELEOP


def test_auto_does_not_need_joy():
    m = cl.ModeManager(cl.AUTO)
    assert not m.update(100.0)
    assert m.mode == cl.AUTO


def test_teleop_without_any_joy_stops():
    m = cl.ModeManager(cl.TELEOP)
    assert m.update(0.0)
    assert m.mode == cl.STOP


def test_set_mode():
    m = cl.ModeManager(cl.STOP)
    assert m.set_mode(cl.AUTO, '地上局')
    assert not m.set_mode(cl.AUTO, '地上局')
    assert m.reason == '地上局'


def test_select_source():
    assert cl.select_source(cl.AUTO, 0.1, None, 0.5) == 'auto'
    assert cl.select_source(cl.AUTO, 0.6, 0.1, 0.5) is None        # 自律の指令が古い
    assert cl.select_source(cl.AUTO, None, 0.1, 0.5) is None
    assert cl.select_source(cl.TELEOP, 0.1, 0.1, 0.5) == 'teleop'
    assert cl.select_source(cl.TELEOP, 0.1, None, 0.5) is None
    assert cl.select_source(cl.STOP, 0.1, 0.1, 0.5) is None
    assert cl.select_source(None, 0.1, 0.1, 0.5) is None           # モードが分からない
