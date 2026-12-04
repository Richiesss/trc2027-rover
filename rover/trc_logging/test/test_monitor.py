import os

from trc_logging import monitor


def test_log_buffer_returns_only_new_lines_and_filters_level():
    buf = monitor.LogBuffer(maxlen=3)
    buf.add(1.0, 20, 'a', 'info')
    buf.add(2.0, 30, 'b', 'warn')
    first = buf.since(0)
    assert [r['msg'] for r in first['lines']] == ['info', 'warn']
    assert first['last'] == 2
    buf.add(3.0, 40, 'c', 'error')
    assert [r['msg'] for r in buf.since(first['last'])['lines']] == ['error']
    assert [r['msg'] for r in buf.since(0, min_level=30)['lines']] == ['warn', 'error']


def test_log_buffer_drops_oldest():
    buf = monitor.LogBuffer(maxlen=2)
    for i in range(5):
        buf.add(float(i), 20, 'n', str(i))
    d = buf.since(0)
    assert [r['msg'] for r in d['lines']] == ['3', '4']
    assert d['last'] == 5


def test_resolve_file_stays_inside_roots(tmp_path):
    logs = tmp_path / 'logs'
    (logs / 'run1').mkdir(parents=True)
    (logs / 'run1' / 'a.log').write_text('x')
    secret = tmp_path / 'secret.txt'
    secret.write_text('s')
    os.symlink(secret, logs / 'link.txt')
    roots = {'logs': str(logs)}

    assert monitor.resolve_file(roots, 'logs/run1/a.log') == str(logs / 'run1' / 'a.log')
    assert monitor.resolve_file(roots, 'logs') == str(logs)
    assert monitor.resolve_file(roots, 'logs/../secret.txt') is None
    assert monitor.resolve_file(roots, 'logs/run1/../../secret.txt') is None
    assert monitor.resolve_file(roots, 'logs/link.txt') is None        # リンクで外へ出る
    assert monitor.resolve_file(roots, 'other/a.log') is None
    assert monitor.resolve_file(roots, 'logs/none.log') is None
    assert monitor.resolve_file(roots, '') is None


def test_list_dir_newest_first_and_hides_dotfiles(tmp_path):
    (tmp_path / 'old.log').write_text('1')
    (tmp_path / 'new.log').write_text('22')
    (tmp_path / '.hidden').write_text('')
    (tmp_path / 'sub').mkdir()
    os.utime(tmp_path / 'old.log', (100, 100))
    os.utime(tmp_path / 'sub', (50, 50))
    names = [e['name'] for e in monitor.list_dir(str(tmp_path))]
    assert names == ['new.log', 'old.log', 'sub']
    entry = {e['name']: e for e in monitor.list_dir(str(tmp_path))}
    assert entry['new.log']['size'] == 2 and entry['sub']['dir']


def test_read_tail_keeps_only_the_end(tmp_path):
    p = tmp_path / 'big.log'
    p.write_text(''.join(f'line {i}\n' for i in range(1000)))
    text = monitor.read_tail(str(p), 100)
    assert text.startswith('（最後の')
    assert text.rstrip().endswith('line 999')
    assert 'line 0\n' not in text
    small = tmp_path / 's.log'
    small.write_text('abc\n')
    assert monitor.read_tail(str(small), 100) == 'abc\n'


def test_client_allowed():
    nets = monitor.parse_networks(monitor.DEFAULT_ALLOW)
    assert monitor.client_allowed('127.0.0.1', nets)
    assert monitor.client_allowed('::1', nets)
    assert monitor.client_allowed('100.98.49.39', nets)          # Tailscale
    assert monitor.client_allowed('::ffff:100.98.49.39', nets)
    assert not monitor.client_allowed('150.89.235.10', nets)     # 学内 LAN の他の人
    assert not monitor.client_allowed('192.168.1.5', nets)
    assert not monitor.client_allowed('garbage', nets)
    venue = monitor.parse_networks(monitor.DEFAULT_ALLOW + ['192.168.0.0/16'])
    assert monitor.client_allowed('192.168.1.5', venue)
    assert monitor.client_allowed('1.2.3.4', [])                   # 空なら誰でも
