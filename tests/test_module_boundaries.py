"""機能（パッケージ）どうしの境目が守られているかを確かめる。

決まり（docs/interface.md の 2 章）:
  1. 機能のコード・launch は、ほかの機能のファイルを import しない（使ってよいのは独自メッセージ trc_msgs だけ）
  2. テストは、試験の道具としてシミュレーター（trc_sim）も使ってよい
  3. package.xml も同じ（trc_sim は test_depend だけ）
  4. 機能の launch は、自分のパッケージのノード・launch だけを起動する（組み合わせるのは trc_bringup）
  5. 2 つ以上の機能（シミュレーターも含む）が使うトピックは、I/F 表（docs/interface.md）に書いてある
  6. 機能が出すトピックの名前の頭は、リポジトリ名（trc_ を除いたもの。例 trc_perception → /perception/…）。
     例外はハード担当の設計資料（ros2-topics.md）で名前が決まっている /cmd_vel・/cmd_vel_auto・/cmd_vel_teleop と、
     ドライバの代わりをするシミュレーター（trc_sim。自分の表示用は /sim/…）
trc_bringup は組み合わせ役なので 1・3・4 の対象外。scripts/ も試験の道具なので対象外。
機能ごとにリポジトリが分かれているので、全部をまたいで確かめるこの試験は trc2027-rover（まとめ役）に置く。
"""

import re
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
ROVER = REPO / 'rover'          # 各機能のリポジトリ（vcs import rover < rover.repos でそろえる）
COMPOSER = 'trc_bringup'
SHARED = {'trc_msgs'}
TEST_TOOLS = {'trc_sim'}
FEATURES = sorted(p.name for p in ROVER.iterdir()
                  if p.is_dir() and p.name.startswith('trc_') and p.name != COMPOSER)

IMPORT_RE = re.compile(r'^\s*(?:from|import)\s+(trc_[a-z_]+)', re.M)
PACKAGE_RE = re.compile(r"(?:package\s*=\s*|FindPackageShare\(\s*)'(trc_[a-z_]+)'")
DEP_RE = re.compile(r'<(\w*depend)>\s*(trc_[a-z_]+)\s*</')
TOPIC_RES = [
    re.compile(r"create_(?:publisher|subscription)\(\s*\w+\s*,\s*'(/[a-z0-9_/]+)'"),
    re.compile(r"declare_parameter\(\s*'\w*topic'\s*,\s*'(/[a-z0-9_/]+)'"),
    re.compile(r"\(\s*'[a-z0-9_/]+'\s*,\s*'(/[a-z0-9_/]+)'\s*\)"),       # launch の remappings=[('名前', '/トピック')]
]
# 表示・試験だけに使うもの（I/F 表に書かなくてよい）
NOT_INTERFACE = ('/sim/', '/tf', '/parameter_events', '/rosout', '/clock')


def sources(pkg, sub):
    return sorted((ROVER / pkg / sub).rglob('*.py'))


def code_files(pkg):
    return sources(pkg, pkg) + sources(pkg, 'launch')


@pytest.mark.parametrize('pkg', FEATURES)
def test_code_imports_only_own_package(pkg):
    bad = []
    for f in code_files(pkg):
        for name in IMPORT_RE.findall(f.read_text(encoding='utf-8')):
            if name != pkg and name not in SHARED:
                bad.append(f'{f.relative_to(REPO)}: {name}')
    assert not bad, 'ほかの機能のファイルを import している（トピックでつなぐ）:\n' + '\n'.join(bad)


@pytest.mark.parametrize('pkg', FEATURES)
def test_tests_import_only_own_package_or_tools(pkg):
    bad = []
    for f in sources(pkg, 'test'):
        for name in IMPORT_RE.findall(f.read_text(encoding='utf-8')):
            if name != pkg and name not in SHARED | TEST_TOOLS:
                bad.append(f'{f.relative_to(REPO)}: {name}')
    assert not bad, 'テストがほかの機能のファイルを import している:\n' + '\n'.join(bad)


@pytest.mark.parametrize('pkg', FEATURES)
def test_package_xml_depends(pkg):
    text = (ROVER / pkg / 'package.xml').read_text(encoding='utf-8')
    bad = [f'<{kind}>{name}' for kind, name in DEP_RE.findall(text)
           if name not in SHARED and not (kind == 'test_depend' and name in TEST_TOOLS)]
    assert not bad, f'{pkg}/package.xml がほかの機能に依存している: {bad}'


@pytest.mark.parametrize('pkg', FEATURES)
def test_launch_starts_only_own_package(pkg):
    bad = []
    for f in sources(pkg, 'launch'):
        for name in PACKAGE_RE.findall(f.read_text(encoding='utf-8')):
            if name != pkg:
                bad.append(f'{f.relative_to(REPO)}: {name}')
    assert not bad, '機能の launch がほかの機能を起動している（組み合わせは trc_bringup で）:\n' + '\n'.join(bad)


def topic_users():
    users = {}
    for pkg in FEATURES:
        for f in code_files(pkg):
            text = f.read_text(encoding='utf-8')
            for rx in TOPIC_RES:
                for topic in rx.findall(text):
                    users.setdefault(topic, set()).add(pkg)
    return users


def test_shared_topics_are_in_interface_table():
    table = (REPO / 'docs' / 'interface.md').read_text(encoding='utf-8')
    missing = []
    for topic, pkgs in sorted(topic_users().items()):
        if len(pkgs) < 2 or topic.startswith(NOT_INTERFACE):
            continue
        if f'`{topic}`' not in table:
            missing.append(f'{topic}（{", ".join(sorted(pkgs))}）')
    assert not missing, '2 つ以上の機能が使うのに I/F 表にないトピック:\n' + '\n'.join(missing)


def test_all_repos_are_imported():
    """rover.repos に書いた機能が rover/ にそろっている（そろっていないと上の試験が素通りになる）"""
    listed = set(re.findall(r'^  (trc_[a-z_]+):', (REPO / 'rover.repos').read_text(encoding='utf-8'), re.M))
    have = {p.name for p in ROVER.iterdir() if p.is_dir() and p.name.startswith('trc_')}
    assert listed - have == set(), f'rover/ にない（vcs import rover < rover.repos）: {sorted(listed - have)}'
    assert have - listed == set(), f'rover.repos に書いていない: {sorted(have - listed)}'


# 設計資料（ros2-topics.md）で名前が決まっていて、リポジトリ名と頭が合わないもの
DESIGN_FIXED = {'/cmd_vel', '/cmd_vel_auto', '/cmd_vel_teleop'}
PUB_RE = re.compile(r"create_publisher\(\s*\w+\s*,\s*'(/[a-z0-9_/]+)'")
REMAP_RE = re.compile(r"\(\s*'([a-z0-9_/]+)'\s*,\s*'(/[a-z0-9_/]+)'\s*\)")


@pytest.mark.parametrize('pkg', [p for p in FEATURES if p not in TEST_TOOLS | SHARED])
def test_published_topics_start_with_repo_name(pkg):
    """コードで出すトピック（絶対名）と、自分の launch で出し先を決めているトピックの頭がリポジトリ名"""
    prefix = '/' + pkg.removeprefix('trc_') + '/'
    published = set()
    out_names = set()
    for f in code_files(pkg):
        text = f.read_text(encoding='utf-8')
        published |= set(PUB_RE.findall(text))
        out_names |= set(re.findall(r"create_publisher\(\s*\w+\s*,\s*'([a-z][a-z0-9_/]*)'", text))
    for f in sources(pkg, 'launch'):
        for src, dst in REMAP_RE.findall(f.read_text(encoding='utf-8')):
            if src in out_names:                      # 相対名で出すトピックの出し先
                published.add(dst)
    bad = sorted(t for t in published if not t.startswith(prefix) and t not in DESIGN_FIXED)
    assert not bad, f'{pkg} が出すトピックの頭が {prefix} でない（設計資料で決まった名前以外）: {bad}'
