"""遠隔モニタのページ（HTML・CSS・JS を 1 つにまとめたもの）。外部の CDN は使わない（会場で回線がなくても開ける）。"""

PAGE = r"""<!DOCTYPE html>
<html lang="ja">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>TRC ローバー 遠隔モニタ</title>
<style>
  :root { --bg:#f6f7f9; --fg:#1d2330; --mute:#6b7280; --card:#fff; --line:#e3e6eb;
          --ok:#15803d; --warn:#b45309; --bad:#b91c1c; --acc:#2563eb; }
  @media (prefers-color-scheme: dark) {
    :root { --bg:#14171c; --fg:#e6e8eb; --mute:#9aa3ae; --card:#1c2027; --line:#2c323b;
            --ok:#4ade80; --warn:#fbbf24; --bad:#f87171; --acc:#60a5fa; }
  }
  * { box-sizing: border-box; }
  body { margin:0; font:14px/1.5 -apple-system, "Hiragino Sans", "Noto Sans JP", sans-serif;
         background:var(--bg); color:var(--fg); }
  header { display:flex; gap:16px; align-items:center; padding:10px 16px;
           border-bottom:1px solid var(--line); background:var(--card); position:sticky; top:0; }
  header h1 { font-size:15px; margin:0; }
  #conn { font-size:12px; color:var(--mute); margin-left:auto; }
  nav button { background:none; border:0; padding:6px 10px; font:inherit; color:var(--mute);
               cursor:pointer; border-radius:6px; }
  nav button.on { color:var(--fg); background:var(--bg); font-weight:600; }
  main { padding:16px; max-width:1200px; margin:0 auto; }
  .grid { display:grid; grid-template-columns:repeat(auto-fill, minmax(220px, 1fr)); gap:10px; }
  .card { background:var(--card); border:1px solid var(--line); border-radius:8px; padding:10px 12px; }
  .card .k { font-size:12px; color:var(--mute); }
  .card .v { font-size:20px; font-variant-numeric:tabular-nums; word-break:break-all; }
  .card .a { font-size:11px; color:var(--mute); }
  .card.wide { grid-column:1 / -1; }
  .card.wide .v { font-size:16px; }
  .stale .v { color:var(--warn); }
  .dead .v { color:var(--mute); }
  .bad .v { color:var(--bad); font-weight:700; }
  .good .v { color:var(--ok); }
  .meta { color:var(--mute); font-size:12px; margin:10px 0 0; }
  .bar { display:flex; gap:8px; align-items:center; margin-bottom:8px; flex-wrap:wrap; }
  select, input, .btn { font:inherit; padding:4px 8px; border:1px solid var(--line); border-radius:6px;
                        background:var(--card); color:var(--fg); }
  .btn { cursor:pointer; text-decoration:none; }
  #log { background:var(--card); border:1px solid var(--line); border-radius:8px; height:calc(100vh - 170px);
         overflow:auto; font:12px/1.45 ui-monospace, Menlo, monospace; padding:6px 8px; }
  #log div { white-space:pre-wrap; word-break:break-all; }
  .L-WARN { color:var(--warn); } .L-ERROR, .L-FATAL { color:var(--bad); font-weight:600; }
  .L-DEBUG { color:var(--mute); }
  .lt { color:var(--mute); } .ln { color:var(--acc); }
  table { width:100%; border-collapse:collapse; background:var(--card); border:1px solid var(--line);
          border-radius:8px; overflow:hidden; }
  td, th { padding:6px 10px; border-bottom:1px solid var(--line); text-align:left; }
  th { font-size:12px; color:var(--mute); font-weight:500; }
  td.n { text-align:right; font-variant-numeric:tabular-nums; color:var(--mute); white-space:nowrap; }
  a { color:var(--acc); text-decoration:none; }
  #crumb a { margin-right:4px; }
  #viewer { background:var(--card); border:1px solid var(--line); border-radius:8px; padding:8px 10px;
            font:12px/1.45 ui-monospace, Menlo, monospace; white-space:pre; overflow:auto; max-height:70vh; }
  .hide { display:none; }
</style>
</head>
<body>
<header>
  <h1>TRC ローバー</h1>
  <nav>
    <button data-tab="status" class="on">状態</button>
    <button data-tab="logs">ログ</button>
    <button data-tab="files">記録ファイル</button>
  </nav>
  <span id="conn">接続中…</span>
</header>
<main>
  <section id="tab-status">
    <div class="grid" id="cards"></div>
    <p class="meta" id="meta"></p>
    <p class="meta">3D は Foxglove で：
      <a class="btn" id="fox" target="_blank" rel="noopener">Foxglove を開く（ws://localhost:8765）</a>
      — 先に Mac で <code>./scripts/foxglove_tunnel.sh</code>（手順は docs/remote.md）</p>
  </section>

  <section id="tab-logs" class="hide">
    <div class="bar">
      <select id="lvl">
        <option value="0">すべて</option><option value="20" selected>INFO 以上</option>
        <option value="30">WARN 以上</option><option value="40">ERROR 以上</option>
      </select>
      <input id="filt" placeholder="ノード名・文字でしぼる" size="24">
      <label><input type="checkbox" id="follow" checked> 最新に追従</label>
      <button class="btn" id="clear">画面を消す</button>
      <span class="meta" id="lcount"></span>
    </div>
    <div id="log"></div>
  </section>

  <section id="tab-files" class="hide">
    <div class="bar" id="crumb"></div>
    <table><thead><tr><th>名前</th><th>大きさ</th><th>更新</th><th></th></tr></thead>
      <tbody id="flist"></tbody></table>
    <div class="bar" style="margin-top:12px"><b id="vname"></b></div>
    <div id="viewer" class="hide"></div>
  </section>
</main>
<script>
const $ = s => document.querySelector(s);
const esc = s => String(s ?? '').replace(/[&<>"]/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));

// --- タブ ---
let tab = 'status';
document.querySelectorAll('nav button').forEach(b => b.onclick = () => {
  tab = b.dataset.tab;
  document.querySelectorAll('nav button').forEach(x => x.classList.toggle('on', x === b));
  document.querySelectorAll('main > section').forEach(s => s.classList.toggle('hide', s.id !== 'tab-' + tab));
  if (tab === 'files' && !$('#flist').children.length) openDir('');
});
$('#fox').href = 'https://app.foxglove.dev/?ds=foxglove-websocket&ds.url=' + encodeURIComponent('ws://localhost:8765');

// --- 状態 ---
// [キー, 見出し, 表示のしかた, 広い札か]。age が 3 秒を超えたら黄色、10 秒を超えたら灰色（届いていない）
const CARDS = [
  ['mission', 'ミッション', v => v, true],
  ['estop', '緊急停止', v => v ? '停止中' : 'なし', false, v => v ? 'bad' : 'good'],
  ['gnss', 'GNSS', v => v, false, v => String(v).startsWith('RTK Fix') ? 'good' : ''],
  ['latlon', '緯度・経度', v => v[0].toFixed(7) + ', ' + v[1].toFixed(7)],
  ['map_xy', 'map 座標 [m]', v => v[0].toFixed(2) + ', ' + v[1].toFixed(2)],
  ['heading', '方位（北 0°・時計回り）', v => v.toFixed(1) + '°'],
  ['speed', '速さ', v => v.toFixed(2) + ' m/s'],
  ['cmd', '指令（前後・旋回）', v => v[0].toFixed(2) + ' m/s, ' + v[1].toFixed(2) + ' rad/s'],
  ['battery', '電池', v => v.toFixed(2) + ' V', false, v => v < 22.0 ? 'bad' : ''],
  ['obstacle_stop', '障害物で停止', v => v ? 'はい' : 'いいえ', false, v => v ? 'bad' : ''],
  ['front', '前方の障害物', v => v > 50 ? 'なし' : v.toFixed(2) + ' m'],
  ['slip', '空転率', v => (v * 100).toFixed(0) + ' %'],
  ['degenerate', 'LiDAR の跳び', v => v ? 'あり（車輪で補う）' : 'なし', false, v => v ? 'bad' : ''],
];
const NO_AGE = new Set(['mission']);   // 変わったときだけ届くので、古さで色を変えない
$('#cards').innerHTML = CARDS.map(([k, label, , wide]) =>
  `<div class="card${wide ? ' wide' : ''}" id="c-${k}"><div class="k">${label}</div><div class="v">—</div><div class="a"></div></div>`).join('');

function fmtAge(a) { return a == null ? '未受信' : a < 60 ? a.toFixed(1) + ' 秒前' : Math.round(a / 60) + ' 分前'; }

let okAt = 0;
async function pollStatus() {
  try {
    const r = await fetch('/api/status', {cache: 'no-store'});
    const s = await r.json();
    okAt = Date.now();
    for (const [k, , fmt, , cls] of CARDS) {
      const it = s.items[k], el = $('#c-' + k);
      el.className = 'card' + (el.classList.contains('wide') ? ' wide' : '');
      if (it.value == null) { el.querySelector('.v').textContent = '—'; el.classList.add('dead'); }
      else {
        let txt; try { txt = fmt(it.value); } catch (e) { txt = JSON.stringify(it.value); }
        el.querySelector('.v').textContent = txt;
        if (cls) { const c = cls(it.value); if (c) el.classList.add(c); }
        if (!NO_AGE.has(k) && it.age > 10) el.classList.add('dead');
        else if (!NO_AGE.has(k) && it.age > 3) el.classList.add('stale');
      }
      el.querySelector('.a').textContent = fmtAge(it.age);
    }
    $('#meta').textContent = `${s.host}（ROS_DOMAIN_ID=${s.domain_id}）  ${s.time}  起動から ${Math.floor(s.uptime / 60)} 分` +
      (s.disk_free_gb != null ? `  記録ディスクの空き ${s.disk_free_gb} GB` : '');
  } catch (e) { /* 次の回でまた試す */ }
}

// --- ログ ---
let since = 0, shown = 0;
const MAX_LINES = 3000;
async function pollLogs() {
  try {
    const r = await fetch(`/api/rosout?since=${since}&level=${$('#lvl').value}`, {cache: 'no-store'});
    const d = await r.json();
    okAt = Date.now();
    if (d.last < since) since = 0;          // ローバー側が再起動した
    since = d.last;
    const f = $('#filt').value.trim().toLowerCase();
    const box = $('#log');
    const frag = document.createDocumentFragment();
    for (const l of d.lines) {
      if (f && !(l.name + ' ' + l.msg).toLowerCase().includes(f)) continue;
      const t = new Date(l.stamp * 1000).toLocaleTimeString('ja-JP', {hour12: false});
      const div = document.createElement('div');
      div.className = 'L-' + l.level;
      div.innerHTML = `<span class="lt">${t}</span> ${l.level.padEnd(5)} <span class="ln">[${esc(l.name)}]</span> ${esc(l.msg)}`;
      frag.appendChild(div); shown++;
    }
    box.appendChild(frag);
    while (box.childElementCount > MAX_LINES) box.firstChild.remove();
    $('#lcount').textContent = `${box.childElementCount} 行`;
    if ($('#follow').checked) box.scrollTop = box.scrollHeight;
  } catch (e) { }
}
$('#lvl').onchange = () => { since = 0; $('#log').innerHTML = ''; };
$('#clear').onclick = () => { $('#log').innerHTML = ''; };

// --- 記録ファイル ---
function fmtSize(n) { return n >= 1e9 ? (n / 1e9).toFixed(1) + ' GB' : n >= 1e6 ? (n / 1e6).toFixed(1) + ' MB' : n >= 1e3 ? (n / 1e3).toFixed(0) + ' KB' : n + ' B'; }
function fmtTime(t) { return t ? new Date(t * 1000).toLocaleString('ja-JP', {hour12: false}) : ''; }
const enc = p => p.split('/').map(encodeURIComponent).join('/');
const TEXT = /\.(log|md|csv|txt|ya?ml|json)$/i;

async function openDir(path) {
  const r = await fetch('/api/files?path=' + encodeURIComponent(path), {cache: 'no-store'});
  if (!r.ok) return;
  const d = await r.json();
  const parts = d.path ? d.path.split('/') : [];
  $('#crumb').innerHTML = '<a href="#" data-p="">トップ</a>' +
    parts.map((p, i) => ` / <a href="#" data-p="${esc(parts.slice(0, i + 1).join('/'))}">${esc(p)}</a>`).join('');
  $('#flist').innerHTML = d.entries.map(e => {
    const p = (d.path ? d.path + '/' : '') + e.name;
    const name = e.dir ? `<a href="#" data-p="${esc(p)}">📁 ${esc(e.name)}/</a>`
      : TEXT.test(e.name) ? `<a href="#" data-v="${esc(p)}">${esc(e.name)}</a>` : esc(e.name);
    const dl = e.dir ? '' : `<a href="/files/${enc(p)}?download">ダウンロード</a>`;
    return `<tr><td>${name}</td><td class="n">${e.dir ? '' : fmtSize(e.size)}</td><td class="n">${fmtTime(e.mtime)}</td><td>${dl}</td></tr>`;
  }).join('') || '<tr><td colspan="4" class="n" style="text-align:left">（空）</td></tr>';
}
async function viewFile(path) {
  const r = await fetch('/files/' + enc(path), {cache: 'no-store'});
  $('#vname').textContent = path;
  $('#viewer').textContent = await r.text();
  $('#viewer').classList.remove('hide');
  $('#viewer').scrollIntoView({behavior: 'smooth'});
}
document.addEventListener('click', ev => {
  const a = ev.target.closest('a[data-p], a[data-v]');
  if (!a) return;
  ev.preventDefault();
  if (a.dataset.v !== undefined) viewFile(a.dataset.v); else openDir(a.dataset.p);
});

// --- 回す ---
function tick() {
  const lag = (Date.now() - okAt) / 1000;
  $('#conn').textContent = okAt === 0 ? '接続中…' : lag < 3 ? '● つながっています' : `⚠ ${Math.round(lag)} 秒応答なし`;
  $('#conn').style.color = lag < 3 && okAt ? 'var(--ok)' : 'var(--warn)';
}
pollStatus(); pollLogs();
setInterval(pollStatus, 1000);
setInterval(pollLogs, 1000);
setInterval(tick, 500);
</script>
</body>
</html>
"""
