'use strict';
const byId = id => document.getElementById(id);
const labels = {map:'游戏全图', plan:'本轮规划', survey:'实测对照', archive:'早期规划'};
const notes = {
  map:'18 张均由同一版 CLI 生成并导出 YRM，15 张开启对称，3 张为普通图。红色方块为出生点。',
  plan:'地形来自规划引导线，白色表示确认的坡口，橙色表示桥位。编号是规划位置，实铺会在允许范围内移动。',
  survey:'四张图比较封桥或绕行前后的步数。另有三条公路的升降次序、谷底的受阻位置和河源的归属。',
  archive:'30 张来自早一版可执行文件，仅用于比较构图。即使参数相同，本轮也可能产生不同地图。'
};
const sym = byId('sym'), people = byId('people'), query = byId('query');
const dialog = byId('detail'), grid = byId('grid');
let mode = 'map', visible = [], current = 0, view = 'map';
const make = (tag, text, css) => {
  const el = document.createElement(tag);
  if (text) el.textContent = text;
  if (css) el.className = css;
  return el;
};
function buttons(target, modes, picked, select) {
  target.replaceChildren(...modes.map(key => {
    const b = make('button', labels[key], picked === key ? 'active' : '');
    b.setAttribute('aria-pressed', String(key === picked));
    b.onclick = () => select(key);
    return b;
  }));
}
function keyOf(row) {
  return (row.archive ? 'archive-' : '') + row.case;
}
function symName(row) {
  return row.symmetry === '旋转对称' ? row.order + ' 方旋转' : row.symmetry;
}
function resetFilters() {
  sym.value = people.value = query.value = '';
}
function selectMode(next) {
  mode = next;
  buttons(byId('modes'), Object.keys(labels), mode, selectMode);
  byId('note').textContent = notes[mode];
  render();
}
function card(row, i) {
  const el = make('article');
  const head = make('h2');
  head.append(make('span', String(i + 1).padStart(2,'0'), 'num'), row.title,
              make('small', row.players + ' 人　' + symName(row)));
  const tile = make('button', '', 'tile');
  const image = make('img');
  image.alt = row.title + ' · ' + labels[mode];
  image.loading = 'lazy';
  image.src = row[mode === 'archive' ? 'plan' : mode];
  tile.append(image);
  const meta = make('p', '种子 ' + row.seed + '　/　' + row.width + ' × ' + row.height + '　/　' + row.case, 'meta');
  const detail = make('button', row.archive ? '看规划与历史参数 ↗' : '看规划、实景和参数 ↗', 'more');
  tile.onclick = detail.onclick = () => show(i, mode);
  el.append(head, tile, meta, make('p', row.caption), detail);
  return el;
}
function render() {
  const term = query.value.trim().toLowerCase();
  visible = samples.filter(row => row.archive === (mode === 'archive') &&
    (mode !== 'survey' || row.survey) &&
    (!sym.value || sym.value === row.symmetry) &&
    (!people.value || people.value === row.players) &&
    [row.seed,row.case,row.title,row.label,row.caption].join(' ').toLowerCase().includes(term));
  grid.className = mode === 'map' ? '' : mode === 'survey' ? 'routes' : 'plans';
  grid.replaceChildren(...visible.map(card));
  byId('count').textContent = visible.length + ' 张';
  if (!visible.length) grid.append(make('p','当前组合没有样本。可重置筛选或切换图册。'));
}
function replaceHash(hash) {
  // The gallery also runs directly under file:// without a local server.
  try { history.replaceState(null, '', location.href.split('#')[0] + hash); } catch (_) {}
}
function show(i, wanted) {
  const row = visible[i];
  current = i;
  view = row.archive ? 'plan' : row[wanted] ? wanted : 'map';
  const choices = ['map','plan','survey'].filter(k => row[k]);
  buttons(byId('views'), choices, view, key => show(i,key));
  byId('name').textContent = row.title + '　·　' + row.players + ' 人　' + symName(row) + '　/　' + row.seed;
  byId('open').href = byId('file').href = byId('hero').src = row[view];
  byId('hero').alt = row.title + ' · ' + labels[view];
  byId('caption').textContent = row.caption;
  const facts = [row.width + ' × ' + row.height, '出生标高 ' + row.levels.split(',').join(' · ')];
  if (row.tier_order) facts.push('外至内 ' + row.tier_order.split(',').join(' → '));
  if (Number(row.public_value)) facts.push('公共富矿价值 ' + row.public_value);
  if (+row.transfers) facts.push(row.transfers + ' 对同层通路');
  if (row.archive) facts.push('历史版本参数');
  byId('metrics').textContent = facts.join('　 / 　');
  byId('params').value = row.parameters;
  byId('result').textContent = '';
  byId('prev').disabled = byId('next').disabled = visible.length < 2;
  if (!dialog.open) dialog.showModal();
  dialog.scrollTop = 0;
  replaceHash('#' + keyOf(row) + '/' + view);
}
function advance(by) { show((current + by + visible.length) % visible.length,view); }
byId('prev').onclick = () => advance(-1);
byId('next').onclick = () => advance(1);
byId('close').onclick = () => dialog.close();
byId('clear').onclick = () => { resetFilters(); render(); };
byId('copy').onclick = async () => {
  const field = byId('params');
  try {
    await navigator.clipboard.writeText(field.value);
    byId('result').textContent = '参数已复制';
  } catch (_) {
    field.focus();
    field.select();
    byId('result').textContent = '已选中全部参数，按 Ctrl+C 复制';
  }
};
dialog.addEventListener('close', () => replaceHash(''));
dialog.addEventListener('keydown', e => {
  if (e.target === byId('params')) return;
  if (e.key === 'ArrowLeft') advance(-1);
  if (e.key === 'ArrowRight') advance(1);
});
for (let n=2; n<=8; ++n) people.add(new Option(n+' 人',String(n)));
sym.onchange = people.onchange = query.oninput = render;
function fromHash() {
  const [key, part] = location.hash.slice(1).split('/');
  const row = samples.find(x => keyOf(x) === key);
  if (!row) return selectMode('map');
  resetFilters();
  selectMode(row.archive ? 'archive' : part === 'plan' ? 'plan' : 'map');
  show(visible.indexOf(row),part);
}
fromHash();
