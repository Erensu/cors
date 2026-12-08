/**
 * 数据准确性与可靠性 · 静态规则校验
 *
 * 为什么需要这个脚本：
 *   准确性问题（去重、空值、除零、时间键）靠人工审一遍只能发现当时的，
 *   改一次代码就可能重新引入。这里把已确认的四类规则固化成可重复运行
 *   的检查，改完代码跑一次即可，不依赖记忆。
 *
 * 规则来源：2026-12-08 三轮审查中实际踩到的坑，每条都在注释里注明现象。
 *
 * 用法：node viz/tools/data-check.js
 * 退出码 0 = 全部通过，1 = 有 FAIL。
 */
const fs = require('fs');
const path = require('path');

const ROOT = path.resolve(__dirname, '..');
const JS = path.join(ROOT, 'web', 'js');
const COLLECTOR = path.join(ROOT, 'collector');

let failed = 0;
let passed = 0;
const ok = (m) => { console.log('[OK]   ' + m); passed++; };
const bad = (m) => { console.error('[FAIL] ' + m); failed++; };

const read = (p) => { try { return fs.readFileSync(p, 'utf8'); } catch (e) { return ''; } };
const exists = (p) => fs.existsSync(p);

/* ── 工具：去掉注释，避免注释里的示例代码被误判 ── */
function stripComments(src) {
  return src
    .replace(/\/\*[\s\S]*?\*\//g, '')
    .replace(/(^|[^:'"\\])\/\/[^\n]*/g, '$1');
}

/* ══════════════════════════════════════════════════════════════
 * 规则 1：消费 b.sats 的统计必须按「基线+卫星」去重
 *
 * 现象：引擎对同一颗星输出 L1/L2/L5 三行，三路延迟完全相同
 *       （引擎硬编码 atmc[0]）。不去重会把一颗星算成三条：
 *       高度角分层观测数虚高 3 倍、大气对比星数虚高 3 倍、
 *       基线表「平均N星」虚高 3 倍、satHistory 同帧写 3 次。
 *
 * 刻意不去重的两处（已确认语义正确，不报）：
 *   - AmbConsistencyChart：逐星延迟分布按频点分色，本来就要三行
 *   - 基线表逐星明细：有「频」列，逐行展示频点，标题已标注「星/行」
 *   - uniqueSatRows 自身：它就是去重函数
 * ══════════════════════════════════════════════════════════════ */
function checkSatDedup() {
  const WHITELIST = {
    'analysis-charts.js': ['AmbConsistencyChart'],
    'baseline-panel.js': ['uniqueSatRows']
  };
  const files = ['analysis-charts.js', 'baseline-panel.js'];
  for (const f of files) {
    const p = path.join(JS, f);
    if (!exists(p)) { bad(`规则1 缺少文件 ${f}`); continue; }
    const src = stripComments(read(p));
    /* 遍历 sats 有多种写法，统一找「.sats 出现处」向下 1200 字符内
     * 是否有去重标记。先排除白名单函数体。 */
    const exempt = [];
    for (const cls of (WHITELIST[f] || [])) {
      const at = src.indexOf(cls);
      if (at < 0) continue;
      /* 白名单函数/类的作用域：到下一个 class/function 定义为止 */
      const nextCls = src.indexOf('\n  class ', at + 10);
      const nextFn = src.indexOf('\n  function ', at + 10);
      const ends = [nextCls, nextFn].filter((x) => x > at);
      exempt.push([at, ends.length ? Math.min(...ends) : at + 3000]);
    }
    const spots = [];
    const re = /\.sats\b/g;
    let m;
    while ((m = re.exec(src))) {
      if (exempt.some(([a, b]) => m.index >= a && m.index < b)) continue;
      spots.push(m.index);
    }
    if (!spots.length) { ok(`规则1 ${f} 无可疑 .sats 使用`); continue; }
    let deduped = 0;
    for (const at of spots) {
      const window = src.slice(at, at + 1200);
      if (/seen\.has|seen\.add|uniqueSatRows|byPrn|_uniqueSat/.test(window)) deduped++;
    }
    if (deduped === spots.length) {
      ok(`规则1 ${f} ${spots.length} 处 .sats 使用均在去重上下文内`);
    } else {
      bad(`规则1 ${f} ${spots.length} 处 .sats 中仅 ${deduped} 处在去重上下文内`);
    }
  }
  /* 采集层 satHistory 同帧去重 */
  const idx = read(path.join(COLLECTOR, 'index.js'));
  if (idx) {
    if (/arr\[arr\.length - 1\]\.ts === now/.test(idx)) {
      ok('规则1 采集层 satHistory 同帧按时间戳去重');
    } else {
      bad('规则1 采集层 satHistory 未按时间戳去重（同帧三频会写3次）');
    }
  }
}

/* ══════════════════════════════════════════════════════════════
 * 规则 2：时间序列的分组键必须稳定（不能用单个站名）
 *
 * 现象：history 曾用 `RTK:${rover}` 单站名做键，多条基线共用同一
 *       流动站（A→R 与 B→R）时数据混进一组，同一时间戳出现多个
 *       不同 numSat（实测 44%~72% 的重复率），趋势图与 DOP 分级混算。
 * ══════════════════════════════════════════════════════════════ */
function checkStableKeys() {
  const idx = read(path.join(COLLECTOR, 'index.js'));
  if (!idx) { bad('规则2 缺少 collector/index.js'); return; }
  const src = stripComments(idx);

  /* history 键：必须含 base→rover 两端 */
  const keyLine = src.match(/const\s+key\s*=\s*`RTK:\$\{[^`]+\}`/);
  if (!keyLine) {
    bad('规则2 未找到 history 的 RTK 键生成（模式变更？需人工确认）');
  } else if (/base.*rover|who/.test(keyLine[0])) {
    ok('规则2 history 键含 base→rover 两端');
  } else {
    bad('规则2 history 键仍是单站名（多基线会混算）');
  }

  /* 其他历史键用 ageKeyOf / satHistoryBaselineKey（srcId 对） */
  for (const fn of ['ageKeyOf', 'satHistoryBaselineKey']) {
    const body = src.match(new RegExp(`function\\s+${fn}\\s*\\([^)]*\\)\\s*\\{([\\s\\S]{0,600}?)\\n\\}`));
    if (!body) { bad(`规则2 未找到 ${fn}`); continue; }
    if (/baseSrcId/.test(body[1]) && /roverSrcId/.test(body[1])) {
      ok(`规则2 ${fn} 使用 srcId 对`);
    } else {
      bad(`规则2 ${fn} 未使用 baseSrcId+roverSrcId`);
    }
  }

  /* 旧格式必须被丢弃，否则混算数据继续污染 */
  if (/legacy mixed-baseline|indexOf\('→'\) < 0/.test(idx)) {
    ok('规则2 加载时丢弃旧式单站名混合历史');
  } else {
    bad('规则2 未丢弃旧式混合历史（升级后会继续混算）');
  }
}

/* ══════════════════════════════════════════════════════════════
 * 规则 3：数值展示前必须有有效性过滤
 *
 * 现象：DOP 分级曾把 GSA 无解算时的 PDOP=0 算进「优秀」档，
 *       导致严重高估定位质量。0 在几何上不可能。
 * ══════════════════════════════════════════════════════════════ */
function checkValueGuards() {
  const p = path.join(JS, 'analysis-charts.js');
  const src = stripComments(read(p));
  if (!src) { bad('规则3 缺少 analysis-charts.js'); return; }

  /* DOP 分级必须排除 <=0：在类体内找 `> 0`（valid 闭包或 filter 条件均可） */
  const dopStart = src.indexOf('class DopQualityChart');
  const dopEnd = src.indexOf('class ', dopStart + 10);
  const dop = dopStart >= 0 ? src.slice(dopStart, dopEnd > 0 ? dopEnd : dopStart + 4000) : '';
  if (!dop) {
    bad('规则3 未找到 DopQualityChart');
  } else if (/>\s*0/.test(dop) && /pdop/.test(dop)) {
    ok('规则3 DOP 分级剔除 <=0 无效值');
  } else {
    bad('规则3 DOP 分级未剔除 0 值（会把无解算算成优秀）');
  }

  /* 剔除数必须判空，避免 Number(null)=0 */
  if (/Number\(b\.nb\)\s*-\s*Number\(b\.ns\)/.test(src)) {
    if (/b\.nb\s*!=\s*null|b\.nb\s*===\s*null/.test(src)) {
      ok('规则3 剔除数（nb-ns）有判空保护');
    } else {
      bad('规则3 剔除数直接相减，nb/ns 缺失时会算出错值');
    }
  }
}

/* ══════════════════════════════════════════════════════════════
 * 规则 4：i18n 词条完整（英文态不得回落到中文）
 *
 * 现象：新增视图的标题用了 t('三频可用性统计')，但词表只加了
 *       '三频可用性'，英文态显示中文。缺词条是静默失败，很难发现。
 * ══════════════════════════════════════════════════════════════ */
function checkI18n() {
  const i18nPath = path.join(JS, 'i18n.js');
  const i18n = read(i18nPath);
  if (!i18n) { bad('规则4 缺少 i18n.js'); return; }

  const targets = ['analysis-charts.js', 'main.js', 'baseline-panel.js', 'event-timeline.js',
    'freshness-heatmap.js', 'sat-delay-trend.js', 'quality-scatter.js', 'trend.js',
    'skyplot.js', 'station-panel.js'];
  const missing = new Set();
  /* 纯数值/符号阈值（如 ≤1s、>15s、±5m）在两种语言下写法相同，
   * 不需要词条；漏加会误报，这里按「不含任何中文」跳过。 */
  const needI18n = (k) => /[\u4e00-\u9fa5]/.test(k);
  for (const f of targets) {
    const p = path.join(JS, f);
    if (!exists(p)) continue;
    const src = stripComments(read(p));
    for (const m of src.matchAll(/\bt\('([^']+)'\)/g)) {
      const k = m[1];
      if (k === '2d') continue;   // getContext('2d') 误匹配
      if (!needI18n(k)) continue; // 纯符号阈值无需翻译
      if (!i18n.includes(`'${k}':`)) missing.add(k);
    }
  }
  if (!missing.size) ok('规则4 全部 t() 词条齐全');
  else bad(`规则4 缺 ${missing.size} 条词条：${[...missing].slice(0, 8).join(' / ')}${missing.size > 8 ? ' …' : ''}`);

  /* data-i18n 属性同样不能漏 */
  const html = read(path.join(ROOT, 'web', 'index.html'));
  const hmiss = new Set();
  for (const m of html.matchAll(/data-i18n(?:-title|-aria)?="([^"]+)"/g)) {
    if (!i18n.includes(`'${m[1]}':`)) hmiss.add(m[1]);
  }
  if (!hmiss.size) ok('规则4 全部 data-i18n 词条齐全');
  else bad(`规则4 缺 ${hmiss.size} 条 HTML 词条：${[...hmiss].slice(0, 8).join(' / ')}`);
}

/* ══════════════════════════════════════════════════════════════
 * 规则 5：视图接线完整（标签、容器、映射、实例、分发）
 * ══════════════════════════════════════════════════════════════ */
function checkWiring() {
  const html = read(path.join(ROOT, 'web', 'index.html'));
  const main = read(path.join(JS, 'main.js'));
  if (!html || !main) { bad('规则5 缺少 index.html 或 main.js'); return; }

  const tabs = [...html.matchAll(/data-view="(\w+)"/g)].map((m) => m[1]);
  const mapBlock = main.split('const map = {')[1];
  if (!mapBlock) { bad('规则5 未找到视图映射表'); return; }
  const mapped = [...mapBlock.split('};')[0].matchAll(/(\w+):\s*'view/g)].map((m) => m[1]);

  const notMapped = tabs.filter((v) => !mapped.includes(v));
  const notTabbable = mapped.filter((v) => !tabs.includes(v));
  if (notMapped.length) bad(`规则5 有标签无映射：${notMapped.join(', ')}`);
  else if (notTabbable.length) bad(`规则5 有映射无标签：${notTabbable.join(', ')}`);
  else ok(`规则5 ${tabs.length} 个视图标签与映射一一对应`);

  /* 每个 view 都要有容器 */
  const missingView = mapped.filter((v) => {
    const id = (mapBlock.split('};')[0].match(new RegExp(`${v}:\\s*'(view\\w+)'`)) || [])[1];
    return id && !html.includes(`id="${id}"`);
  });
  if (missingView.length) bad(`规则5 缺容器：${missingView.join(', ')}`);
  else ok('规则5 全部视图容器存在');
}

/* ══════════════════════════════════════════════════════════════
 * 规则 6：语法可解析（避免低级错误进包）
 * ══════════════════════════════════════════════════════════════ */
function checkSyntax() {
  const vm = require('vm');
  const targets = [
    path.join(JS, 'analysis-charts.js'), path.join(JS, 'main.js'),
    path.join(JS, 'baseline-panel.js'), path.join(JS, 'i18n.js'),
    path.join(COLLECTOR, 'index.js'), path.join(COLLECTOR, 'config.js')
  ];
  let badCount = 0;
  for (const p of targets) {
    if (!exists(p)) { bad(`规则6 缺少 ${path.basename(p)}`); badCount++; continue; }
    try { new vm.Script(read(p), { filename: p }); }
    catch (e) { bad(`规则6 语法错误 ${path.basename(p)}: ${e.message}`); badCount++; }
  }
  if (!badCount) ok(`规则6 ${targets.length} 个文件语法通过`);
}

/* ══════════════════════════════════════════════════════════════
 * 规则 7：广播预算（防止带宽悄悄涨回去）
 *
 * 现象：2026-12-08 实测稳态单帧 671 KB/s（3 个客户端 ≈ 2 MB/s），
 *       根因是 history 每组 420 点 × 9 组、satHistory 每组 120 点 × 77 组
 *       全部每秒下发，而前端任何时刻只画一条线。优化后降到 115 KB/s。
 *       这些数字很容易被后来者「顺手改大」，故设上限。
 * ══════════════════════════════════════════════════════════════ */
function checkPerfBudget() {
  const idx = stripComments(read(path.join(COLLECTOR, 'index.js')));
  const cfg = stripComments(read(path.join(COLLECTOR, 'config.js')));
  if (!idx || !cfg) { bad('规则7 缺少采集层文件'); return; }

  const num = (src, re) => {
    const m = src.match(re);
    return m ? Number(m[1]) : NaN;
  };

  const recent = num(idx, /const\s+TREND_RECENT\s*=\s*(\d+)/);
  const archive = num(idx, /const\s+TREND_ARCHIVE_MAX\s*=\s*(\d+)/);
  if (!Number.isFinite(recent) || !Number.isFinite(archive)) {
    bad('规则7 未找到 TREND_RECENT / TREND_ARCHIVE_MAX');
  } else {
    const perGroup = recent + archive;
    if (perGroup <= 220) ok(`规则7 单组趋势点数 ${perGroup} ≤ 220`);
    else bad(`规则7 单组趋势点数 ${perGroup} 超过 220（9 组即 ${Math.round(perGroup * 9 * 60 / 1024)} KB/帧）`);
  }

  const satWin = num(cfg, /satHistoryWindow:\s*(\d+)/);
  if (!Number.isFinite(satWin)) bad('规则7 未找到 satHistoryWindow');
  else if (satWin <= 60) ok(`规则7 逐星广播窗口 ${satWin} ≤ 60`);
  else bad(`规则7 逐星广播窗口 ${satWin} 超过 60（77 组即 ${Math.round(satWin * 77 * 70 / 1024)} KB/帧）`);

  /* 历史必须降频：每帧都发全量是 671 KB/s 的直接原因 */
  if (/HISTORY_EVERY\s*=\s*(\d+)/.test(idx) && /snapshotForPush\(withHistory\)/.test(idx)) {
    ok('规则7 历史字段按 HISTORY_EVERY 降频下发');
  } else {
    bad('规则7 历史字段未降频（每帧全量会导致带宽回到 600 KB/s 量级）');
  }

  /* 落盘间隔：全量重写大文件不能太频繁 */
  const saveMs = num(idx, /setInterval\(savePersistedHistory,\s*(\d+)\)/);
  if (!Number.isFinite(saveMs)) bad('规则7 未找到历史落盘定时器');
  else if (saveMs >= 180000) ok(`规则7 历史落盘间隔 ${saveMs / 1000}s ≥ 180s`);
  else bad(`规则7 历史落盘间隔 ${saveMs / 1000}s 过短（满窗文件约 10 MB，等于每天写数十 GB）`);

  /* 前端必须有历史缓存，否则降频会让曲线周期性闪空 */
  const main = stripComments(read(path.join(JS, 'main.js')));
  if (/_histCache/.test(main)) ok('规则7 前端缓存降频缺失的历史字段');
  else bad('规则7 前端未缓存历史，降频后曲线会闪空');
}

/* ══════════════════════════════════════════════════════════════
 * 规则 8：站名对匹配必须走公共函数
 *
 * 现象：history/latest 的 key 从 `RTK:站名` 改为 `RTK:base→rover` 后，
 *       main.js 里三处各自实现的 `who === name` 判断没同步更新，导致
 *       「天空图恒显无数据」「趋势图取不到组」。现已统一到
 *       U.stationPairHas，这里禁止再出现裸比较。
 * ══════════════════════════════════════════════════════════════ */
function checkStationMatch() {
  const theme = read(path.join(JS, 'theme.js'));
  if (!/stationPairHas\s*:\s*function/.test(theme)) {
    bad('规则8 theme.js 缺少 stationPairHas 公共函数');
    return;
  }
  ok('规则8 stationPairHas 公共函数存在');

  const main = stripComments(read(path.join(JS, 'main.js')));
  /* 裸比较：split(':'))[1] 后直接 === / !== name 这类写法 */
  const bare = /who\s*[!=]==\s*(?:station|name)\b/g;
  const hits = main.match(bare);
  if (!hits) {
    ok('规则8 main.js 无裸站名比较');
  } else {
    bad(`规则8 main.js 仍有 ${hits.length} 处裸站名比较（应改用 U.stationPairHas）`);
  }

  /* 三处按站查组的逻辑都应引用公共函数 */
  const uses = (main.match(/U\.stationPairHas/g) || []).length;
  if (uses >= 3) ok(`规则8 ${uses} 处按站查组均使用公共函数`);
  else bad(`规则8 仅 ${uses} 处使用 U.stationPairHas（预期 ≥3：天空图、参与星、趋势取组）`);
}

/* ══════════════════════════════════════════════════════════════ */
console.log('mcors 数据准确性校验\n' + '='.repeat(56));
checkSatDedup();
checkStableKeys();
checkValueGuards();
checkI18n();
checkWiring();
checkSyntax();
checkPerfBudget();
checkStationMatch();
console.log('='.repeat(56));
console.log(`通过 ${passed} 项，失败 ${failed} 项`);
if (!failed) console.log('结论：准确性、性能预算与键匹配均未回归。');
else console.log('结论：存在回归，按上面 [FAIL] 逐条修。');
process.exit(failed ? 1 : 0);
