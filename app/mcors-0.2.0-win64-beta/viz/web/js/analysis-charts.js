/**
 * 分析抽屉图表（原生 Canvas，零依赖）
 *
 * 五个视图共用一套轻量基类 LineChart：
 *   1) 双差质量    dd-quality       离散度/残差RMS 随时间的折线
 *   2) 大气模型对比 atmos-compare    载波估计 vs 模型值的散点
 *   3) 坐标稳定性   station-stability 各站 ECEF 相对基准的偏移
 *   4) 固定率趋势   fix-rate         FIX 占比随时间
 *   5) 模糊度一致性 amb-consistency  逐方程模糊度聚簇
 *
 * 统一约定：
 *   - 每个视图独占整块分析抽屉宽度，不并排，避免拥挤。
 *   - 共享 canvas 挂载 / DPR / resize / 网格 / 悬停提示。
 *   - 白底、细线、小箭头风格，与基线表/网图保持同一视觉语言。
 */
(function (global) {
  'use strict';

  const U = global.MCORS.util;
  const t = U.t;

  const FONT = '-apple-system, "Segoe UI", sans-serif';
  const MONO = 'ui-monospace, Consolas, monospace';
  const C_GRID = 'rgba(140,150,165,0.16)';
  const C_AXIS = 'rgba(140,150,165,0.42)';
  const C_TEXT = '#8b97a6';
  const C_LABEL = '#5a6675';
  const C_TIPBG = 'rgba(28,37,48,.94)';

  /** 折线/散点通用基类：负责画布、坐标映射、网格、悬停。 */
  class BaseChart {
    constructor(box) {
      this.box = (typeof box === 'string') ? document.getElementById(box) : box;
      if (!this.box) return;
      this.canvas = U.mountCanvas(this.box);
      if (!this.canvas) return;
      this.ctx = this.canvas.getContext('2d');
      this.hover = -1;
      this.series = [];
      this._onResize = () => { this.resize(); this.render(); };
      global.addEventListener('resize', this._onResize);
      this.canvas.addEventListener('mousemove', (e) => this._onMove(e));
      this.canvas.addEventListener('mouseleave', () => {
        if (this.hover !== -1) { this.hover = -1; this.render(); }
      });
      this.resize();
    }

    destroy() {
      if (this._onResize) global.removeEventListener('resize', this._onResize);
      this._onResize = null;
    }

    resize() {
      if (!this.canvas) return;
      const rect = this.canvas.getBoundingClientRect();
      const dpr = global.devicePixelRatio || 1;
      const w = Math.max(240, rect.width || this.box.clientWidth || 600);
      const h = Math.max(120, rect.height || this.box.clientHeight || 200);
      this.canvas.width = Math.round(w * dpr);
      this.canvas.height = Math.round(h * dpr);
      if (this.ctx && this.ctx.setTransform) this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      this.w = w;
      this.h = h;
    }

    _pad() {
      /* l 从 52 加到 66：y 轴刻度要带单位（如 "-0.123 m"、"120 条"），
       * 10px 等宽字体下约 48~56px 宽，原留白会把单位挤出画布。 */
      return { l: 66, r: 16, t: 24, b: 26 };
    }

    _empty(msg) {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      ctx.fillStyle = C_TEXT;
      ctx.font = `12px ${FONT}`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(msg || t('暂无数据'), this.w / 2, this.h / 2);
    }

    /** 画水平刻度与网格。range={min,max,ticks,fmt} */
    _yGrid(p, plotW, plotH, range) {
      const ctx = this.ctx;
      ctx.lineWidth = 1;
      ctx.font = `10px ${MONO}`;
      for (let i = 0; i <= range.ticks; i++) {
        const v = range.min + ((range.max - range.min) * i) / range.ticks;
        const y = p.t + plotH - ((v - range.min) / (range.max - range.min || 1)) * plotH;
        ctx.strokeStyle = C_GRID;
        ctx.beginPath(); ctx.moveTo(p.l, y); ctx.lineTo(p.l + plotW, y); ctx.stroke();
        ctx.fillStyle = C_TEXT;
        ctx.textAlign = 'right';
        ctx.textBaseline = 'middle';
        ctx.fillText(range.fmt ? range.fmt(v) : String(Math.round(v)), p.l - 6, y);
      }
      ctx.strokeStyle = C_AXIS;
      ctx.beginPath();
      ctx.moveTo(p.l, p.t); ctx.lineTo(p.l, p.t + plotH);
      ctx.lineTo(p.l + plotW, p.t + plotH);
      ctx.stroke();
    }

    /** 画时间轴刻度。points 为含 ts 的数组，显示 5 个 HH:MM:SS。 */
    _tAxis(p, plotW, plotH, points) {
      const ctx = this.ctx;
      if (!points.length) return;
      const t0 = points[0].ts, t1 = points[points.length - 1].ts;
      const span = t1 - t0 || 1;
      ctx.font = `10px ${MONO}`;
      ctx.fillStyle = C_TEXT;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'top';
      for (let i = 0; i <= 4; i++) {
        const x = p.l + (plotW * i) / 4;
        const at = t0 + (span * i) / 4;
        ctx.fillText(U.clock(at), x, p.t + plotH + 5);
      }
    }

    /** 悬停浮层，lines 为字符串数组。 */
    _tip(x, y, lines, plotW, plotH, p) {
      const ctx = this.ctx;
      ctx.font = `10px ${FONT}`;
      const tw = Math.max(...lines.map((s) => ctx.measureText(s).width)) + 14;
      const th = lines.length * 13 + 8;
      let tx = x + 10, ty = y - th - 6;
      if (tx + tw > this.w - 6) tx = x - tw - 10;
      if (ty < p.t) ty = y + 10;
      if (ty + th > p.t + plotH) ty = p.t + plotH - th - 2;
      ctx.fillStyle = C_TIPBG;
      ctx.beginPath();
      ctx.roundRect ? ctx.roundRect(tx, ty, tw, th, 5) : ctx.rect(tx, ty, tw, th);
      ctx.fill();
      ctx.fillStyle = '#fff';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'top';
      lines.forEach((line, i) => ctx.fillText(line, tx + 7, ty + 6 + i * 13));
    }

    _title(text, right) {
      const ctx = this.ctx;
      ctx.textAlign = 'left';
      ctx.textBaseline = 'alphabetic';
      ctx.font = `600 11px ${FONT}`;
      ctx.fillStyle = C_LABEL;
      ctx.fillText(text, 10, 14);
      if (right) {
        ctx.textAlign = 'right';
        ctx.font = `10px ${MONO}`;
        ctx.fillStyle = C_TEXT;
        /* 左标题与右副标题在同一行。窄容器下两段会叠在一起，
         * 先量宽度，放不下就把副标题逐字截短并加省略号。 */
        const leftW = ctx.measureText(text).width;
        const room = this.w - 12 - (10 + leftW) - 10;   // 右边界 - 左标题右缘 - 间距
        let r = String(right);
        if (room > 12 && ctx.measureText(r).width > room) {
          while (r.length > 1 && ctx.measureText(r + '…').width > room) r = r.slice(0, -1);
          r += '…';
        } else if (room <= 12) {
          r = '';   // 连省略号都放不下，整段不画，避免压住标题
        }
        if (r) ctx.fillText(r, this.w - 12, 14);
      }
    }

    /** 子类实现：返回 [{ts, values:[...]}] 等；这里只给空实现。 */
    setData() { this.render(); }
    render() {}
    _onMove() {}
  }

  /* ------------------------------------------------------------------ *
   * 1) 卫星观测质量：逐基线的观测星数(nb)与解算星数(ns)分组柱状。
   *    当前引擎 $BLSOLS 不输出 dd/atm 汇总行，故改用真实存在的
   *    nb/ns/ageS/poserr 字段衡量观测质量。ns 明显低于 nb 说明有卫星
   *    被剔除，是解算质量的直接信号。
   * ------------------------------------------------------------------ */
  class DdQualityChart extends BaseChart {
    setData(rows) {
      this.rows = (Array.isArray(rows) ? rows : []).filter((b) =>
        b && (Number.isFinite(b.nb) || Number.isFinite(b.ns)));
      this.hover = -1;
      this.resize(); this.render();
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.rows.length) { this._empty(t('暂无观测质量数据')); return; }
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      let max = 1;
      for (const b of this.rows) max = Math.max(max, b.nb || 0, b.ns || 0);
      const yMax = Math.ceil(max / 5) * 5;
      this._yGrid(p, plotW, plotH, { min: 0, max: yMax, ticks: 4,
        fmt: (v) => v.toFixed(0) + ' ' + t('颗') });
      this._title(t('观测星数 × 解算星数'), `${this.rows.length} ${t('条基线')}`);

      const n = this.rows.length;
      const slot = plotW / n;
      const bw = Math.max(2, Math.min(9, slot * 0.32));
      this.rows.forEach((b, i) => {
        const cx = p.l + slot * (i + 0.5);
        const color = U.colorOf(b.stat);
        // nb 浅色底柱，ns 深色实柱
        if (Number.isFinite(b.nb)) {
          const h = (b.nb / yMax) * plotH;
          ctx.fillStyle = 'rgba(140,150,165,0.28)';
          ctx.fillRect(cx - bw - 1, p.t + plotH - h, bw, h);
        }
        if (Number.isFinite(b.ns)) {
          const h = (b.ns / yMax) * plotH;
          ctx.fillStyle = color;
          ctx.fillRect(cx + 1, p.t + plotH - h, bw, h);
        }
        if (this.hover === i) {
          ctx.strokeStyle = 'rgba(37,99,235,0.5)';
          ctx.lineWidth = 1;
          ctx.strokeRect(cx - bw - 2, p.t, bw * 2 + 4, plotH);
        }
      });

      // 图例
      ctx.font = `10px ${FONT}`;
      ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
      const ly = p.t + 8;
      ctx.fillStyle = 'rgba(140,150,165,0.5)'; ctx.fillRect(p.l + 8, ly - 3, 8, 6);
      ctx.fillStyle = C_LABEL; ctx.fillText(t('观测星数'), p.l + 20, ly);
      ctx.fillStyle = '#16a34a'; ctx.fillRect(p.l + 92, ly - 3, 8, 6);
      ctx.fillText(t('解算星数'), p.l + 104, ly);

      if (this.hover >= 0 && this.hover < n) {
        const b = this.rows[this.hover];
        const cx = p.l + slot * (this.hover + 0.5);
        this._tip(cx, p.t + plotH * 0.5, [
          `${b.baseName || b.baseSrcId}→${b.roverName || b.roverSrcId}`,
          `${t('观测星数')} ${b.nb == null ? '—' : b.nb} · ${t('解算星数')} ${b.ns == null ? '—' : b.ns}`,
          /* nb/ns 任一缺失时不能相减：Number(null)=0 会算出"剔除 9"这种错值 */
          `${t('剔除')} ${(Number.isFinite(Number(b.nb)) && Number.isFinite(Number(b.ns)) && b.nb != null && b.ns != null)
            ? (Number(b.nb) - Number(b.ns)).toFixed(0) : '—'} ${t('颗')}`,
          U.labelOf(b.stat)
        ], plotW, plotH, p);
      }
    }

    _onMove(e) {
      if (!this.rows || !this.rows.length) return;
      const rect = this.canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const p = this._pad(), plotW = this.w - p.l - p.r;
      if (mx < p.l - 6 || mx > p.l + plotW + 6) {
        if (this.hover !== -1) { this.hover = -1; this.render(); }
        return;
      }
      const i = Math.floor(((mx - p.l) / plotW) * this.rows.length);
      const idx = Math.max(0, Math.min(this.rows.length - 1, i));
      if (idx !== this.hover) { this.hover = idx; this.render(); }
    }
  }

  /* ------------------------------------------------------------------ *
   * 2) 大气延迟对比：逐星电离层(iond) × 对流层(trpd)延迟散点。
   *    当前引擎不输出模型值字段，故改为对比两种真实延迟分量的相对量级。
   *    点按高度角着色：低仰角延迟通常更大，可用于识别异常星。
   * ------------------------------------------------------------------ */
  class AtmosCompareChart extends BaseChart {
    constructor(box) {
      super(box);
      this.allRows = [];
      this.filter = '';
    }

    /** 按基线名过滤；空串表示全部。 */
    setFilter(name) {
      this.filter = name || '';
      this._applyFilter();
      this.render();
    }

    _applyFilter() {
      this.rows = this.filter
        ? this.allRows.filter((q) => q.bl === this.filter)
        : this.allRows;
      this.hover = -1;
    }

    setData(rows) {
      const pts = [];
      const seen = new Set();
      for (const b of (Array.isArray(rows) ? rows : [])) {
        const bl = `${b && (b.baseName || b.baseSrcId)}→${b && (b.roverName || b.roverSrcId)}`;
        for (const s of (b && b.sats) || []) {
          if (!s || !Number.isFinite(s.iond) || !Number.isFinite(s.trpd)) continue;
          /* 同一颗星的 L1/L2/L5 三行数值相同，散点会完全重叠。
           * 这里按「基线+卫星」去重，避免标题卫星数虚高 3 倍。
           * 逐星延迟分布图（AmbConsistencyChart）按频点分色，那里不去重。 */
          const id = `${bl}|${s.prn}`;
          if (seen.has(id)) continue;
          seen.add(id);
          pts.push({
            b, prn: s.prn, ion: s.iond, trop: s.trpd,
            el: Number.isFinite(s.el) ? s.el : null,
            bl
          });
        }
      }
      this.allRows = pts;
      this._applyFilter();
      this.resize(); this.render();
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.rows.length) { this._empty(t('暂无大气延迟数据')); return; }
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      let xMin = 0, xMax = 0.05, yMin = 0, yMax = 0.05;
      for (const q of this.rows) {
        xMin = Math.min(xMin, q.ion); xMax = Math.max(xMax, q.ion);
        yMin = Math.min(yMin, q.trop); yMax = Math.max(yMax, q.trop);
      }
      const xPad = (xMax - xMin) * 0.1 || 0.01;
      const yPad = (yMax - yMin) * 0.1 || 0.01;
      const rx = { min: xMin - xPad, max: xMax + xPad };
      const ry = { min: yMin - yPad, max: yMax + yPad };
      const xAt = (v) => p.l + ((v - rx.min) / (rx.max - rx.min || 1)) * plotW;
      const yAt = (v) => p.t + plotH - ((v - ry.min) / (ry.max - ry.min || 1)) * plotH;

      ctx.lineWidth = 1; ctx.font = `10px ${MONO}`;
      for (let i = 0; i <= 4; i++) {
        const xv = rx.min + (rx.max - rx.min) * i / 4;
        const yv = ry.min + (ry.max - ry.min) * i / 4;
        ctx.strokeStyle = C_GRID;
        ctx.beginPath(); ctx.moveTo(xAt(xv), p.t); ctx.lineTo(xAt(xv), p.t + plotH); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(p.l, yAt(yv)); ctx.lineTo(p.l + plotW, yAt(yv)); ctx.stroke();
        ctx.fillStyle = C_TEXT;
        ctx.textAlign = 'center'; ctx.textBaseline = 'top';
        ctx.fillText(xv.toFixed(2) + ' m', xAt(xv), p.t + plotH + 5);
        ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
        ctx.fillText(yv.toFixed(2) + ' m', p.l - 6, yAt(yv));
      }
      ctx.strokeStyle = C_AXIS;
      ctx.beginPath(); ctx.moveTo(p.l, p.t); ctx.lineTo(p.l, p.t + plotH);
      ctx.lineTo(p.l + plotW, p.t + plotH); ctx.stroke();
      this._title(t('电离层 × 对流层延迟'), `${this.rows.length} ${t('颗卫星')}`);

      this._pts = this.rows.map((q) => ({ ...q, sx: xAt(q.ion), sy: yAt(q.trop) }));
      this._pts.forEach((q, i) => {
        // 低仰角偏暖色，高仰角偏冷色
        const el = q.el == null ? 45 : q.el;
        const color = el < 15 ? '#dc2626' : el < 30 ? '#f59e0b' : '#0ea5e9';
        ctx.beginPath();
        ctx.arc(q.sx, q.sy, this.hover === i ? 5 : 3, 0, Math.PI * 2);
        ctx.fillStyle = color; ctx.globalAlpha = this.hover === i ? 1 : 0.72;
        ctx.fill(); ctx.globalAlpha = 1;
      });

      ctx.font = `10px ${FONT}`;
      ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
      const ly = p.t + 8;
      ctx.fillStyle = '#dc2626'; ctx.beginPath(); ctx.arc(p.l + 10, ly, 3, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = C_LABEL; ctx.fillText('<15°', p.l + 17, ly);
      ctx.fillStyle = '#f59e0b'; ctx.beginPath(); ctx.arc(p.l + 62, ly, 3, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = C_LABEL; ctx.fillText('15-30°', p.l + 69, ly);
      ctx.fillStyle = '#0ea5e9'; ctx.beginPath(); ctx.arc(p.l + 122, ly, 3, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = C_LABEL; ctx.fillText('>30°', p.l + 129, ly);

      if (this.hover >= 0 && this._pts[this.hover]) {
        const q = this._pts[this.hover];
        this._tip(q.sx, q.sy, [
          q.bl, q.prn || '—',
          `${t('电离层')} ${q.ion.toFixed(3)} m`,
          `${t('对流层')} ${q.trop.toFixed(3)} m`,
          `${t('高度角')} ${q.el == null ? '—' : q.el.toFixed(1) + '°'}`
        ], plotW, plotH, p);
      }
    }

    _onMove(e) {
      if (!this._pts || !this._pts.length) return;
      const rect = this.canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left, my = e.clientY - rect.top;
      let best = -1, bd = 100;
      this._pts.forEach((q, i) => {
        const d = Math.hypot(q.sx - mx, q.sy - my);
        if (d < bd) { bd = d; best = i; }
      });
      if (best !== this.hover) { this.hover = bd < 12 ? best : -1; this.render(); }
    }
  }

  /* ------------------------------------------------------------------ *
   * 3) 定位误差稳定性：各基线 poserr（ΔX/ΔY/ΔZ/合成模）随时间。
   *    数据即基线详情 POSITION ERROR 面板的那组数，逐历元变化。
   *    通过 setMetric('x'|'y'|'z'|'norm') 切换要看的分量。
   * ------------------------------------------------------------------ */
  class StationStabilityChart extends BaseChart {
    constructor(box) {
      super(box);
      this.metric = 'norm';
      this.series = [];
      this.allSeries = [];
      this.filter = '';
      this.names = {};
      this.legendScroll = 0;
      /* 右侧图例超量时滚轮滚动。只在图例区内滚动，不干扰页面。 */
      if (this.canvas) {
        this.canvas.addEventListener('wheel', (e) => {
          if (!this._legendHit || !this._legendHit(e)) return;
          e.preventDefault();
          this.legendScroll = Math.max(0, this.legendScroll + (e.deltaY > 0 ? 1 : -1));
          this.render();
        }, { passive: false });
      }
    }

    /** 切换分量：x/y/z/norm。由外部按钮调用。 */
    setMetric(m) {
      if (['x', 'y', 'z', 'norm'].indexOf(m) < 0) return;
      this.metric = m;
      this.render();
    }

    /** 按站名对过滤；空串表示全部。 */
    setFilter(name) {
      this.filter = name || '';
      this._applyFilter();
      this.render();
    }

    _applyFilter() {
      this.series = this.filter
        ? this.allSeries.filter((s) => s.label === this.filter)
        : this.allSeries;
      this.legendScroll = 0;
      this.hover = -1;
    }

    setData(history, names) {
      const src = history || {};
      const keep = {};
      for (const [key, arr] of Object.entries(src)) {
        if (!Array.isArray(arr) || !arr.length) continue;
        /* 广播侧已按 trimHistoryGroup 抽稀（首点+近期全分辨率），
         * 前端不再二次截断，否则长度短期轴会被砍回约 9 分钟。 */
        keep[key] = arr;
      }
      this.names = names || {};
      /* 站名比 srcId 对长，按名字长度排序让长的先出现，
       * 图例宽度取所有名字的最大测量值，避免右侧文字被截断。 */
      this.allSeries = Object.keys(keep).map((key) => ({
        key, rows: keep[key], label: this.names[key] || key
      }));
      this._applyFilter();
      this.resize(); this.render();
    }

    /** 右侧图例区宽度：按最长站名动态算，限制 110~180px。 */
    _legendWidth() {
      const ctx = this.ctx;
      if (!ctx) return 130;
      ctx.font = `10px ${FONT}`;
      let max = 60;
      for (const s of this.series) max = Math.max(max, ctx.measureText(s.label).width);
      return Math.max(110, Math.min(180, max + 26));
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.series.length) { this._empty(t('暂无定位误差数据')); return; }
      /* 右侧留出图例区，曲线绘图区相应变窄，两者不重叠。
       * 顶部 t 从默认 24 提到 40：标题下多一行口径说明，否则会压网格。 */
      const legendW = this._legendWidth();
      const p = Object.assign({}, this._pad(), { r: legendW + 14, t: 40 });
      const plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      const t0 = Math.min(...this.series.map((s) => s.rows[0].ts));
      const t1 = Math.max(...this.series.map((s) => s.rows[s.rows.length - 1].ts));
      const span = t1 - t0 || 1;

      const m = this.metric;
      const val = (v) => m === 'norm' ? (Number.isFinite(v.norm) ? v.norm : Math.hypot(v.x, v.y, v.z)) : v[m];
      let min = 0, max = 0.05;
      for (const s of this.series) for (const v of s.rows) {
        const x = val(v);
        if (Number.isFinite(x)) { min = Math.min(min, x); max = Math.max(max, x); }
      }
      /* 三分量有正有负，纵轴跨 0；合成模只有正值从 0 起。 */
      if (m !== 'norm') { max = Math.max(Math.abs(min), max); min = -max; }
      const pad = (max - min) * 0.1 || 0.01;
      const rMin = m === 'norm' ? 0 : min - pad;
      const rMax = max + pad;
      const yAt = (v) => p.t + plotH - ((v - rMin) / (rMax - rMin || 1)) * plotH;

      this._yGrid(p, plotW, plotH, { min: rMin, max: rMax, ticks: 4,
        fmt: (v) => v.toFixed(3) + ' m' });
      this._tAxis(p, plotW, plotH, this.series[0].rows);

      const metricName = { x: 'ΔX', y: 'ΔY', z: 'ΔZ', norm: t('合成模') }[m];
      this._title(`${t('定位误差稳定性')} · ${metricName}`, `${this.series.length} ${t('条基线')}`);

      /* 口径说明：基线写作 A→B 时 A 是基准站、B 是流动站（与基线表一致），
       * 曲线画的是流动站 B 的坐标相对其基准值的变化，基准站固定不动。
       * 不写清楚容易被误读成「两站都在动」或「A 的变化」。
       * 合成模再补一句定义，避免非专业用户不知道它是三个分量的合量。 */
      const hint = m === 'norm'
        ? t('曲线为流动站（后者）坐标相对基准值的变化；合成模 = √(ΔX²+ΔY²+ΔZ²)')
        : t('曲线为流动站（后者）坐标相对基准值的变化，基准站固定不动');
      ctx.font = `11px ${FONT}`;
      ctx.fillStyle = C_TEXT;
      ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      /* 窄容器下按可用宽度截断，避免压到右侧图例。 */
      let hintText = hint;
      const room = this.w - p.l - p.r - 4;
      if (ctx.measureText(hintText).width > room) {
        while (hintText.length > 4 && ctx.measureText(hintText + '…').width > room) {
          hintText = hintText.slice(0, -1);
        }
        hintText += '…';
      }
      ctx.fillText(hintText, p.l + 2, 20);

      const palette = ['#2563eb', '#16a34a', '#f59e0b', '#8b5cf6', '#0891b2', '#db2777', '#65a30d'];
      this.series.forEach((s, si) => {
        ctx.strokeStyle = palette[si % palette.length];
        ctx.lineWidth = 1.5; ctx.beginPath();
        let started = false;
        s.rows.forEach((v) => {
          const yv = val(v);
          if (!Number.isFinite(yv)) return;
          const x = p.l + ((v.ts - t0) / span) * plotW;
          const y = yAt(yv);
          started ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
          started = true;
        });
        ctx.stroke();
      });

      /* 右侧图例：站名、纵向排列、超量可滚轮滚动。
       * 每项一行，色块+文字；底部显示「还有 N 条」提示可滚动。 */
      const lx = p.l + plotW + 12;
      const lineH = 14;
      const maxRows = Math.max(1, Math.floor((plotH - 4) / lineH));
      const total = this.series.length;
      const maxScroll = Math.max(0, total - maxRows);
      if (this.legendScroll > maxScroll) this.legendScroll = maxScroll;
      const start = this.legendScroll;
      const end = Math.min(total, start + maxRows);

      ctx.save();
      ctx.beginPath();
      ctx.rect(lx - 4, p.t, legendW, plotH);
      ctx.clip();
      ctx.font = `10px ${FONT}`;
      ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
      for (let i = start; i < end; i++) {
        const s = this.series[i];
        const ly = p.t + 6 + (i - start) * lineH;
        ctx.fillStyle = palette[i % palette.length];
        ctx.fillRect(lx, ly - 1, 8, 3);
        ctx.fillStyle = C_LABEL;
        ctx.fillText(s.label, lx + 12, ly);
      }
      ctx.restore();

      if (maxScroll > 0) {
        ctx.font = `9px ${FONT}`;
        ctx.fillStyle = C_TEXT;
        ctx.textAlign = 'right'; ctx.textBaseline = 'bottom';
        ctx.fillText(`${t('还有')} ${total - end} ${t('条')} ↕`, this.w - 8, p.t + plotH);
      }
      /* 供 wheel 事件判断是否落在图例区。 */
      this._legendHit = (e) => {
        const rect = this.canvas.getBoundingClientRect();
        return e.clientX - rect.left >= lx - 6 && e.clientY - rect.top >= p.t &&
               e.clientY - rect.top <= p.t + plotH;
      };
    }
  }

  /* ------------------------------------------------------------------ *
   * 4) 固定率趋势：每历元 FIX/FIXDEG 占比随时间，面积填充折线。
   * ------------------------------------------------------------------ */
  class FixRateChart extends BaseChart {
    setData(rows) {
      this.rows = (Array.isArray(rows) ? rows : []).filter((v) =>
        v && Number.isFinite(v.ts) && Number.isFinite(v.rate));
      this.hover = -1;
      this.resize(); this.render();
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.rows.length) { this._empty(t('暂无固定率数据')); return; }
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      this._yGrid(p, plotW, plotH, { min: 0, max: 100, ticks: 4, fmt: (v) => v.toFixed(0) + '%' });
      this._tAxis(p, plotW, plotH, this.rows);
      /* 按时间戳映射 x：广播对长历史做了抽稀，点不再等间隔，
       * 若按索引等距画会与 _tAxis 的时间刻度错位。 */
      const t0 = this.rows[0].ts, t1 = this.rows[this.rows.length - 1].ts;
      const span = t1 - t0 || 1;
      const xAt = (i) => p.l + ((this.rows[i].ts - t0) / span) * plotW;
      const yAt = (v) => p.t + plotH - (v / 100) * plotH;

      // 面积
      ctx.beginPath();
      ctx.moveTo(xAt(0), p.t + plotH);
      this.rows.forEach((v, i) => ctx.lineTo(xAt(i), yAt(v.rate)));
      ctx.lineTo(xAt(this.rows.length - 1), p.t + plotH);
      ctx.closePath();
      ctx.fillStyle = 'rgba(22,163,74,0.10)'; ctx.fill();
      // 折线
      ctx.strokeStyle = '#16a34a'; ctx.lineWidth = 1.8; ctx.beginPath();
      this.rows.forEach((v, i) => {
        const x = xAt(i), y = yAt(v.rate);
        i ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
      });
      ctx.stroke();

      const last = this.rows[this.rows.length - 1];
      this._title(t('模糊度固定率趋势'), `${last.fix}/${last.total} FIX`);
      this.rows.forEach((v, i) => {
        if (this.hover === i) {
          ctx.beginPath(); ctx.arc(xAt(i), yAt(v.rate), 4, 0, Math.PI * 2);
          ctx.fillStyle = '#16a34a'; ctx.fill();
          this._tip(xAt(i), yAt(v.rate), [
            U.clock(v.ts),
            `${t('固定率')} ${v.rate.toFixed(1)}%`,
            `${v.fix}/${v.total} ${t('条基线')}`
          ], plotW, plotH, p);
        }
      });
    }

    _onMove(e) {
      if (!this.rows || !this.rows.length) return;
      const rect = this.canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const p = this._pad(), plotW = this.w - p.l - p.r;
      if (mx < p.l - 6 || mx > p.l + plotW + 6) {
        if (this.hover !== -1) { this.hover = -1; this.render(); }
        return;
      }
      /* 按时间找最近点，与按 ts 映射的横轴一致。 */
      const t0 = this.rows[0].ts, t1 = this.rows[this.rows.length - 1].ts;
      const span = t1 - t0 || 1;
      const target = t0 + ((mx - p.l) / plotW) * span;
      let idx = 0, best = Infinity;
      for (let k = 0; k < this.rows.length; k++) {
        const d = Math.abs(this.rows[k].ts - target);
        if (d < best) { best = d; idx = k; }
      }
      if (idx !== this.hover) { this.hover = idx; this.render(); }
    }
  }

  /* ------------------------------------------------------------------ *
   * 5) 逐星延迟一致性：双差大气延迟(atmo)随高度角(el)的分布。
   *    当前引擎不输出逐方程模糊度，故改用真实存在的逐星双差延迟。
   *    同高度角的延迟若离散很大，说明该方向的大气模型或观测存在异常。
   *    横轴=高度角(°)，纵轴=双差大气延迟(m)，按频点分色。
   * ------------------------------------------------------------------ */
  class AmbConsistencyChart extends BaseChart {
    constructor(box) {
      super(box);
      this.allRows = [];
      this.filter = '';
    }

    setFilter(name) {
      this.filter = name || '';
      this._applyFilter();
      this.render();
    }

    _applyFilter() {
      this.rows = this.filter
        ? this.allRows.filter((q) => q.bl === this.filter)
        : this.allRows;
      this.hover = -1;
    }

    setData(rows) {
      const pts = [];
      for (const b of (Array.isArray(rows) ? rows : [])) {
        for (const s of (b && b.sats) || []) {
          if (!s || !Number.isFinite(s.el) || !Number.isFinite(s.atmo)) continue;
          pts.push({
            b, prn: s.prn, el: s.el, atmo: s.atmo,
            freq: Number.isFinite(s.freq) ? s.freq : null,
            bl: `${b.baseName || b.baseSrcId}→${b.roverName || b.roverSrcId}`
          });
        }
      }
      this.allRows = pts;
      this._applyFilter();
      this.resize(); this.render();
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.rows.length) { this._empty(t('暂无逐星延迟数据')); return; }
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      let yMin = 0, yMax = 0.05;
      for (const q of this.rows) {
        yMin = Math.min(yMin, q.atmo); yMax = Math.max(yMax, q.atmo);
      }
      const pad = (yMax - yMin) * 0.1 || 0.01;
      const ry = { min: yMin - pad, max: yMax + pad, ticks: 4,
        fmt: (v) => v.toFixed(2) + ' m' };
      this._yGrid(p, plotW, plotH, ry);
      const xAt = (el) => p.l + (el / 90) * plotW;
      const yAt = (v) => p.t + plotH - ((v - ry.min) / (ry.max - ry.min || 1)) * plotH;

      ctx.font = `10px ${MONO}`;
      ctx.fillStyle = C_TEXT;
      ctx.textAlign = 'center'; ctx.textBaseline = 'top';
      for (let i = 0; i <= 6; i++) {
        const el = i * 15;
        ctx.fillText(el + '°', xAt(el), p.t + plotH + 5);
      }
      this._title(t('逐星延迟 × 高度角'), `${this.rows.length} ${t('条观测')}`);

      const fColors = ['#2563eb', '#16a34a', '#f59e0b'];
      this._pts = this.rows.map((q) => ({ ...q, sx: xAt(q.el), sy: yAt(q.atmo) }));
      this._pts.forEach((q, i) => {
        const color = q.freq == null ? '#64748b' : fColors[q.freq % fColors.length];
        ctx.beginPath();
        ctx.arc(q.sx, q.sy, this.hover === i ? 5 : 2.8, 0, Math.PI * 2);
        ctx.fillStyle = color; ctx.globalAlpha = this.hover === i ? 1 : 0.68;
        ctx.fill(); ctx.globalAlpha = 1;
      });

      ctx.font = `10px ${FONT}`;
      ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
      const ly = p.t + 8;
      ['L1', 'L2', 'L5'].forEach((label, i) => {
        ctx.fillStyle = fColors[i];
        ctx.beginPath(); ctx.arc(p.l + 10 + i * 56, ly, 3, 0, Math.PI * 2); ctx.fill();
        ctx.fillStyle = C_LABEL;
        ctx.fillText(label, p.l + 17 + i * 56, ly);
      });

      if (this.hover >= 0 && this._pts[this.hover]) {
        const q = this._pts[this.hover];
        this._tip(q.sx, q.sy, [
          q.bl, `${q.prn || '—'} · ${q.freq == null ? '—' : ['L1','L2','L5'][q.freq % 3]}`,
          `${t('双差大气延迟')} ${q.atmo.toFixed(3)} m`,
          `${t('高度角')} ${q.el.toFixed(1)}°`
        ], plotW, plotH, p);
      }
    }

    _onMove(e) {
      if (!this._pts || !this._pts.length) return;
      const rect = this.canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left, my = e.clientY - rect.top;
      let best = -1, bd = 100;
      this._pts.forEach((q, i) => {
        const d = Math.hypot(q.sx - mx, q.sy - my);
        if (d < bd) { bd = d; best = i; }
      });
      if (best !== this.hover) { this.hover = bd < 12 ? best : -1; this.render(); }
    }
  }

  /* ------------------------------------------------------------------ *
   * 6) 高度角分层质量：把当前帧所有逐星观测按高度角分档，
   *    每档画「双差大气延迟」均值柱 + 观测数，低仰角延迟更大一目了然。
   *    数据来自 baselines[].sats（el/atmo/trpd/iond 均为真实字段）。
   * ------------------------------------------------------------------ */
  class ElevationQualityChart extends BaseChart {
    constructor(box) {
      super(box);
      this.buckets = [];
    }

    /* 横轴下方两行（档位 + 观测数），比基类默认底部留白更高。 */
    _pad() { return { l: 52, r: 16, t: 24, b: 44 }; }

    setData(baselines) {
      /* 档位：<15° / 15-30° / 30-45° / >45°，与大气对比图的配色语义一致。 */
      const defs = [
        { lo: -90, hi: 15, label: '<15°' },
        { lo: 15, hi: 30, label: '15-30°' },
        { lo: 30, hi: 45, label: '30-45°' },
        { lo: 45, hi: 90, label: '>45°' }
      ];
      const acc = defs.map((d) => ({ ...d, sum: 0, n: 0, valid: 0 }));
      /* 按「基线 + 卫星」去重：引擎对同一颗星会输出 L1/L2/L5 三行，
       * 且三路延迟完全相同（引擎硬编码 atmc[0]）。不去重会把一颗星
       * 算成 3 条观测，观测数虚高约 3 倍。 */
      const seen = new Set();
      for (const b of baselines || []) {
        const bl = `${b.baseSrcId || b.baseName}→${b.roverSrcId || b.roverName}`;
        for (const s of b.sats || []) {
          if (!s || !s.prn) continue;
          const id = `${bl}|${s.prn}`;
          if (seen.has(id)) continue;
          seen.add(id);
          const el = Number(s.el);
          if (!Number.isFinite(el)) continue;
          const v = Number(s.atmo);
          if (!Number.isFinite(v)) continue;
          const slot = acc.find((a) => el >= a.lo && el < a.hi);
          if (!slot) continue;
          slot.sum += Math.abs(v); slot.valid++;
          slot.n++;
        }
      }
      this.buckets = acc.map((a) => ({
        label: a.label,
        mean: a.valid ? a.sum / a.valid : null,
        n: a.n
      }));
      this.hover = -1;
      this.resize(); this.render();
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      const maxV = Math.max(0.05, ...this.buckets.map((b) => b.mean || 0));
      this._yGrid(p, plotW, plotH, {
        min: 0, max: maxV * 1.15, ticks: 4, fmt: (v) => v.toFixed(2) + ' m'
      });
      this._title(t('高度角分层质量'), t('平均延迟 (m)'));

      /* 口径说明：彩色柱只有一个量纲（延迟 m）。
       * 早先把观测数画成灰色外框，与柱叠加后像误差棒、量纲也不同，
       * 容易误读；改为把观测数直接写在横轴档位下面。 */
      ctx.font = `11px ${FONT}`;
      ctx.fillStyle = C_TEXT;
      ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      ctx.fillText(t('柱高=该档双差大气延迟的绝对值均值，越低越好；观测数写在档位下方'),
        p.l + 2, p.t + 4);

      const n = this.buckets.length;
      const slotW = plotW / n;
      const colors = ['#dc2626', '#f59e0b', '#2563eb', '#16a34a'];
      this.buckets.forEach((b, i) => {
        const cx = p.l + slotW * (i + 0.5);
        const w = Math.min(58, slotW * 0.6);
        if (b.mean != null) {
          const h = (b.mean / (maxV * 1.15)) * plotH;
          ctx.fillStyle = colors[i % colors.length];
          ctx.globalAlpha = 0.75;
          ctx.fillRect(cx - w / 2, p.t + plotH - h, w, h);
          ctx.globalAlpha = 1;
          ctx.fillStyle = C_LABEL;
          ctx.textAlign = 'center'; ctx.textBaseline = 'bottom';
          ctx.fillText(b.mean.toFixed(3), cx, p.t + plotH - h - 4);
        }
        ctx.fillStyle = C_LABEL;
        ctx.textAlign = 'center'; ctx.textBaseline = 'top';
        ctx.fillText(b.label, cx, p.t + plotH + 5);
        /* 观测数作为文字，明确标注单位。 */
        ctx.fillStyle = C_TEXT;
        ctx.fillText(`${b.n} ${t('条观测')}`, cx, p.t + plotH + 19);
      });
    }

    _onMove() {}
  }

  /* ------------------------------------------------------------------ *
   * 7) 三频可用性：按频点（L1/L2/L5）统计当前帧的观测数，
   *    并给出「单频 / 双频 / 三频」的卫星组合分布，看多频解算条件。
   * ------------------------------------------------------------------ */
  class FreqAvailabilityChart extends BaseChart {
    constructor(box) {
      super(box);
      this.freqCounts = [0, 0, 0];
      this.combo = [0, 0, 0];
      this.comboPrns = [[], [], []];
      this.freqPrns = [[], [], []];
      this.total = 0;
      this.blCount = 0;
    }

    setData(baselines) {
      /* 按卫星汇总：一颗星可能在多条基线上重复出现，
       * 这里统计的是「有多少颗不同的星」拥有某频点，而非观测行数。 */
      const byPrn = new Map();
      let blCount = 0;
      for (const b of baselines || []) {
        if ((b.sats || []).length) blCount++;
        for (const s of b.sats || []) {
          if (!s.prn || !Number.isFinite(s.freq)) continue;
          if (!byPrn.has(s.prn)) byPrn.set(s.prn, new Set());
          byPrn.get(s.prn).add(Number(s.freq));
        }
      }
      const fc = [0, 0, 0];
      const combo = [0, 0, 0];
      const comboPrns = [[], [], []];
      const freqPrns = [[], [], []];
      for (const [prn, set] of byPrn) {
        const k = Math.min(3, set.size);
        combo[k - 1]++;
        comboPrns[k - 1].push(prn);
        for (const f of set) if (f >= 0 && f <= 2) { fc[f]++; freqPrns[f].push(prn); }
      }
      this.freqCounts = fc;
      this.combo = combo;
      this.comboPrns = comboPrns.map((a) => a.sort());
      this.freqPrns = freqPrns.map((a) => a.sort());
      this.total = byPrn.size;
      this.blCount = blCount;
      this.resize(); this.render();
    }

    /** 把卫星列表折行显示，每行不超过 maxChars，最多 maxLines 行。
     * 抽屉高度有限，卫星多时截断并在末行标注剩余数量。 */
    _wrapPrns(prns, maxChars, maxLines) {
      if (!prns.length) return [];
      const limit = maxLines || 2;
      const lines = [];
      let cur = '';
      for (const p of prns) {
        const add = cur ? ' ' + p : p;
        if ((cur + add).length > maxChars && cur) { lines.push(cur); cur = p; }
        else cur += add;
      }
      if (cur) lines.push(cur);
      if (lines.length <= limit) return lines;
      const kept = lines.slice(0, limit);
      const shown = kept.join(' ').split(/\s+/).filter(Boolean).length;
      const left = prns.length - shown;
      kept[limit - 1] = kept[limit - 1].slice(0, Math.max(1, maxChars - 8)) +
        ` +${left}`;
      return kept;
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.total) { this._empty(t('暂无逐星数据')); return; }
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      this._title(t('三频可用性统计'), `${this.total} ${t('颗卫星')} · ${this.blCount} ${t('条基线')}`);

      const fColors = ['#2563eb', '#16a34a', '#f59e0b'];
      const fNames = ['L1', 'L2', 'L5'];
      let y = p.t + 6;

      /* 口径说明：让不知道这张图在讲什么的人也能读懂。 */
      ctx.font = `11px ${FONT}`;
      ctx.fillStyle = C_TEXT;
      ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      ctx.fillText(t('按卫星去重统计：一颗星在哪条基线上出现都只算一次'),
        p.l + 2, y);
      y += 20;

      /* 第一块：频点观测数（数量 + 占比 + 卫星列表）。 */
      ctx.font = `600 12px ${FONT}`;
      ctx.fillStyle = C_LABEL;
      ctx.fillText(t('各频点覆盖的卫星数'), p.l + 2, y);
      y += 18;
      for (let i = 0; i < 3; i++) {
        const v = this.freqCounts[i];
        const pct = this.total ? (v / this.total * 100).toFixed(0) : '0';
        ctx.font = `11px ${FONT}`;
        ctx.fillStyle = fColors[i];
        ctx.fillRect(p.l + 2, y + 2, 8, 8);
        ctx.fillStyle = C_LABEL;
        ctx.fillText(`${fNames[i]}  ${v} / ${this.total} ${t('颗')} (${pct}%)`, p.l + 16, y);
        const list = this._wrapPrns(this.freqPrns[i], Math.floor(plotW / 7), 2);
        if (list.length) {
          ctx.fillStyle = C_TEXT;
          ctx.font = `10px ${MONO}`;
          list.forEach((ln, k) => ctx.fillText(ln, p.l + 16, y + 14 + k * 12));
          y += 14 + list.length * 12;
        } else y += 14;
        y += 3;
      }
      y += 6;

      /* 第二块：频点组合（每类多少颗 + 具体卫星）。 */
      ctx.font = `600 12px ${FONT}`;
      ctx.fillStyle = C_LABEL;
      ctx.fillText(t('频点组合：每颗星可用的频点套数'), p.l + 2, y);
      y += 18;
      const names = [t('单频'), t('双频'), t('三频')];
      const desc = [t('仅 L1'), t('L1+L2 或 L1+L5'), t('L1+L2+L5 齐全')];
      /* 堆叠条：宽度按占比，颜色区分组合类别。 */
      const barY = y, barH = 14;
      let acc = p.l + 2;
      for (let i = 0; i < 3; i++) {
        const w = (this.combo[i] / this.total) * (plotW - 4);
        if (w > 0) {
          ctx.fillStyle = fColors[i];
          ctx.globalAlpha = 0.8;
          ctx.fillRect(acc, barY, w, barH);
          ctx.globalAlpha = 1;
          acc += w;
        }
      }
      y += barH + 8;
      for (let i = 0; i < 3; i++) {
        ctx.font = `11px ${FONT}`;
        ctx.fillStyle = fColors[i];
        ctx.fillRect(p.l + 2, y + 2, 8, 8);
        ctx.fillStyle = C_LABEL;
        const pct = this.total ? (this.combo[i] / this.total * 100).toFixed(0) : '0';
        ctx.fillText(`${names[i]} ${this.combo[i]} / ${this.total} ${t('颗')} (${pct}%)  ${desc[i]}`,
          p.l + 16, y);
        const list = this._wrapPrns(this.comboPrns[i], Math.floor(plotW / 7), 2);
        if (list.length) {
          ctx.fillStyle = C_TEXT;
          ctx.font = `10px ${MONO}`;
          list.forEach((ln, k) => ctx.fillText(ln, p.l + 16, y + 14 + k * 12));
          y += 14 + list.length * 12;
        } else y += 14;
        y += 2;
      }

      /* 底部解释：为什么关心三频。 */
      y += 4;
      ctx.font = `11px ${FONT}`;
      ctx.fillStyle = C_TEXT;
      ctx.fillText(t('三频齐全的卫星更多时，模糊度固定更快、更稳，可用于交叉验证大气延迟。'),
        p.l + 2, Math.min(y, p.t + plotH - 13));
    }

    _onMove() {}
  }

  /* ------------------------------------------------------------------ *
   * 8) 基线长度分布直方图：当前帧各基线 baselineKm 分箱计数。
   * ------------------------------------------------------------------ */
  class BaselineLengthHistogram extends BaseChart {
    constructor(box) {
      super(box);
      this.bins = [];
    }

    setData(baselines) {
      const edges = [0, 10, 20, 30, 50, 100, 200, Infinity];
      const labels = ['<10', '10-20', '20-30', '30-50', '50-100', '100-200', '>200'];
      const bins = labels.map((label, i) => ({ label, lo: edges[i], hi: edges[i + 1], n: 0 }));
      let valid = 0, sum = 0;
      for (const b of baselines || []) {
        const km = Number(b.baselineKm);
        if (!Number.isFinite(km)) continue;
        valid++; sum += km;
        const slot = bins.find((z) => km >= z.lo && km < z.hi);
        if (slot) slot.n++;
      }
      this.bins = bins;
      this.valid = valid;
      this.avg = valid ? sum / valid : 0;
      this.resize(); this.render();
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.valid) { this._empty(t('暂无基线数据')); return; }
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      ctx.font = `10px ${MONO}`;
      this._yGrid(p, plotW, plotH, {
        min: 0, max: Math.max(1, ...this.bins.map((b) => b.n)) * 1.15,
        ticks: 4, fmt: (v) => String(Math.round(v)) + ' ' + t('条')
      });
      this._title(t('基线长度分布'), `${t('平均')} ${this.avg.toFixed(1)} km · ${this.valid} ${t('条基线')}`);
      const n = this.bins.length, slotW = plotW / n;
      this.bins.forEach((b, i) => {
        const cx = p.l + slotW * (i + 0.5);
        const w = Math.min(34, slotW * 0.7);
        const maxV = Math.max(1, ...this.bins.map((z) => z.n)) * 1.15;
        const h = (b.n / maxV) * plotH;
        ctx.fillStyle = '#2563eb';
        ctx.globalAlpha = 0.75;
        ctx.fillRect(cx - w / 2, p.t + plotH - h, w, h);
        ctx.globalAlpha = 1;
        ctx.fillStyle = C_LABEL;
        ctx.textAlign = 'center'; ctx.textBaseline = 'bottom';
        ctx.fillText(String(b.n), cx, p.t + plotH - h - 3);
        ctx.fillStyle = C_TEXT;
        ctx.textBaseline = 'top';
        ctx.fillText(b.label, cx, p.t + plotH + 5);
      });
      ctx.fillStyle = C_TEXT;
      ctx.textAlign = 'right'; ctx.textBaseline = 'top';
      ctx.fillText('km', p.l + plotW, p.t + plotH + 20);
    }

    _onMove() {}
  }

  /* ------------------------------------------------------------------ *
   * 9) 电离层/对流层分离趋势：把某条基线所有逐星历史的 iond / trpd
   *    按历元求均值，画成两条折线，看出是电离层还是对流层在主导变化。
   *    satHistory 的 key 为 `BLID:a→r|PRN`，按前缀 `BLID:a→r|` 归组。
   * ------------------------------------------------------------------ */
  class IonTropTrendChart extends BaseChart {
    constructor(box) {
      super(box);
      this.allGroups = new Map();   // label -> [{ts, ion, trop, n}]
      this.filter = '';
      this.rows = [];
    }

    setFilter(name) {
      this.filter = name || '';
      this._applyFilter();
      this.render();
    }

    _applyFilter() {
      if (this.filter) {
        const a = this.allGroups.get(this.filter);
        this.rows = a ? a.slice() : [];
      } else {
        /* 未选基线时取第一条有数据的组，避免多基线曲线叠在一起。 */
        for (const arr of this.allGroups.values()) {
          if (arr.length) { this.rows = arr.slice(); break; }
        }
        if (!this.rows.length) this.rows = [];
      }
    }

    setData(satHistory, names) {
      const src = satHistory || {};
      const nm = names || {};
      /* key: BLID:a→r|PRN 或 BL:a→b|PRN。前缀取到最后一个 | 之前。 */
      const groups = new Map();
      for (const [key, arr] of Object.entries(src)) {
        if (!Array.isArray(arr) || !arr.length) continue;
        const cut = key.lastIndexOf('|');
        if (cut < 0) continue;
        const prefix = key.slice(0, cut);
        if (!groups.has(prefix)) groups.set(prefix, new Map());
        const buckets = groups.get(prefix);
        for (const pt of arr) {
          if (!pt || !Number.isFinite(pt.ts)) continue;
          if (!buckets.has(pt.ts)) buckets.set(pt.ts, { ion: [], trop: [] });
          const b = buckets.get(pt.ts);
          if (Number.isFinite(pt.iond)) b.ion.push(pt.iond);
          if (Number.isFinite(pt.trpd)) b.trop.push(pt.trpd);
        }
      }
      const out = new Map();
      for (const [prefix, buckets] of groups) {
        const rows = [];
        for (const [ts, b] of buckets) {
          const avg = (a) => a.length ? a.reduce((x, y) => x + y, 0) / a.length : null;
          rows.push({ ts, ion: avg(b.ion), trop: avg(b.trop) });
        }
        rows.sort((x, y) => x.ts - y.ts);
        /* BLID 数字对翻成站名对，与筛选下拉一致；翻不到则退回数字对。 */
        const idPair = prefix.replace(/^BLID:/, '').replace(/^BL:/, '');
        const name = nm[idPair] || idPair;
        out.set(name, rows);
      }
      this.allGroups = out;
      const labels = [...out.keys()];
      if (this.filter && labels.indexOf(this.filter) < 0) this.filter = '';
      this._applyFilter();
      this.resize(); this.render();
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.rows.length) { this._empty(t('暂无逐星延迟数据')); return; }
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      const t0 = this.rows[0].ts, t1 = this.rows[this.rows.length - 1].ts;
      const span = t1 - t0 || 1;
      let lo = 0, hi = 0.05;
      for (const r of this.rows) {
        if (r.ion != null) { lo = Math.min(lo, r.ion); hi = Math.max(hi, r.ion); }
        if (r.trop != null) { lo = Math.min(lo, r.trop); hi = Math.max(hi, r.trop); }
      }
      const pad = (hi - lo) * 0.1 || 0.01;
      lo -= pad; hi += pad;
      this._yGrid(p, plotW, plotH, { min: lo, max: hi, ticks: 4,
        fmt: (v) => v.toFixed(2) + ' m' });
      this._tAxis(p, plotW, plotH, this.rows);
      this._title(t('电离层/对流层分离趋势'), this.filter || t('全部基线'));
      const xAt = (r) => p.l + ((r.ts - t0) / span) * plotW;
      const yAt = (v) => p.t + plotH - ((v - lo) / (hi - lo || 1)) * plotH;
      const draw = (field, color) => {
        ctx.strokeStyle = color; ctx.lineWidth = 1.6;
        ctx.beginPath(); let started = false;
        for (const r of this.rows) {
          if (r[field] == null) continue;
          const x = xAt(r), y = yAt(r[field]);
          started ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
          started = true;
        }
        ctx.stroke();
      };
      draw('ion', '#8b5cf6');
      draw('trop', '#0891b2');
      ctx.font = `10px ${FONT}`;
      ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
      ctx.fillStyle = '#8b5cf6'; ctx.fillRect(p.l + 8, p.t + 8, 10, 3);
      ctx.fillStyle = C_LABEL; ctx.fillText(t('电离层'), p.l + 22, p.t + 10);
      ctx.fillStyle = '#0891b2'; ctx.fillRect(p.l + 78, p.t + 8, 10, 3);
      ctx.fillStyle = C_LABEL; ctx.fillText(t('对流层'), p.l + 92, p.t + 10);
    }

    _onMove() {}
  }

  /* ------------------------------------------------------------------ *
   * 10) 按基线固定率：每条基线逐历元 0/100 序列，画多条阶梯折线。
   *     数据来自采集层 blFixRateHistory + poserrNames（站名对）。
   * ------------------------------------------------------------------ */
  class BaselineFixRateChart extends BaseChart {
    constructor(box) {
      super(box);
      this.allSeries = [];
      this.series = [];
      this.filter = '';
    }

    setFilter(name) {
      this.filter = name || '';
      this._applyFilter();
      this.render();
    }

    _applyFilter() {
      this.series = this.filter
        ? this.allSeries.filter((s) => s.label === this.filter)
        : this.allSeries.slice();
    }

    setData(history, names) {
      const src = history || {};
      const nm = names || {};
      this.allSeries = Object.keys(src)
        .filter((k) => Array.isArray(src[k]) && src[k].length)
        .map((k) => ({ key: k, label: nm[k] || k, rows: src[k] }));
      if (this.filter && !this.allSeries.some((s) => s.label === this.filter)) this.filter = '';
      this._applyFilter();
      this.resize(); this.render();
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.series.length) { this._empty(t('暂无固定率数据')); return; }
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      const t0 = Math.min(...this.series.map((s) => s.rows[0].ts));
      const t1 = Math.max(...this.series.map((s) => s.rows[s.rows.length - 1].ts));
      const span = t1 - t0 || 1;
      this._yGrid(p, plotW, plotH, { min: 0, max: 100, ticks: 4, fmt: (v) => v.toFixed(0) + '%' });
      this._tAxis(p, plotW, plotH, this.series[0].rows);
      this._title(t('按基线固定率'), `${this.series.length} ${t('条基线')}`);
      const palette = ['#16a34a', '#2563eb', '#f59e0b', '#8b5cf6', '#0891b2', '#db2777', '#65a30d'];
      /* 阶梯线：固定率只有 0/100，直角跳变比斜线更忠实。 */
      this.series.forEach((s, si) => {
        ctx.strokeStyle = palette[si % palette.length];
        ctx.lineWidth = 1.2;
        ctx.globalAlpha = 0.85;
        ctx.beginPath();
        let prevY = null;
        for (const r of s.rows) {
          const x = p.l + ((r.ts - t0) / span) * plotW;
          const y = p.t + plotH - (r.rate / 100) * plotH;
          if (prevY == null) ctx.moveTo(x, y);
          else { ctx.lineTo(x, prevY); ctx.lineTo(x, y); }
          prevY = y;
        }
        ctx.stroke();
        ctx.globalAlpha = 1;
      });
      /* 图例：取前 7 条，超出提示数量。 */
      ctx.font = `10px ${FONT}`;
      ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
      this.series.slice(0, 7).forEach((s, i) => {
        const ly = p.t + 8 + i * 13;
        ctx.fillStyle = palette[i % palette.length];
        ctx.fillRect(this.w - p.r - 92, ly - 1, 8, 3);
        ctx.fillStyle = C_LABEL;
        ctx.fillText(s.label, this.w - p.r - 4, ly);
      });
      if (this.series.length > 7) {
        ctx.fillStyle = C_TEXT;
        ctx.fillText(`+${this.series.length - 7}`, this.w - p.r - 4, p.t + 8 + 7 * 13);
      }
    }

    _onMove() {}
  }

  /* ------------------------------------------------------------------ *
   * 11) 龄期 P50/P95 趋势：逐历元跨所有基线求 ageS 分位数，画两条线。
   *     P95 抓偶发卡顿，P50 看整体新鲜度。输入为 ageHistory（key→[{ts,age}]）。
   * ------------------------------------------------------------------ */
  class AgeQuantileChart extends BaseChart {
    constructor(box) {
      super(box);
      this.rows = [];
    }

    setData(ageHistory) {
      const src = Object.values(ageHistory || {});
      const buckets = new Map();
      for (const arr of src) {
        if (!Array.isArray(arr)) continue;
        for (const pt of arr) {
          if (!pt || !Number.isFinite(pt.ts) || !Number.isFinite(pt.age)) continue;
          if (!buckets.has(pt.ts)) buckets.set(pt.ts, []);
          buckets.get(pt.ts).push(pt.age);
        }
      }
      const q = (sorted, p) => {
        if (!sorted.length) return null;
        const i = (sorted.length - 1) * p;
        const lo = Math.floor(i), hi = Math.ceil(i);
        return sorted[lo] + (sorted[hi] - sorted[lo]) * (i - lo);
      };
      const rows = [];
      for (const [ts, vals] of buckets) {
        vals.sort((a, b) => a - b);
        rows.push({ ts, p50: q(vals, 0.5), p95: q(vals, 0.95), n: vals.length });
      }
      rows.sort((a, b) => a.ts - b.ts);
      this.rows = rows;
      this.resize(); this.render();
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.rows.length) { this._empty(t('暂无龄期数据')); return; }
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      const t0 = this.rows[0].ts, t1 = this.rows[this.rows.length - 1].ts;
      const span = t1 - t0 || 1;
      const hi = Math.max(1, ...this.rows.map((r) => r.p95 || 0)) * 1.15;
      this._yGrid(p, plotW, plotH, { min: 0, max: hi, ticks: 4, fmt: (v) => v.toFixed(1) + 's' });
      this._tAxis(p, plotW, plotH, this.rows);
      this._title(t('龄期分位数趋势'), `P50 / P95 · ${this.rows[this.rows.length - 1].n} ${t('条基线')}`);
      const xAt = (r) => p.l + ((r.ts - t0) / span) * plotW;
      const yAt = (v) => p.t + plotH - (v / hi) * plotH;
      const draw = (field, color, dash) => {
        ctx.strokeStyle = color; ctx.lineWidth = 1.6;
        ctx.setLineDash(dash || []);
        ctx.beginPath(); let started = false;
        for (const r of this.rows) {
          if (r[field] == null) continue;
          const x = xAt(r), y = yAt(r[field]);
          started ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
          started = true;
        }
        ctx.stroke();
        ctx.setLineDash([]);
      };
      draw('p95', '#f59e0b', [4, 3]);
      draw('p50', '#16a34a');
      ctx.font = `10px ${FONT}`;
      ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
      ctx.fillStyle = '#16a34a'; ctx.fillRect(p.l + 8, p.t + 8, 10, 3);
      ctx.fillStyle = C_LABEL; ctx.fillText('P50', p.l + 22, p.t + 10);
      ctx.fillStyle = '#f59e0b'; ctx.fillRect(p.l + 72, p.t + 8, 10, 3);
      ctx.fillStyle = C_LABEL; ctx.fillText('P95', p.l + 86, p.t + 10);
      ctx.fillStyle = C_TEXT;
      ctx.fillText(t('5% 的历元比 P95 更慢'), p.l + 130, p.t + 10);
    }

    _onMove() {}
  }

  global.MCORS.DdQualityChart = DdQualityChart;
  global.MCORS.AtmosCompareChart = AtmosCompareChart;
  global.MCORS.StationStabilityChart = StationStabilityChart;
  global.MCORS.FixRateChart = FixRateChart;
  global.MCORS.AmbConsistencyChart = AmbConsistencyChart;
  /* ------------------------------------------------------------------ *
   * 12) DOP 质量分级：把 PDOP 时序按阈值分四档统计占比，
   *     并给出 HDOP/VDOP 的均值与最差值。数据来自 history 的 RTK 组。
   *     阈值：<2 优秀 / 2-4 良好 / 4-6 一般 / >=6 差（PDOP 常用口径）。
   * ------------------------------------------------------------------ */
  class DopQualityChart extends BaseChart {
    constructor(box) {
      super(box);
      this.rows = [];
      this.buckets = [0, 0, 0, 0];
      this.stats = null;
      this.label = '';
    }

    setData(rows, label) {
      this.label = label || '';
      /* GSA 在 mode=1（无解算）时会输出 PDOP=0 作为占位值。
       * 0 在几何上不可能（卫星几何无法完美），若算进「优秀」会严重
       * 高估定位质量，故这里剔除 pdop<=0 的无效历元。
       * 同理 HDOP/VDOP 的 0 也视为无效，不计入均值与最差。 */
      const valid = (v) => Number.isFinite(v) && v > 0;
      this.rows = (Array.isArray(rows) ? rows : []).filter(
        (r) => r && valid(r.pdop));
      const b = [0, 0, 0, 0];
      let hd = 0, hn = 0, vd = 0, vn = 0, pmax = 0, hmax = 0, vmax = 0;
      for (const r of this.rows) {
        const p = r.pdop;
        if (p < 2) b[0]++; else if (p < 4) b[1]++; else if (p < 6) b[2]++; else b[3]++;
        pmax = Math.max(pmax, p);
        if (valid(r.hdop)) { hd += r.hdop; hn++; hmax = Math.max(hmax, r.hdop); }
        if (valid(r.vdop)) { vd += r.vdop; vn++; vmax = Math.max(vmax, r.vdop); }
      }
      this.buckets = b;
      this.stats = {
        n: this.rows.length,
        hdopAvg: hn ? hd / hn : null, hdopMax: hn ? hmax : null,
        vdopAvg: vn ? vd / vn : null, vdopMax: vn ? vmax : null,
        pdopMax: pmax
      };
      this.resize(); this.render();
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.stats || !this.stats.n) { this._empty(t('暂无 DOP 数据')); return; }
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      this._title(t('DOP 质量分级'), this.label || `${this.stats.n} ${t('条历元')}`);
      ctx.font = `11px ${FONT}`;
      ctx.fillStyle = C_TEXT;
      ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      ctx.fillText(t('PDOP 为无量纲比值，越小几何越好；占比单位 %，已剔除 0 值无效历元'), p.l + 2, p.t + 4);
      const s = this.stats;
      const f2 = (v) => v == null ? '—' : v.toFixed(2);
      ctx.fillText(
        `HDOP ${t('均值')} ${f2(s.hdopAvg)} · ${t('最差')} ${f2(s.hdopMax)}    ` +
        `VDOP ${t('均值')} ${f2(s.vdopAvg)} · ${t('最差')} ${f2(s.vdopMax)}`,
        p.l + 2, p.t + 22);

      /* 四档堆叠条：宽度按占比，颜色从好到差。 */
      const names = [t('优秀'), t('良好'), t('一般'), t('差')];
      const ranges = ['<2', '2-4', '4-6', '≥6'];
      const colors = ['#16a34a', '#2563eb', '#f59e0b', '#dc2626'];
      const barY = p.t + 52, barH = 26;
      let acc = p.l + 2;
      for (let i = 0; i < 4; i++) {
        const w = (this.buckets[i] / s.n) * (plotW - 4);
        if (w > 0) {
          ctx.fillStyle = colors[i];
          ctx.globalAlpha = 0.82;
          ctx.fillRect(acc, barY, w, barH);
          ctx.globalAlpha = 1;
          acc += w;
        }
      }
      /* 每档标注：数量、占比、区间。 */
      let y = barY + barH + 14;
      for (let i = 0; i < 4; i++) {
        const pct = (this.buckets[i] / s.n * 100).toFixed(1);
        ctx.font = `11px ${FONT}`;
        ctx.fillStyle = colors[i];
        ctx.fillRect(p.l + 2, y + 2, 8, 8);
        ctx.fillStyle = C_LABEL;
        ctx.fillText(`${names[i]} (PDOP ${ranges[i]}: ${this.buckets[i]} / ${pct}%)`,
          p.l + 16, y);
        y += 20;
      }
    }

    _onMove() {}
  }

  /* ------------------------------------------------------------------ *
   * 13) 三角网健康度：显示节点/边/三角形规模、解析告警与孤立站。
   *     数据来自采集层 trinet（引擎 $NET 权威拓扑）。
   * ------------------------------------------------------------------ */
  class TrinetHealthChart extends BaseChart {
    constructor(box) {
      super(box);
      this.info = null;
    }

    setData(trinet) {
      const t0 = trinet || {};
      const nodes = t0.nodes || [];
      const edges = t0.edges || [];
      const tris = t0.triangles || [];
      const warnings = t0.warnings || [];
      /* 孤立站：没有任何边连到它的节点。节点键 srcId，边端点为 a/b（srcId）。 */
      const deg = new Map(nodes.map((n) => [n.srcId, 0]));
      for (const e of edges) {
        if (deg.has(e.a)) deg.set(e.a, deg.get(e.a) + 1);
        if (deg.has(e.b)) deg.set(e.b, deg.get(e.b) + 1);
      }
      const isolated = nodes.filter((n) => deg.get(n.srcId) === 0)
        .map((n) => n.name || String(n.srcId));
      this.info = {
        source: t0.source || '—',
        nodes: nodes.length, edges: edges.length, triangles: tris.length,
        warnings: warnings.slice(), isolated,
        fetchedAt: t0.fetchedAt || null
      };
      this.resize(); this.render();
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      ctx.clearRect(0, 0, this.w, this.h);
      if (!this.info) { this._empty(t('暂无三角网数据')); return; }
      const p = this._pad(), plotW = this.w - p.l - p.r, plotH = this.h - p.t - p.b;
      const i = this.info;
      this._title(t('三角网健康度'), `${t('来源')} ${i.source}`);
      ctx.font = `11px ${FONT}`;
      ctx.fillStyle = C_TEXT;
      ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      ctx.fillText(t('引擎权威拓扑，前端不自行重算'), p.l + 2, p.t + 4);

      /* 规模三项：节点/边/三角形。 */
      const metrics = [
        [t('节点'), i.nodes, '#2563eb'],
        [t('边'), i.edges, '#16a34a'],
        [t('三角形'), i.triangles, '#8b5cf6']
      ];
      const boxW = Math.min(120, (plotW - 20) / 3), gap = 10;
      metrics.forEach((m, k) => {
        const x = p.l + 2 + k * (boxW + gap);
        ctx.fillStyle = 'var(--card)';
        ctx.fillRect(x, p.t + 26, boxW, 54);
        ctx.strokeStyle = 'var(--border)';
        ctx.lineWidth = 1;
        ctx.strokeRect(x, p.t + 26, boxW, 54);
        ctx.fillStyle = m[2];
        ctx.font = `20px ${MONO}`;
        ctx.textAlign = 'center'; ctx.textBaseline = 'top';
        ctx.fillText(String(m[1]), x + boxW / 2, p.t + 34);
        ctx.fillStyle = C_TEXT;
        ctx.font = `11px ${FONT}`;
        ctx.fillText(m[0], x + boxW / 2, p.t + 60);
      });

      let y = p.t + 94;
      ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      ctx.font = `600 12px ${FONT}`;
      ctx.fillStyle = C_LABEL;
      ctx.fillText(t('解析告警'), p.l + 2, y);
      y += 18;
      ctx.font = `11px ${FONT}`;
      if (!i.warnings.length) {
        ctx.fillStyle = '#16a34a';
        ctx.fillText(t('无告警，拓扑完整'), p.l + 16, y);
        y += 18;
      } else {
        const maxLines = Math.max(1, Math.floor((p.t + plotH - y - 60) / 14));
        i.warnings.slice(0, maxLines).forEach((w) => {
          ctx.fillStyle = '#dc2626';
          ctx.fillText('· ' + String(w), p.l + 16, y);
          y += 14;
        });
        if (i.warnings.length > maxLines) {
          ctx.fillStyle = C_TEXT;
          ctx.fillText(`+${i.warnings.length - maxLines} ${t('条告警')}`, p.l + 16, y);
          y += 14;
        }
      }

      ctx.font = `600 12px ${FONT}`;
      ctx.fillStyle = C_LABEL;
      ctx.fillText(t('孤立站'), p.l + 2, y + 4);
      y += 22;
      ctx.font = `11px ${FONT}`;
      if (!i.isolated.length) {
        ctx.fillStyle = '#16a34a';
        ctx.fillText(t('无，所有站都有基线相连'), p.l + 16, y);
      } else {
        ctx.fillStyle = '#f59e0b';
        ctx.fillText(i.isolated.join('、'), p.l + 16, y);
      }
    }

    _onMove() {}
  }

  global.MCORS.ElevationQualityChart = ElevationQualityChart;
  global.MCORS.FreqAvailabilityChart = FreqAvailabilityChart;
  global.MCORS.BaselineLengthHistogram = BaselineLengthHistogram;
  global.MCORS.IonTropTrendChart = IonTropTrendChart;
  global.MCORS.BaselineFixRateChart = BaselineFixRateChart;
  global.MCORS.AgeQuantileChart = AgeQuantileChart;
  global.MCORS.DopQualityChart = DopQualityChart;
  global.MCORS.TrinetHealthChart = TrinetHealthChart;
})(window);
