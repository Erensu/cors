/**
 * 数据时效热力图（原生 Canvas，零依赖）
 *
 * 行 = 基线，列 = 最近历元，颜色 = 该历元的 ageS。
 * 绿色表示数据新鲜，橙/红表示龄期变长，灰色表示该历元没有有效 age。
 * 用来快速发现“某条基线/某个站虽然在线，但数据已经停滞”。
 */
(function (global) {
  'use strict';

  const U = global.MCORS.util;
  const t = U.t;

  const COLORS = [
    { max: 1.5, color: '#16a34a' },
    { max: 3, color: '#84cc16' },
    { max: 5, color: '#f59e0b' },
    { max: 15, color: '#f97316' },
    { max: Infinity, color: '#dc2626' }
  ];

  function colorOf(age) {
    if (!Number.isFinite(age)) return '#e5e7eb';
    for (const c of COLORS) if (age <= c.max) return c.color;
    return COLORS[COLORS.length - 1].color;
  }

  class FreshnessHeatmap {
    constructor(box) {
      this.box = (typeof box === 'string') ? document.getElementById(box) : box;
      if (!this.box) return;
      this.canvas = U.mountCanvas(this.box);
      if (!this.canvas) return;
      this.ctx = this.canvas.getContext('2d');
      this.rows = [];
      this.hover = null;
      this._onResize = () => { this.resize(); this.render(); };
      global.addEventListener('resize', this._onResize);
      this.canvas.addEventListener('mousemove', (e) => this._onMove(e));
      this.canvas.addEventListener('mouseleave', () => { this.hover = null; this.render(); });
      this.resize();
    }

    destroy() {
      if (this._onResize) global.removeEventListener('resize', this._onResize);
      this._onResize = null;
    }

    resize() {
      if (!this.canvas) return;
      const dpr = global.devicePixelRatio || 1;
      const w = Math.max(260, this.box.clientWidth || 600);
      const boxH = Math.max(120, this.box.clientHeight || 200);
      const rows = Math.max(1, this.rows.length);
      /* 固定行高 + 纵向滚动：12 条基线时刚好铺满，40 条基线时
       * 行高仍保持 18px，由容器滚动，不会把单元格压成一条线。 */
      const rowH = rows <= 8 ? Math.max(16, (boxH - 38) / rows) : 18;
      const contentH = rows <= 8 ? Math.max(boxH, rows * rowH + 38) : rows * 18 + 38;
      this.rowH = rowH;
      this.canvas.style.height = contentH + 'px';
      this.canvas.width = Math.round(w * dpr);
      this.canvas.height = Math.round(contentH * dpr);
      if (this.ctx && this.ctx.setTransform) this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      this.w = w;
      this.h = contentH;
    }

    setData(ageHistory, baselines) {
      const hist = ageHistory || {};
      const rows = [];
      for (const b of (baselines || [])) {
        const key = `${b.baseSrcId}→${b.roverSrcId}`;
        const arr = hist[key];
        if (!Array.isArray(arr) || !arr.length) continue;
        rows.push({
          label: `${b.baseName || b.baseSrcId}→${b.roverName || b.roverSrcId}`,
          arr
        });
      }
      this.rows = rows;
      this.hover = null;
      this.resize();
      this.render();
    }

    _layout() {
      const labelW = Math.min(104, Math.max(62, Math.round(this.w * 0.24)));
      const padT = 20, padB = 18, padR = 8;
      const plotW = this.w - labelW - padR;
      const plotH = this.rowH ? this.rowH * this.rows.length : this.h - padT - padB;
      return { labelW, padT, padB, padR, plotW, plotH };
    }

    _cols() {
      let n = 0;
      for (const r of this.rows) n = Math.max(n, Math.min(60, r.arr.length));
      return Math.max(1, n);
    }

    render() {
      const ctx = this.ctx;
      if (!ctx) return;
      const w = this.w || 600, h = this.h || 200;
      ctx.clearRect(0, 0, w, h);

      if (!this.rows.length) {
        ctx.fillStyle = '#8b97a6';
        ctx.font = '12px -apple-system, "Segoe UI", sans-serif';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText(t('暂无时效数据'), w / 2, h / 2);
        return;
      }

      const { labelW, padT, plotH, plotW } = this._layout();
      const cols = this._cols();
      const rows = this.rows.length;
      const cellW = plotW / cols;
      const cellH = this.rowH || (plotH / rows);

      // 标题与图例
      ctx.textAlign = 'left';
      ctx.textBaseline = 'alphabetic';
      ctx.font = '600 11px -apple-system, "Segoe UI", sans-serif';
      ctx.fillStyle = '#5a6675';
      ctx.fillText(`${t('基线 × 最近历元')} · ${t('颜色=龄期')} · ${rows} ${t('条基线')}`, 6, 13);
      if (this.w >= 360) {
        ctx.font = '9px -apple-system, "Segoe UI", sans-serif';
        const legend = [[t('≤1s'), '#16a34a'], [t('≤5s'), '#f59e0b'], [t('>15s'), '#dc2626']];
        let lx = w - 8;
        for (let i = legend.length - 1; i >= 0; i--) {
          const [label, color] = legend[i];
          const tw = ctx.measureText(label).width;
          lx -= tw;
          ctx.fillStyle = '#8b97a6';
          ctx.fillText(label, lx, 13);
          lx -= 10;
          ctx.fillStyle = color;
          ctx.fillRect(lx, 6, 7, 7);
          lx -= 7;
        }
      }

      this.rows.forEach((r, ri) => {
        const y = padT + ri * cellH;
        // 行标签
        ctx.fillStyle = '#5a6675';
        ctx.font = '10px -apple-system, "Segoe UI", sans-serif';
        ctx.textAlign = 'right';
        ctx.textBaseline = 'middle';
        let label = r.label;
        const maxW = labelW - 8;
        while (label.length > 4 && ctx.measureText(label).width > maxW) {
          label = label.slice(0, -2) + '…';
        }
        ctx.fillText(label, labelW - 4, y + cellH / 2);

        const arr = r.arr.slice(-cols);
        const offset = cols - arr.length;
        for (let ci = 0; ci < arr.length; ci++) {
          const p = arr[ci];
          const x = labelW + (offset + ci) * cellW;
          ctx.fillStyle = colorOf(p && p.age);
          ctx.fillRect(x + 0.5, y + 0.5, Math.max(1, cellW - 1), Math.max(1, cellH - 1));
        }
        // 缺失的左侧列画空槽，保证时间轴对齐
        for (let ci = 0; ci < offset; ci++) {
          ctx.fillStyle = '#f1f5f9';
          ctx.fillRect(labelW + ci * cellW + 0.5, y + 0.5, Math.max(1, cellW - 1), Math.max(1, cellH - 1));
        }
      });

      // 时间标签（取第一行数组的首尾）
      const sample = this.rows[0].arr;
      const last = sample[sample.length - 1];
      const first = sample[Math.max(0, sample.length - cols)];
      ctx.fillStyle = '#8b97a6';
      ctx.font = '9px ui-monospace, Consolas, monospace';
      ctx.textBaseline = 'top';
      ctx.textAlign = 'left';
      ctx.fillText(U.clock(first && first.ts), labelW, h - 13);
      ctx.textAlign = 'right';
      ctx.fillText(U.clock(last && last.ts), w - 6, h - 13);

      if (this.hover) this._tooltip(ctx, this.hover, labelW, padT, cellW, cellH, cols);
    }

    _tooltip(ctx, hv, labelW, padT, cellW, cellH, cols) {
      const r = this.rows[hv.ri];
      const arr = r.arr.slice(-cols);
      const p = arr[hv.ci];
      const lines = [
        r.label,
        U.clock(p && p.ts),
        `${t('龄期')} ${p && Number.isFinite(p.age) ? p.age.toFixed(1) + ' s' : t('无数据')}`
      ];
      ctx.font = '10px -apple-system, "Segoe UI", sans-serif';
      const tw = Math.max(...lines.map((s) => ctx.measureText(s).width)) + 14;
      const th = lines.length * 13 + 8;
      let tx = labelW + hv.ci * cellW + cellW + 8;
      let ty = padT + hv.ri * cellH - th / 2;
      if (tx + tw > this.w - 4) tx = labelW + hv.ci * cellW - tw - 8;
      if (ty < 2) ty = 2;
      if (ty + th > this.h - 2) ty = this.h - th - 2;
      ctx.fillStyle = 'rgba(28,37,48,.92)';
      ctx.beginPath();
      ctx.roundRect ? ctx.roundRect(tx, ty, tw, th, 5) : ctx.rect(tx, ty, tw, th);
      ctx.fill();
      ctx.fillStyle = '#fff';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'top';
      lines.forEach((line, i) => ctx.fillText(line, tx + 7, ty + 6 + i * 13));
    }

    _onMove(e) {
      if (!this.rows.length) return;
      const rect = this.canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      const { labelW, padT, plotH, plotW } = this._layout();
      const cols = this._cols();
      const cellW = plotW / cols;
      const cellH = this.rowH || (plotH / this.rows.length);
      if (mx < labelW || my < padT || my > padT + plotH) {
        if (this.hover) { this.hover = null; this.render(); }
        return;
      }
      const ci = Math.floor((mx - labelW) / cellW);
      const ri = Math.floor((my - padT) / cellH);
      if (ci < 0 || ci >= cols || ri < 0 || ri >= this.rows.length) return;
      if (!this.hover || this.hover.ci !== ci || this.hover.ri !== ri) {
        this.hover = { ci, ri };
        this.render();
      }
    }
  }

  global.MCORS.FreshnessHeatmap = FreshnessHeatmap;
})(window);
