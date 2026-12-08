/**
 * 基线质量散点图（原生 Canvas，零依赖）
 *
 * X = 基线长度 (km)，Y = 定位误差合成模 (m，对数轴)。
 * 颜色沿用解状态配色，与基线表/网图保持同一套视觉语言。
 * 右上象限是“长基线 + 大误差”，是排障优先关注区。
 */
(function (global) {
  'use strict';

  const U = global.MCORS.util;
  const t = U.t;

  class QualityScatter {
    constructor(box) {
      this.box = (typeof box === 'string') ? document.getElementById(box) : box;
      if (!this.box) return;
      this.canvas = U.mountCanvas(this.box);
      if (!this.canvas) return;
      this.ctx = this.canvas.getContext('2d');
      this.rows = [];
      this.hover = -1;
      this._onResize = () => { this.resize(); this.render(); };
      global.addEventListener('resize', this._onResize);
      this.canvas.addEventListener('mousemove', (e) => this._onMove(e));
      this.canvas.addEventListener('mouseleave', () => { this.hover = -1; this.render(); });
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

    setData(rows) {
      this.rows = (Array.isArray(rows) ? rows : []).filter((b) =>
        b && Number.isFinite(b.baselineKm) && b.baselineKm >= 0 &&
        Number.isFinite(b.poserrNorm) && b.poserrNorm > 0);
      this.hover = -1;
      this.resize();
      this.render();
    }

    _layout() {
      /* padL 从 44 加到 62：y 轴刻度带单位（如 "0.123 m"），原留白会裁掉单位 */
      const padL = 62, padR = 12, padT = 24, padB = 26;
      return { padL, padR, padT, padB, plotW: this.w - padL - padR, plotH: this.h - padT - padB };
    }

    _ranges() {
      let xMax = 10;
      let yMin = Infinity, yMax = 0;
      for (const b of this.rows) {
        xMax = Math.max(xMax, b.baselineKm);
        yMin = Math.min(yMin, b.poserrNorm);
        yMax = Math.max(yMax, b.poserrNorm);
      }
      xMax = Math.max(1, xMax * 1.12);
      let lo = Math.pow(10, Math.floor(Math.log10(yMin || 0.001)));
      let hi = Math.pow(10, Math.ceil(Math.log10(yMax || 0.1)));
      if (!(hi > lo)) { hi = lo * 10; }
      return { xMax, lo, hi };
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
        ctx.fillText(t('暂无基线质量数据'), w / 2, h / 2);
        return;
      }

      const { padL, padT, plotW, plotH } = this._layout();
      const { xMax, lo, hi } = this._ranges();
      const xAt = (km) => padL + (km / xMax) * plotW;
      const yAt = (v) => padT + plotH - ((Math.log10(v) - Math.log10(lo)) /
        (Math.log10(hi) - Math.log10(lo))) * plotH;

      // 网格与刻度
      ctx.strokeStyle = 'rgba(140,150,165,0.18)';
      ctx.lineWidth = 1;
      ctx.font = '10px ui-monospace, Consolas, monospace';
      ctx.fillStyle = '#8b97a6';
      ctx.textAlign = 'right';
      ctx.textBaseline = 'middle';
      const yTicks = 4;
      for (let i = 0; i <= yTicks; i++) {
        const v = Math.pow(10, Math.log10(lo) + ((Math.log10(hi) - Math.log10(lo)) * i) / yTicks);
        const y = yAt(v);
        ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(padL + plotW, y); ctx.stroke();
        const dec = v >= 1 ? 1 : v >= 0.1 ? 2 : 3;
        ctx.fillText(v.toFixed(dec) + ' m', padL - 6, y);
      }
      ctx.textAlign = 'center';
      ctx.textBaseline = 'top';
      for (let i = 0; i <= 4; i++) {
        const km = (xMax * i) / 4;
        const x = xAt(km);
        ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, padT + plotH); ctx.stroke();
        ctx.fillText(km.toFixed(0) + ' km', x, padT + plotH + 5);
      }
      // 轴框
      ctx.strokeStyle = 'rgba(140,150,165,0.35)';
      ctx.beginPath();
      ctx.moveTo(padL, padT); ctx.lineTo(padL, padT + plotH);
      ctx.lineTo(padL + plotW, padT + plotH);
      ctx.stroke();

      // 标题与数量
      ctx.textAlign = 'left';
      ctx.textBaseline = 'alphabetic';
      ctx.font = '600 11px -apple-system, "Segoe UI", sans-serif';
      ctx.fillStyle = '#5a6675';
      ctx.fillText(t('长度 × 定位误差'), padL, 14);
      ctx.textAlign = 'right';
      ctx.font = '10px ui-monospace, Consolas, monospace';
      ctx.fillStyle = '#8b97a6';
      ctx.fillText(`${this.rows.length} ${t('条基线')}`, w - 12, 14);

      // 散点
      this.rows.forEach((b, i) => {
        const x = xAt(b.baselineKm);
        const y = yAt(b.poserrNorm);
        const isHover = i === this.hover;
        ctx.beginPath();
        ctx.arc(x, y, isHover ? 5.5 : 3.8, 0, Math.PI * 2);
        ctx.fillStyle = U.colorOf(b.stat);
        ctx.globalAlpha = isHover ? 1 : 0.82;
        ctx.fill();
        ctx.globalAlpha = 1;
        if (isHover) {
          ctx.strokeStyle = '#fff';
          ctx.lineWidth = 1.5;
          ctx.stroke();
        }
      });

      // 悬停提示
      if (this.hover >= 0) {
        const b = this.rows[this.hover];
        const x = xAt(b.baselineKm), y = yAt(b.poserrNorm);
        const name = `${b.baseName || b.baseSrcId}→${b.roverName || b.roverSrcId}`;
        const lines = [
          name,
          `${b.baselineKm.toFixed(1)} km · ${b.poserrNorm.toFixed(3)} m`,
          U.labelOf(b.stat)
        ];
        ctx.font = '10px -apple-system, "Segoe UI", sans-serif';
        const tw = Math.max(...lines.map((s) => ctx.measureText(s).width)) + 14;
        const th = lines.length * 13 + 8;
        let tx = x + 10, ty = y - th - 6;
        if (tx + tw > w - 6) tx = x - tw - 10;
        if (ty < padT) ty = y + 10;
        ctx.fillStyle = 'rgba(28,37,48,.92)';
        ctx.beginPath();
        ctx.roundRect ? ctx.roundRect(tx, ty, tw, th, 5) : ctx.rect(tx, ty, tw, th);
        ctx.fill();
        ctx.fillStyle = '#fff';
        ctx.textAlign = 'left';
        ctx.textBaseline = 'top';
        lines.forEach((line, i) => ctx.fillText(line, tx + 7, ty + 6 + i * 13));
      }
    }

    _onMove(e) {
      if (!this.rows.length) return;
      const rect = this.canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      const { padL, padT, plotW, plotH } = this._layout();
      const { xMax, lo, hi } = this._ranges();
      const xAt = (km) => padL + (km / xMax) * plotW;
      const yAt = (v) => padT + plotH - ((Math.log10(v) - Math.log10(lo)) /
        (Math.log10(hi) - Math.log10(lo))) * plotH;
      let best = -1, bestD = 10;
      this.rows.forEach((b, i) => {
        const d = Math.hypot(xAt(b.baselineKm) - mx, yAt(b.poserrNorm) - my);
        if (d < bestD) { bestD = d; best = i; }
      });
      if (best !== this.hover) {
        this.hover = best;
        this.render();
        this.canvas.style.cursor = best >= 0 ? 'pointer' : 'default';
      }
    }
  }

  global.MCORS.QualityScatter = QualityScatter;
})(window);
