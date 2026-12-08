/**
 * 事件时间线（DOM）
 *
 * 后端只记“状态变化与人工操作”，不记每帧数据：解算流/控制台通道断开恢复、
 * 站点上下线与增删、基线解状态变化与增删、用户增删、字典重载、
 * 引擎启停命令、数据龄期告警（带迟滞）。前端按时间倒序渲染，最新事件在上。
 */
(function (global) {
  'use strict';

  const U = global.MCORS.util;
  const t = U.t;

  const LEVEL_STAT = {
    fix: 'FIX', fixdeg: 'FIXDEG', float: 'FLOAT', ppp: 'PPP',
    dgps: 'DGPS', sbas: 'SBAS', single: 'SINGLE', dr: 'DR', none: 'NONE'
  };

  function levelLabel(lv) {
    return U.labelOf(LEVEL_STAT[lv] || String(lv || '').toUpperCase());
  }

  function pad(n) { return String(n).padStart(2, '0'); }

  /** 事件行显示短日期 + 时分秒；完整时间放在 title，便于回溯。 */
  function dateParts(ts) {
    if (!Number.isFinite(ts)) return { short: '—', full: '—' };
    const d = new Date(ts);
    return {
      short: `${pad(d.getMonth() + 1)}-${pad(d.getDate())}`,
      full: `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())} ` +
            `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`
    };
  }

  class EventTimeline {
    constructor(box) {
      this.box = (typeof box === 'string') ? document.getElementById(box) : box;
      this.events = [];
      if (!this.box) return;
      this.box.addEventListener('click', (e) => {
        const row = e.target.closest && e.target.closest('.event-row[data-ts]');
        if (row) row.classList.toggle('expanded');
      });
    }

    setData(events) {
      this.events = Array.isArray(events) ? events : [];
      this.render();
    }

    _text(e) {
      switch (e.kind) {
        case 'service.start': return t('采集层已启动');
        case 'baseline.seed': return t('已载入 {0} 条基线解算状态').replace('{0}', e.count || 0);
        case 'station.seed': return t('已载入 {0} 个站点状态').replace('{0}', e.count || 0);
        case 'solution.up': return t('解算流已连接');
        case 'solution.down': return t('解算流断开');
        case 'console.up': return t('控制台通道已连接');
        case 'console.down': return t('控制台通道断开');
        case 'engine.start': return t('已下发启动服务命令');
        case 'engine.stop': return t('已下发停止服务命令');
        case 'station.online': return t('站点 {0} 上线').replace('{0}', e.station || '—');
        case 'station.offline': return t('站点 {0} 离线').replace('{0}', e.station || '—');
        case 'station.add': return t('新增{0}：{1}')
          .replace('{0}', e.virtual ? t('虚拟站') : t('站点'))
          .replace('{1}', e.station || '—');
        case 'station.del': return t('删除{0}：{1}')
          .replace('{0}', e.virtual ? t('虚拟站') : t('站点'))
          .replace('{1}', e.station || '—');
        case 'baseline.add': return t('新增基线：{0}→{1}')
          .replace('{0}', e.base || '—').replace('{1}', e.rover || '—');
        case 'baseline.del': return t('删除基线：{0}→{1}')
          .replace('{0}', e.base || '—').replace('{1}', e.rover || '—');
        case 'user.add': return t('新增 NTRIP 用户：{0}{1}')
          .replace('{0}', e.user || '—')
          .replace('{1}', e.applied ? '' : t('（仅写入文件，引擎未连接）'));
        case 'user.del': return t('删除 NTRIP 用户：{0}{1}')
          .replace('{0}', e.user || '—')
          .replace('{1}', e.applied ? '' : t('（仅写入文件，引擎未连接）'));
        case 'dict.reload': return t('站点字典已重载{0}')
          .replace('{0}', e.count != null ? `（${e.count}）` : '');
        case 'config.error': return t('配置写入失败：{0}（引擎已生效，重启后会丢失）')
          .replace('{0}', e.detail || '—');
        case 'data.stale': return t('{0}→{1} 数据延迟 {2}s')
          .replace('{0}', e.base || '—').replace('{1}', e.rover || '—')
          .replace('{2}', e.ageS != null ? e.ageS : '—');
        case 'data.fresh': return t('{0}→{1} 数据恢复（{2}s）')
          .replace('{0}', e.base || '—').replace('{1}', e.rover || '—')
          .replace('{2}', e.ageS != null ? e.ageS : '—');
        case 'baseline.stat': {
          const from = levelLabel(e.from);
          const to = levelLabel(e.to);
          return t('{0}→{1}：{2} → {3}')
            .replace('{0}', e.base || '—')
            .replace('{1}', e.rover || '—')
            .replace('{2}', from)
            .replace('{3}', to);
        }
        default: return e.kind || '—';
      }
    }

    render() {
      if (!this.box) return;
      if (!this.events.length) {
        this.box.innerHTML = `<div class="event-empty">${t('暂无事件')}</div>`;
        return;
      }
      const list = this.events.slice(-200).reverse();
      this.box.innerHTML = list.map((e) => {
        const lv = e.level || 'info';
        const ts = Number.isFinite(e.ts) ? e.ts : Date.parse(e.ts);
        const dp = dateParts(ts);
        const text = this._text(e);
        return `<div class="event-row lvl-${lv}" data-ts="${ts || ''}" title="${U.esc(dp.full + '  ' + text)}">`
          + `<span class="event-time"><b>${U.clock(ts)}</b><small>${dp.short}</small></span>`
          + `<span class="event-dot"></span>`
          + `<span class="event-text">${U.esc(text)}</span>`
          + '</div>';
      }).join('');
    }
  }

  global.MCORS.EventTimeline = EventTimeline;
})(window);
