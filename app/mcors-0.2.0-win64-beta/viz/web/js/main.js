/**
 * 主控制器：串联各面板，处理数据分发与联动
 */
(function (global) {
  'use strict';

  const U = global.MCORS.util;
  /** 语言查表：与 esc/num 同源，缺失时回落中文原文 */
  const t = U.t;

  class Dashboard {
    constructor() {
      this.api = new global.MCORS.Api();
      this.snapshot = null;
      this.lastFrameCount = 0;
      this.lastFrameAt = 0;
      this.frameRate = 0;

      // 面板实例
      this.netMap = new global.MCORS.NetworkMap('networkMap');
      this.blPanel = new global.MCORS.BaselinePanel();
      this.stPanel = new global.MCORS.StationPanel();
      this.sky = new global.MCORS.SkyPlot('skyPlot', 'skyStation');
      this.trend = new global.MCORS.TrendChart('trendChart', 'trendMetric');
      this.scatter = new global.MCORS.QualityScatter('qualityScatter');
      this.ddQuality = new global.MCORS.DdQualityChart('ddQualityChart');
      this.atmos = new global.MCORS.AtmosCompareChart('atmosChart');
      this.amb = new global.MCORS.AmbConsistencyChart('ambChart');
      this.fixRate = new global.MCORS.FixRateChart('fixRateChart');
      this.elevQual = new global.MCORS.ElevationQualityChart('elevQualChart');
      this.ionTrop = new global.MCORS.IonTropTrendChart('ionTropChart');
      this.freqAvail = new global.MCORS.FreqAvailabilityChart('freqAvailChart');
      this.bllen = new global.MCORS.BaselineLengthHistogram('bllenChart');
      this.blFixRate = new global.MCORS.BaselineFixRateChart('blFixRateChart');
      this.ageQuant = new global.MCORS.AgeQuantileChart('ageQuantChart');
      this.dopQual = new global.MCORS.DopQualityChart('dopQualChart');
      this.trinetHealth = new global.MCORS.TrinetHealthChart('trinetHealthChart');
      this.stability = new global.MCORS.StationStabilityChart('stabilityChart');
      this.fresh = new global.MCORS.FreshnessHeatmap('freshChart');
      this.events = new global.MCORS.EventTimeline('eventList');
      this.ntripUsers = new global.MCORS.NtripUsers();
      this._analysisView = 'scatter';
      this._analysisGroup = 'quality';
      this._bindAnalysisTabs();

      this.selectedStation = null;

      /* UTC 时钟：CORS 运维按 UTC 读星历与解算时刻，顶栏常驻一个
       * 秒级时钟比让用户自己换算更直接。 */
      this._updateUtcClock();
      this._clockTimer = setInterval(() => this._updateUtcClock(), 1000);

      this._bindPanels();
      this._bindControls();

      // WebSocket
      this.api.onStatusChange = (ok) => this._renderConn(ok);
      this.api.onSnapshot((s) => this.onSnapshot(s));
      this.api.connect();

      // 命令输出抽屉
      this.drawer = document.getElementById('cmdDrawer');
      this.drawerOut = document.getElementById('cmdOut');
      this.mask = document.getElementById('mask');
      const btnCloseDrawer = document.getElementById('btnCloseDrawer');
      if (btnCloseDrawer) {
        btnCloseDrawer.onclick = () => {
          this.drawer.hidden = true;
          this.mask.hidden = true;
        };
      }
    }

    _bindPanels() {
      // 网图选中 → 联动站点下拉与天空图
      this.netMap.onSelect = (name) => {
        this.selectedStation = name;
        if (name) {
          U.toast('已选中基站', name);
          this._loadSky(name);
        }
      };

      // 基线表格点击 → 联动网图
      this.blPanel.onSelect = (name) => {
        this.selectedStation = name;
        this.netMap.highlight(name);
        this._loadSky(name);
      };
      this.blPanel.onRefresh = () => this._pollBaselines();

      // 站点表格点击 → 联动
      this.stPanel.onSelect = (name) => {
        this.selectedStation = name;
        this.netMap.highlight(name);
        this._loadSky(name);
      };
      this.stPanel.onChanged = () => {
        U.toast('列表已更新', t('等待引擎确认…'), 'warn');
        // 重新拉取字典
        global.MCORS.rest.post('/api/dict/reload').then(() => {
          this._pollBaselines();
        });
      };

      this.sky.onSelect = (name) => {
        if (!name) return;
        this.selectedStation = name;
        this.netMap.highlight(name);
      };
    }

    _bindControls() {
      const optTrinet = document.getElementById('optShowTrinet');
      const optTrinetFill = document.getElementById('optTrinetFill');
      const optLabels = document.getElementById('optShowLabels');
      const optCn = document.getElementById('optShowLabels2');
      const optBl = document.getElementById('optShowBaselines');
      const btnFit = document.getElementById('btnFitView');

      if (optTrinet) {
        optTrinet.onchange = () => {
          this.netMap.setShowTrinet(optTrinet.checked);
        };
      }
      if (optTrinetFill) {
        optTrinetFill.onchange = () => {
          this.netMap.setShowTrinetFill(optTrinetFill.checked);
        };
      }
      if (optLabels) {
        optLabels.onchange = () => {
          this.netMap.showLabels = optLabels.checked;
          this.netMap.render();
        };
      }
      if (optCn) {
        optCn.onchange = () => {
          this.netMap.showCnNames = optCn.checked;
          this.netMap.render();
        };
      }
      if (optBl) {
        optBl.onchange = () => {
          this.netMap.showBaselines = optBl.checked;
          this.netMap.render();
        };
      }
      if (btnFit) {
        btnFit.onclick = () => this.netMap.fitView();
      }
    }

    /** 请求引擎刷新基线（通过只读命令通道） */
    async _pollBaselines() {
      const r = await global.MCORS.rest.post('/api/console', { cmd: 'showbls' });
      if (r.ok && r.output) {
        U.toast('基线已刷新', '', 'ok');
      }
    }

    /** 加载指定站点的卫星数据 */
    _loadSky(name) {
      if (!this.snapshot || !name) return;
      const sel = document.getElementById('skyStation');
      if (sel && sel.value !== name) {
        const opt = sel.querySelector(`option[value="${CSS.escape(name)}"]`);
        if (opt) sel.value = name;
      }
      this._updateSky(name);
    }

    _updateSky(name) {
      if (!this.snapshot) return;
      const latest = this.snapshot.latest || {};

      /* latest 的 key 形如 `RTK:base→rover`（2026-12-08 起含两端站名）。
       * 不能再用 who === name 直接比 —— 那样只有单站名时代的 key 才命中，
       * 新 key 永远匹配不上，天空图恒显「No satellite data」。
       * 匹配规则统一走 U.stationPairHas，避免多处实现不同步。 */
      const involves = U.stationPairHas;
      let payload = null;
      for (const key of Object.keys(latest)) {
        const i = key.indexOf(':');
        const type = key.slice(0, i), who = key.slice(i + 1);
        if (type === 'RTK' && involves(who, name)) { payload = latest[key]; break; }
      }
      if (!payload) {
        for (const key of Object.keys(latest)) {
          const i = key.indexOf(':');
          const who = key.slice(i + 1);
          if (involves(who, name)) { payload = latest[key]; break; }
        }
      }

      if (!payload) {
        this.sky.setData(null, this.snapshot.caps);
        return;
      }

      this.sky.setData({
        sats: payload.sats || [],
        usedSats: this._usedSatsOf(name),
        title: `${name} · ${payload.type}`,
        qualityLabel: payload.qualityLabel,
        hdop: payload.hdop,
        pdop: payload.pdop,
        vdop: payload.vdop,
        numSat: payload.numSat
      }, this.snapshot.caps);
    }

    /** 从 GSA 汇总参与解算卫星 */
    _usedSatsOf(name) {
      const latest = this.snapshot ? this.snapshot.latest || {} : {};
      const used = new Set();
      /* 与 _updateSky 同一套匹配：key 为 RTK:base→rover，
       * 该站作为任一端出现即合并它的参与星。 */
      const involves = U.stationPairHas;
      for (const key of Object.keys(latest)) {
        const i = key.indexOf(':');
        const who = key.slice(i + 1);
        if (!involves(who, name)) continue;
        const p = latest[key];
        if (p && p.usedSats) p.usedSats.forEach((s) => used.add(s));
      }
      return [...used];
    }

    _bindAnalysisTabs() {
      this.analysisDrawer = document.getElementById('analysisDrawer');
      const tabs = document.querySelectorAll('#analysisTabs .ana-tab');
      tabs.forEach((btn) => {
        btn.onclick = () => this._showAnalysis(btn.dataset.view);
      });
      /* 一级分组：切换分组时显示对应子标签，并自动选中该组第一个视图。 */
      /* 定位误差分量的切换按钮：合成模 / ΔX / ΔY / ΔZ。 */
      document.querySelectorAll('#stabilityToolbar .mini-tab').forEach((btn) => {
        btn.onclick = () => {
          document.querySelectorAll('#stabilityToolbar .mini-tab').forEach((b) =>
            b.classList.toggle('on', b === btn));
          this.stability.setMetric(btn.dataset.metric);
        };
      });
      /* 大气延迟对比 / 逐星延迟分布：按基线筛选。 */
      const bindBlFilter = (selId, chart) => {
        const sel = document.getElementById(selId);
        if (!sel) return;
        sel.onchange = () => chart.setFilter(sel.value);
      };
      bindBlFilter('atmosBaseline', this.atmos);
      bindBlFilter('ambBaseline', this.amb);
      bindBlFilter('ionTropBaseline', this.ionTrop);
      bindBlFilter('blFixBaseline', this.blFixRate);
      /* 指定站下拉：按站过滤当前帧基线后重绘，不等下一帧快照。 */
      const bindStationFilter = (id, chart) => {
        const sel = document.getElementById(id);
        if (!sel) return;
        sel.onchange = () => chart.setData(
          this._blForStation(this.snapshot ? this.snapshot.baselines || [] : [], sel.value));
      };
      bindStationFilter('elevStation', this.elevQual);
      bindStationFilter('freqStation', this.freqAvail);
      bindStationFilter('bllenStation', this.bllen);
      /* DOP 站下拉：切换后按该站的 RTK 历史重绘。 */
      const dopSel = document.getElementById('dopStation');
      if (dopSel) dopSel.onchange = () => {
        const hist = (this.snapshot && this.snapshot.history) || {};
        this.dopQual.setData(hist[`RTK:${dopSel.value}`] || [], dopSel.value);
      };
      const stabSel = document.getElementById('stabilityBaseline');
      if (stabSel) stabSel.onchange = () => this.stability.setFilter(stabSel.value);
      const groups = document.querySelectorAll('#analysisGroupTabs .ana-group');
      groups.forEach((btn) => {
        btn.onclick = () => {
          const g = btn.dataset.group;
          document.querySelectorAll('#analysisGroupTabs .ana-group').forEach((b) =>
            b.classList.toggle('on', b === btn));
          document.querySelectorAll('.ana-subgroup').forEach((el) => {
            el.hidden = el.dataset.subgroup !== g;
          });
          const first = g === 'quality' ? 'scatter' : 'fresh';
          this._showAnalysis(first);
        };
      });
      const openBtn = document.getElementById('btnAnalysis');
      if (openBtn) openBtn.onclick = () => this._openAnalysis();
      const closeBtn = document.getElementById('analysisClose');
      if (closeBtn) closeBtn.onclick = () => this._closeAnalysis();
      document.addEventListener('keydown', (e) => {
        if (e.key === 'Escape' && this.analysisDrawer && !this.analysisDrawer.hidden) {
          this._closeAnalysis();
        }
      });
      this._showAnalysis('scatter');
    }

    _openAnalysis() {
      if (!this.analysisDrawer) return;
      this.analysisDrawer.hidden = false;
      this._showAnalysis(this._analysisView || 'scatter');
    }

    _closeAnalysis() {
      if (this.analysisDrawer) this.analysisDrawer.hidden = true;
    }

    _showAnalysis(view) {
      const map = {
        scatter: 'viewScatter', ddquality: 'viewDdQuality', atmos: 'viewAtmos',
        amb: 'viewAmb', fixrate: 'viewFixRate', elevqual: 'viewElevQual',
        iontrop: 'viewIonTrop', freqavail: 'viewFreqAvail', bllen: 'viewBllen',
        dopqual: 'viewDopQual', fresh: 'viewFresh', stability: 'viewStability',
        bloxrate: 'viewBlFixRate', agequant: 'viewAgeQuant', trinet: 'viewTrinet',
        events: 'viewEvents'
      };
      if (!map[view]) view = 'scatter';
      this._analysisView = view;
      /* 视图与分组必须同步：重开抽屉或从外部切视图时，若只恢复视图
       * 不恢复分组，会出现「视图可见但其子标签组隐藏」的错位。 */
      const opsViews = ['fresh', 'stability', 'bloxrate', 'agequant', 'trinet', 'events'];
      const group = opsViews.indexOf(view) >= 0 ? 'ops' : 'quality';
      this._analysisGroup = group;
      document.querySelectorAll('#analysisGroupTabs .ana-group').forEach((b) => {
        b.classList.toggle('on', b.dataset.group === group);
      });
      document.querySelectorAll('.ana-subgroup').forEach((el) => {
        el.hidden = el.dataset.subgroup !== group;
      });
      document.querySelectorAll('#analysisTabs .ana-tab').forEach((btn) => {
        btn.classList.toggle('on', btn.dataset.view === view);
      });
      for (const [k, id] of Object.entries(map)) {
        const el = document.getElementById(id);
        if (el) el.hidden = k !== view;
      }
      /* 隐藏容器里的 canvas 量不到宽度，切回来必须重新 resize + render。 */
      const chart = {
        scatter: this.scatter, ddquality: this.ddQuality, atmos: this.atmos,
        amb: this.amb, fixrate: this.fixRate, elevqual: this.elevQual,
        iontrop: this.ionTrop, freqavail: this.freqAvail, bllen: this.bllen,
        dopqual: this.dopQual, fresh: this.fresh, stability: this.stability,
        bloxrate: this.blFixRate, agequant: this.ageQuant, trinet: this.trinetHealth
      }[view];
      if (chart) { chart.resize(); chart.render(); }
      else if (view === 'events' && this.events) this.events.render();
    }

    /** 用基线列表填充筛选下拉；选项无变化时不重建，避免打断用户操作。 */
    _fillBaselineSelect(id, bls) {
      const sel = document.getElementById(id);
      if (!sel) return;
      const names = [...new Set(bls.map((b) =>
        `${b.baseName || b.baseSrcId}→${b.roverName || b.roverSrcId}`))].sort();
      const sig = names.join('|');
      if (sel._blSig === sig) return;   // 选项未变，保留 DOM 与当前选择
      const cur = sel.value;
      sel.innerHTML = `<option value="">${U.esc(t('全部基线'))}</option>` +
        names.map((n) => `<option value="${U.esc(n)}">${U.esc(n)}</option>`).join('');
      sel.value = names.indexOf(cur) >= 0 ? cur : '';
      sel._blSig = sig;
    }

    /** 用基线两端站名填充「指定站」下拉；签名缓存避免每帧重建打断操作。 */
    _fillStationSelect(id, bls) {
      const sel = document.getElementById(id);
      if (!sel) return;
      const names = [...new Set((bls || []).flatMap((b) => [
        b.baseName || b.baseSrcId, b.roverName || b.roverSrcId
      ]).filter(Boolean))].sort();
      const sig = names.join('|');
      if (sel._stationSig === sig) return;
      const cur = sel.value;
      sel.innerHTML = `<option value="">${U.esc(t('全部站'))}</option>` +
        names.map((n) => `<option value="${U.esc(n)}">${U.esc(n)}</option>`).join('');
      sel.value = names.indexOf(cur) >= 0 ? cur : '';
      sel._stationSig = sig;
    }

    /** 用 history 的 RTK 组填充 DOP 下拉。
     * 新 key 为 RTK:base→rover（精确区分基线）；旧持久化为 RTK:站名。
     * 下拉项是「组标识」而非单站名，选中后精确取一组，避免混算。 */
    _fillDopStationSelect(hist) {
      const sel = document.getElementById('dopStation');
      if (!sel) return;
      const groups = Object.keys(hist || {})
        .filter((k) => k.indexOf('RTK:') === 0)
        .map((k) => k.slice(4)).sort();
      const sig = groups.join('|');
      if (sel._dopSig === sig) return;
      const cur = sel.value;
      sel.innerHTML = `<option value="">${U.esc(t('全部站'))}</option>` +
        groups.map((n) => `<option value="${U.esc(n)}">${U.esc(n)}</option>`).join('');
      sel.value = groups.indexOf(cur) >= 0 ? cur : '';
      sel._dopSig = sig;
    }

    /** 取某站参与的基线中「数据最完整」的一条。
     * 注意：不能把多条基线的序列 concat 起来画一条线 —— 两组时间戳
     * 互相交错（A:100,300,500 + B:200,400,600），折线会在时间轴上
     * 来回跳，表现为密集锯齿和垂直跳变。这里只选一条，并在图上标出
     * 是哪条基线，保证曲线忠实反映单条基线的历史。
     * 兼容旧 key RTK:站名 与新 key RTK:base→rover。 */
    _histGroupForStation(hist, station) {
      if (!station) return null;
      const involves = U.stationPairHas;
      let best = null;
      for (const [k, arr] of Object.entries(hist || {})) {
        if (k.indexOf('RTK:') !== 0 || !Array.isArray(arr) || !arr.length) continue;
        const who = k.slice(4);
        if (!involves(who, station)) continue;
        if (!best || arr.length > best.rows.length) best = { key: k, label: who, rows: arr };
      }
      return best;
    }

    /** 按站名过滤基线：站名出现在基准站或流动站任一端即保留。 */
    _blForStation(bls, station) {
      if (!station) return bls;
      return (bls || []).filter((b) =>
        (b.baseName === station) || (b.roverName === station));
    }

    /** 用 poserrNames 的站名对填充稳定性图下拉；签名缓存避免每帧重建。 */
    _fillStabilitySelect(names) {
      const sel = document.getElementById('stabilityBaseline');
      if (!sel) return;
      const labels = [...new Set(Object.values(names || {}))].sort();
      const sig = labels.join('|');
      if (sel._blSig === sig) return;
      const cur = sel.value;
      sel.innerHTML = `<option value="">${U.esc(t('全部基线'))}</option>` +
        labels.map((n) => `<option value="${U.esc(n)}">${U.esc(n)}</option>`).join('');
      sel.value = labels.indexOf(cur) >= 0 ? cur : '';
      sel._blSig = sig;
    }

    onSnapshot(s) {
      /* 历史字段按 3 帧一次下发（采集层 HISTORY_EVERY，为压带宽）：
       * 字段缺失时沿用上一份，否则曲线会每 3 秒闪空一次。
       * fixRateHistory 是数组，其余是 {key: rows} 对象，空值形态不同。 */
      this._histCache = this._histCache || {};
      const ARRAYS = { fixRateHistory: 1 };
      for (const k of ['history', 'satHistory', 'poserrHistory', 'ageHistory',
        'blFixRateHistory', 'fixRateHistory']) {
        if (s[k] !== undefined) {
          this._histCache[k] = s[k];
        } else {
          s[k] = this._histCache[k] !== undefined
            ? this._histCache[k] : (ARRAYS[k] ? [] : {});
        }
      }

      this.snapshot = s;

      // 数据来源标识
      const srcTag = document.getElementById('sourceTag');
      if (srcTag) {
        const c = s.caps || {};
        // 有异常时直接显示诊断结论，比笼统的"实时/模拟"更有信息量
        if (c.level === 'error' || c.level === 'warn') {
          srcTag.textContent = c.msg;
          srcTag.style.color = c.level === 'error' ? 'var(--danger)' : 'var(--warn)';
          srcTag.title = c.hint || '';
        } else {
          const isMock = s.source === 'mock';
          srcTag.textContent = isMock
            ? t('模拟数据源（引擎未运行）')
            /* 整句走 t()：模板串硬拼会让英文态露出中文（截图上就是这个） */
            : t('实时数据源 · 已运行 {0}s')
                .replace('{0}', Math.round(s.uptimeMs / 1000));
          srcTag.style.color = isMock ? 'var(--warn)' : 'var(--text-3)';
          srcTag.title = '';
        }
      }

      // 顶部统计
      this._renderStats(s);
      this._renderConnSource(s);
      this._renderCapsBanner(s);

      // 各面板
      this.netMap.setData(s.stations, s.baselines, s.trinet);
      this._renderTopoStatus(s);
      /* 名册 + 填入：第 4 参传 trinet 播种名册 —— 基线表与网图一一对应
       * （无向等价：1→2 与 2→1 同一条基线），网图里有的边先显示
       * 「待解算」，$BLSOLS 每帧往对应行填数。播种只收两端都有真实
       * 站名的边（引擎三角网里有无解算输出的幽灵顶点，已在面板内过滤），
       * 行数与行序由此结构性稳定。 */
      this.blPanel.setData(s.baselines, s.caps, s.satHistory, s.trinet);
      this.stPanel.setData(s.stations, s.srcInfoStations);

      // 天空图下拉
      //
      // 旧逻辑只在用户点选后才设 selectedStation，而下拉默认是空值，
      // 于是天空图永远拿不到 payload，恒显「暂无卫星数据」——
      // 即使后端已经推来 10 颗星的可见星与解算星列表。
      // 这里在未选站时自动选中「有实时数据」的第一个站，
      // 用户手动选过之后就尊重用户选择（不覆盖）。
      if (!this.selectedStation) {
        const withData = Object.keys(s.latest || {});
        if (withData.length) {
          /* key 为 RTK:base→rover，selectedStation 要的是**站名**而不是
           * 整个站名对；取箭头后的 rover（天空图看流动站的可见星）。 */
          const who = (withData[0].split(':')[1] || '');
          const name = who.indexOf('→') >= 0 ? who.split('→')[1] : who;
          if (name) this.selectedStation = name;
        }
      }
      this.sky.setOptions(s.stations, this.selectedStation);
      if (this.selectedStation) this._updateSky(this.selectedStation);

      /* 趋势：优先取当前选中站的那一组，取不到则回退到任意一组。
       *
       * 这里的 key 匹配曾长期是「趋势图无曲线」的根因：
       * 采集层原先只广播第一组 RTK:，而选中站由网图/基线表/站点表点击
       * 写入（传的是**站名**，未必等于该组 key 里的 rover 名），
       * 于是 trendKey 拼出来的组在 s.history 里不存在 → setData([])。
       * 现在采集层广播全部组，但保留回退链：选中站没有历史时
       * 退到第一个 RTK: 组，好过整张图空着。 */
      const hist = s.history || {};
      /* key 现为 RTK:base→rover（旧持久化为 RTK:站名）。
       * 选中站时取它参与的基线中数据最完整的一条，绝不拼接多条 —— 
       * 拼接会让两组时间戳交错，曲线画成锯齿。 */
      let trendGroup = this.selectedStation
        ? this._histGroupForStation(hist, this.selectedStation) : null;
      if (!trendGroup) {
        const fb = Object.keys(hist).find((k) => k.startsWith('RTK:')) ||
                   Object.keys(hist)[0];
        if (fb) trendGroup = { key: fb, label: fb.replace(/^RTK:/, ''), rows: hist[fb] };
      }
      this.trend.setData(trendGroup ? trendGroup.rows : []);
      if (this.trend.setSource) this.trend.setSource(trendGroup ? trendGroup.label : '');

      /* 分析面板：各视图数据源不同，全部走同一帧快照。
       * 解算质量组用当前基线快照；运行监控组用后端累积的时序。 */
      const bls = s.baselines || [];
      this._fillBaselineSelect('atmosBaseline', bls);
      this._fillBaselineSelect('ambBaseline', bls);
      this.scatter.setData(bls);
      this.ddQuality.setData(bls);
      this.atmos.setData(bls);
      this.amb.setData(bls);
      this.fixRate.setData(s.fixRateHistory || []);
      /* 高度角分层 / 三频可用性 / 基线长度分布：当前帧聚合图，
       * 按「指定站」下拉过滤基线后统计（任一端为该站即计入）。 */
      this._fillStationSelect('elevStation', bls);
      this._fillStationSelect('freqStation', bls);
      this._fillStationSelect('bllenStation', bls);
      const elevSel = document.getElementById('elevStation');
      const freqSel = document.getElementById('freqStation');
      const bllenSel = document.getElementById('bllenStation');
      this.elevQual.setData(this._blForStation(bls, elevSel && elevSel.value));
      this.freqAvail.setData(this._blForStation(bls, freqSel && freqSel.value));
      this.bllen.setData(this._blForStation(bls, bllenSel && bllenSel.value));
      this._fillBaselineSelect('ionTropBaseline', bls);
      this.ionTrop.setData(s.satHistory || {}, s.poserrNames || {});
      this._fillBaselineSelect('blFixBaseline', bls);
      this.blFixRate.setData(s.blFixRateHistory || {}, s.poserrNames || {});
      this.ageQuant.setData(s.ageHistory || {});
      /* DOP 分级：下拉值是组标识（base→rover 或旧式站名），精确取一组；
       *「全部站」才合并所有组，避免把不同基线混算。 */
      this._fillDopStationSelect(hist);
      const dopSel = document.getElementById('dopStation');
      const dopStation = dopSel && dopSel.value;
      let dopRows, dopLabel;
      if (dopStation) {
        dopRows = hist[`RTK:${dopStation}`] || [];
        dopLabel = dopStation;
      } else {
        dopRows = Object.keys(hist).filter((k) => k.indexOf('RTK:') === 0)
          .reduce((a, k) => a.concat(hist[k] || []), []);
        dopLabel = t('全部站');
      }
      this.dopQual.setData(dopRows, dopLabel);
      this.trinetHealth.setData(s.trinet || null);
      this._fillStabilitySelect(s.poserrNames || {});
      this.stability.setData(s.poserrHistory || {}, s.poserrNames || {});
      this.fresh.setData(s.ageHistory || {}, bls);
      this.events.setData(s.events || []);
    }

    /** 顶栏 UTC 时钟（HH:MM:SS），每秒刷新一次。 */
    _updateUtcClock() {
      const el = document.getElementById('utcClock');
      if (!el) return;
      el.textContent = new Date().toISOString().slice(11, 19);
    }

    /**
     * 顶栏健康徽标：把「基站是否在线」「基线是否全部固定」两个事实
     * 合成一个可一眼判断的总态，免去用户逐个对比 KPI 数字。
     *
     * 虚拟站不算离线（它本来就没有 NTRIP 上游连接），否则只要加了
     * VRS 徽标就永远显示「存在异常」。
     */
    _renderHealth(stations, baselines) {
      const el = document.getElementById('healthBadge');
      if (!el) return;
      const txt = el.querySelector('b');
      if (!txt) return;

      /* 健康判据只取**基线解状态**，不数基站 online。
       * 原因：同一物理站常有 M/E 双挂载（如 MGRV/BCEP），引擎每历元
       * 只用一个挂载点，另一个必然显示 disconnected —— 若把它算成
       * 离线，健康徽标会在网络完全正常时长期报红。 */
      const unsolved = baselines.filter((b) => b.stat && b.level !== 'fix' && b.level !== 'fixdeg').length;
      const none = baselines.filter((b) => b.level === 'none').length;

      let level = 'ok';
      let label = t('网络健康');
      let tip = t('全部基线固定解');
      if (!stations.length) {
        level = 'idle'; label = t('等待数据'); tip = '';
      } else if (!baselines.length) {
        level = 'warn'; label = t('等待基线解算'); tip = '';
      } else if (none) {
        level = 'err'; label = t('存在异常');
        tip = `${t('存在未解基线')}：${none}`;
      } else if (unsolved) {
        level = 'warn'; label = t('存在降级');
        tip = `${t('部分基线未达固定解')}：${unsolved}`;
      }
      el.dataset.level = level;
      el.title = tip;
      txt.textContent = label;
    }

    _renderStats(s) {
      const stations = s.stations || [];
      const baselines = s.baselines || [];

      this._renderHealth(stations, baselines);

      const online = stations.filter((x) => x.online === true).length;
      const fix = baselines.filter((b) => b.level === 'fix' || b.level === 'fixdeg').length;

      const set = (id, val) => {
        const el = document.getElementById(id);
        if (el) el.querySelector('b').textContent = val;
      };
      set('statStations', stations.length);
      set('statBaselines', baselines.length);
      set('statFix', fix);
      set('statOnline', `${online}/${stations.length}`);

      /* 帧率：采集层每秒推一次快照，用帧数差值估算。
       *
       * 数据源字段是 `solution`（solution.c 的推送流）。
       * 原先这里读的是 `s.monitor` —— 那条通道已被废弃，
       * 字段名对不上会让 frameCount 取到 undefined，
       * 求出的帧率是 NaN，顶栏会直接显示 "NaN"。
       * 故这里既改用正确字段，又对非有限值做兜底，
       * 避免将来再改字段名时又以 NaN 的形式暴露到界面上。 */
      const m = s.solution || {};
      const cur = Number(m.frames);
      if (Number.isFinite(cur) && cur !== this.lastFrameCount && this.lastFrameAt) {
        const dt = (s.ts - this.lastFrameAt) / 1000;
        if (dt > 0) this.frameRate = (cur - this.lastFrameCount) / dt;
        this.lastFrameCount = cur;
        this.lastFrameAt = s.ts;
      } else if (!this.lastFrameAt || !Number.isFinite(this.lastFrameCount)) {
        this.lastFrameCount = Number.isFinite(cur) ? cur : 0;
        this.lastFrameAt = s.ts;
      }
      set('statFrames', Number.isFinite(this.frameRate) ? this.frameRate.toFixed(1) : '—');
    }

    /**
     * 显示三角网拓扑来源。
     *
     * 运维必须能一眼分清「这是引擎算出来的网」还是「前端自己凑的网」——
     * 前者是权威数据，后者只是引擎不可用时的示意，不能用来判断
     * 基线是否按预期组网。
     */
    _renderTopoStatus(s) {
      const el = document.getElementById('netTopoStatus');
      if (!el) return;
      const sw = el.querySelector('.sw');
      const txt = el.querySelector('b');
      const nm = this.netMap;

      const trinet = s.trinet || {};
      const err = trinet.error;

      let label;
      let cls;
      if (nm && nm.trinetSource === 'engine') {
        const n = (nm.trinetTris || []).length;
        // 整段走 t()：模板串直接拼中文会绕过语言包（漏翻过一处）
        label = t('引擎拓扑 {0} 面').replace('{0}', n);
        cls = 'ok';
      } else if (nm && nm.trinetSource === 'fallback') {
        label = t('引擎对齐失败·本地示意');
        cls = 'warn';
      } else if (nm && nm.trinetSource === 'local') {
        label = t('本地剖分·示意');
        cls = 'warn';
      } else {
        label = t('无拓扑');
        cls = 'off';
      }
      if (err) label += t('（链路错误）');

      if (txt) txt.textContent = label;
      el.title =
        t('三角网拓扑来源：') +
        (nm && nm.trinetSource ? nm.trinetSource : 'none') +
        (err ? '｜错误: ' + err : '') +
        (nm && nm.trinetWarnings && nm.trinetWarnings.length
          ? '｜告警: ' + nm.trinetWarnings.join('; ')
          : '');
      el.className = 'lg topo-' + cls;

      // 三角形数量同步到统计条，便于与基线数对照
      const tset = document.getElementById('statTrinet');
      if (tset) {
        const b = tset.querySelector('b');
        if (b) b.textContent = (nm && nm.trinetTris ? nm.trinetTris.length : 0);
      }
    }

    _renderConnSource(s) {
      const el = document.getElementById('wsText');
      const dot = document.getElementById('wsDot');
      if (!el || !dot) return;

      if (s.source === 'mock') {
        dot.className = 'dot on';
        el.textContent = t('模拟模式');
        return;
      }
      const ok = s.console && s.console.connected;
      dot.className = 'dot ' + (ok ? 'on' : 'off');
      el.textContent = ok ? t('引擎已连接') : t('引擎未连接');
    }

    _renderConn(wsOk) {
      if (!wsOk) {
        const dot = document.getElementById('wsDot');
        const txt = document.getElementById('wsText');
        if (dot) dot.className = 'dot off';
        if (txt) txt.textContent = t('采集层断开');
      }
    }

    /**
     * 数据链路诊断横幅。
     *
     * 实测发现上游 NTRIP 挂点只推星历不含观测值，若不在界面明示，
     * 用户会误判为"引擎坏了"。这里把采集层的诊断结论直接呈现出来。
     */
    _renderCapsBanner(s) {
      const el = document.getElementById('capsBanner');
      if (!el) return;

      const c = s.caps;
      if (!c || c.level === 'ok') {
        el.style.display = 'none';
        el.innerHTML = '';
        return;
      }

      const isMock = c.code === 'MOCK';
      if (isMock) {
        // mock 模式不算异常，用中性提示
        el.style.display = '';
        el.className = 'caps-banner mock';
        el.innerHTML =
          `<span class="caps-tag">${t('模拟')}</span>` +
          `<span class="caps-msg">${t('当前使用内置模拟数据源，未连接真实引擎。' +
          '启动 cors-engine 后设置 <code>MCORS_SOURCE=live</code> 可切换到实时链路。')}</span>`;
        return;
      }

      el.style.display = '';
      el.className = 'caps-banner ' + (c.level === 'error' ? 'error' : 'warn');
      el.innerHTML =
        `<span class="caps-tag">${global.MCORS.util.esc(c.msg)}</span>` +
        `<span class="caps-msg">${global.MCORS.util.esc(c.hint || '')}</span>` +
        `<span class="caps-meta">${t('已收帧')} ${c.frames} · ${t('在线')} ${c.online}/${c.total}</span>`;
    }
  }

  window.addEventListener('DOMContentLoaded', () => {
    // i18n 必须在Dashboard 之前就位：面板渲染时会调 t()，
    // 语言没定下来会先画一帧中文再被替换，视觉上闪一下。
    const i18n = global.MCORS.i18n;
    if (i18n) {
      i18n.applyDom();
      // mountToggle 要放在 applyDom 之后：applyDom 会按 data-i18n 规则
      // 重写 DOM 文本，若先挂载按钮，按钮文字会被刷回 HTML 里的初始值。
      i18n.mountToggle(document.getElementById('lang-toggle'));
    }
    global.MCORS.dashboard = new Dashboard();

    // 面板内容多为 JS 字符串 + canvas 绘制，不受 applyDom 覆盖。
    // 切换语言后拿最后一帧快照重画一次，否则会停在旧语言的界面上。
    if (i18n) {
      document.addEventListener('mcors:lang', () => {
        const d = global.MCORS.dashboard;
        if (d && d.snapshot) d.onSnapshot(d.snapshot);
      });
    }
  });
})(window);