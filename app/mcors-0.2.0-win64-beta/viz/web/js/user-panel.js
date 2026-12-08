/**
 * NTRIP 代理用户管理（8002 端口 VRS 差分服务账号）
 *
 * 数据来源双轨：
 *   引擎 showusers  → 当前运行期用户（adduser/deluser 立即生效）
 *   conf/agentuser  → 持久化用户（重启后仍在）
 * 采集层合并两者并标出来源；写操作同时下发命令与写回文件，
 * 避免出现「界面上加完，重启就没了」。
 */
(function (global) {
  'use strict';

  const U = global.MCORS.util;
  const t = U.t;

  class NtripUsers {
    constructor() {
      this.modal = document.getElementById('modalUsers');
      this.form = document.getElementById('formUser');
      this.list = document.getElementById('userList');
      this.note = document.getElementById('userNote');
      this.mask = document.getElementById('mask');
      if (!this.modal || !this.form || !this.list) return;

      this.busy = false;

      const openBtn = document.getElementById('btnNtripUsers');
      if (openBtn) openBtn.onclick = () => this.open();
      const closeBtn = document.getElementById('btnCloseUsers');
      if (closeBtn) closeBtn.onclick = () => this.close();
      if (this.mask) this.mask.addEventListener('click', () => {
        if (!this.modal.hidden) this.close();
      });
      document.addEventListener('keydown', (e) => {
        if (e.key === 'Escape' && !this.modal.hidden) this.close();
      });

      this.form.onsubmit = (e) => {
        e.preventDefault();
        this.addUser();
      };
    }

    open() {
      this.modal.hidden = false;
      if (this.mask) this.mask.hidden = false;
      this.load();
      const input = this.form.elements.user;
      if (input) setTimeout(() => input.focus(), 40);
    }

    close() {
      this.modal.hidden = true;
      if (this.mask) this.mask.hidden = true;
    }

    async load() {
      this.list.innerHTML = `<div class="user-empty">${t('正在读取用户…')}</div>`;
      try {
        const r = await global.MCORS.rest.get('/api/users');
        if (!r.ok) {
          this.list.innerHTML = `<div class="user-empty err">${U.esc(r.error || t('读取失败'))}</div>`;
          return;
        }
        this.render(r.users || []);
        if (this.note) {
          this.note.textContent = r.engineOk
            ? t('列表已合并引擎运行期与 conf/agentuser；新增/删除会同时下发命令并写回文件。')
            : t('引擎未连接，以下为 conf/agentuser 中的账号；新增/删除将写入文件，引擎启动后生效。');
          this.note.classList.toggle('warn', !r.engineOk);
        }
      } catch (e) {
        this.list.innerHTML = `<div class="user-empty err">${U.esc(e.message)}</div>`;
      }
    }

    render(users) {
      if (!users.length) {
        this.list.innerHTML = `<div class="user-empty">${t('暂无 NTRIP 用户')}</div>`;
        return;
      }
      const srcLabel = (s) => (s === 'both' ? t('引擎 + 文件')
        : s === 'engine' ? t('仅运行期') : t('文件'));
      this.list.innerHTML = users.map((u) => `
        <div class="user-row">
          <code>${U.esc(u.user)}</code>
          <span class="user-src ${u.source === 'engine' ? 'warn' : ''}">${srcLabel(u.source)}</span>
          <button type="button" class="user-del" data-user="${U.esc(u.user)}">${t('删除')}</button>
        </div>`).join('');
      this.list.querySelectorAll('.user-del').forEach((btn) => {
        btn.onclick = () => this.delUser(btn.dataset.user);
      });
    }

    async addUser() {
      if (this.busy) return;
      const fd = new FormData(this.form);
      const user = String(fd.get('user') || '').trim();
      const passwd = String(fd.get('passwd') || '');
      if (!/^[A-Za-z0-9_.-]{1,32}$/.test(user)) {
        U.toast(t('新增失败'), t('用户名只能用字母、数字、下划线、点和连字符，长度 1-32'), 'err');
        return;
      }
      if (!passwd || passwd.length > 64 || /[\s,#]/.test(passwd)) {
        U.toast(t('新增失败'), t('密码需为 1-64 个字符，且不能含空白、逗号或 #'), 'err');
        return;
      }

      const btn = this.form.querySelector('button[type="submit"]');
      this.busy = true;
      if (btn) { btn.disabled = true; btn.textContent = t('提交中…'); }
      try {
        const r = await global.MCORS.rest.post('/api/user/add', { user, passwd });
        if (r.ok) {
          U.toast(t('用户已新增'), r.applied ? user : `${user}（${t('仅写入文件')}）`, 'ok');
          this.form.reset();
          await this.load();
        } else {
          U.toast(t('新增失败'), r.error || r.output || t('未知错误'), 'err');
        }
      } catch (e) {
        U.toast(t('请求异常'), e.message, 'err');
      } finally {
        this.busy = false;
        if (btn) { btn.disabled = false; btn.textContent = t('新增用户'); }
      }
    }

    async delUser(user) {
      if (!user) return;
      const ok = await U.confirmDialog(
        t('删除 NTRIP 用户'),
        t('确认删除用户 {0} ？该账号将无法再访问 8002 端口的 VRS 差分服务。')
          .replace('{0}', user)
      );
      if (!ok) return;
      try {
        const r = await global.MCORS.rest.post('/api/user/del', { user });
        if (r.ok) {
          U.toast(t('用户已删除'), user, 'ok');
          await this.load();
        } else {
          U.toast(t('删除失败'), r.error || r.output || t('未知错误'), 'err');
        }
      } catch (e) {
        U.toast(t('请求异常'), e.message, 'err');
      }
    }
  }

  global.MCORS.NtripUsers = NtripUsers;
})(window);
