"""Qt part of running scripts and launch files from the GUI: ManagedProcess (QProcess in its own process group), LogPane, CalibTab, StartTab.

Only processes that the GUI started are ever signalled (by their own process group id). Nothing here uses pkill or killall.
"""
import html
import json
import os
import signal
import time

from PyQt5 import QtCore, QtGui, QtWidgets

import tuner_run as R


def group_alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


class ManagedProcess(QtCore.QObject):
    """A command run with QProcess in its own session / process group (via `setsid`, so pid == pgid).
    Stop sends the signals of the stop plan to that group only: launch = SIGINT, +10 s SIGTERM, +5 s SIGKILL; script = SIGTERM, +3 s SIGKILL."""
    output = QtCore.pyqtSignal(str, str)        # line, kind
    finished = QtCore.pyqtSignal(int, bool)     # exit code, stopped by the user

    def __init__(self, title, argv, kind='script', env_extra=None, log_file=None, cwd=None, plan=None, parent=None):
        super().__init__(parent)
        self.title, self.argv, self.kind = title, list(argv), kind
        self.plan = plan if plan is not None else R.stop_plan(kind)
        self.env_extra, self.log_file, self.cwd = env_extra or {}, log_file, cwd or R.REPO_ROOT
        self.proc = None
        self.pid = None
        self.t0 = None
        self.code = None
        self.stopped = False
        self.output_text = []
        self._buf = ''
        self._step = 0
        self._fh = None
        self.signals_sent = []
        self._flush = QtCore.QTimer(self)
        self._flush.setSingleShot(True)
        self._flush.timeout.connect(self._flush_partial)

    # ---- state
    @property
    def running(self):
        return self.proc is not None and self.proc.state() != QtCore.QProcess.NotRunning

    def alive(self):
        return self.running or (self.pid is not None and group_alive(self.pid))

    def elapsed(self):
        return 0.0 if self.t0 is None else time.time() - self.t0

    # ---- start / write
    def start(self):
        env = QtCore.QProcessEnvironment.systemEnvironment()
        env.insert('PYTHONUNBUFFERED', '1')
        for k, v in self.env_extra.items():
            env.insert(k, str(v))
        self.proc = QtCore.QProcess(self)
        self.proc.setProcessEnvironment(env)
        self.proc.setWorkingDirectory(self.cwd)
        self.proc.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        self.proc.readyRead.connect(self._read)
        self.proc.finished.connect(self._finished)
        self.proc.errorOccurred.connect(self._error)
        if self.log_file:
            os.makedirs(os.path.dirname(self.log_file), exist_ok=True)
            self._fh = open(self.log_file, 'a', encoding='utf-8')
            self._fh.write('# %s\n# %s\n' % (time.strftime('%Y-%m-%d %H:%M:%S'), R.shell_quote(self.argv)))
        self.t0 = time.time()
        self.proc.start('setsid', ['--'] + self.argv)
        if not self.proc.waitForStarted(5000):
            self._emit('cannot start: %s' % self.proc.errorString(), 'error')
            return False
        self.pid = int(self.proc.processId())
        self._emit('$ ' + R.shell_quote(self.argv) + '   (pid %d)' % self.pid, 'info')
        return True

    def write_line(self, text):
        if self.running:
            self.proc.write((text + '\n').encode())
            self._emit('> ' + text, 'info')

    # ---- output
    def _emit(self, line, kind=None):
        kind = kind or R.classify_line(line)
        self.output_text.append(line)
        if self._fh:
            self._fh.write(line + '\n')
            self._fh.flush()
        self.output.emit(line, kind)

    def _read(self):
        data = bytes(self.proc.readAll()).decode('utf-8', 'replace')
        self._buf += data.replace('\r\n', '\n').replace('\r', '\n')
        while '\n' in self._buf:
            line, self._buf = self._buf.split('\n', 1)
            self._emit(line)
        if self._buf:
            self._flush.start(400)          # a prompt without a newline (input()) is shown after 0.4 s

    def _flush_partial(self):
        if self._buf:
            self._emit(self._buf.rstrip() + '   [waiting for input]', 'info')
            self._buf = ''

    def _error(self, err):
        if err == QtCore.QProcess.FailedToStart:
            self._emit('cannot start %s: %s' % (self.argv[0], self.proc.errorString()), 'error')

    def _finished(self, code, status):
        if self._buf:
            self._emit(self._buf)
            self._buf = ''
        self.code = int(code) if status == QtCore.QProcess.NormalExit else -int(code)
        text, _ = R.exit_text(self.code, self.stopped)
        self._emit('--- finished after %.1f s: %s' % (self.elapsed(), text), 'info')
        if self._fh:
            self._fh.close()
            self._fh = None
        self.finished.emit(self.code, self.stopped)

    # ---- stop
    def stop(self):
        """Start the stop plan. Safe to call twice. Only this process's own group is signalled."""
        if not self.alive() or self.pid is None or self.stopped:
            return
        self.stopped = True
        self._step = 0
        self._send()

    def _send(self):
        if not self.alive() or self._step >= len(self.plan):
            return
        name, _ = self.plan[self._step]
        try:
            os.killpg(self.pid, getattr(signal, name))
            self.signals_sent.append(name)
            self._emit('--- %s sent to process group %d' % (name, self.pid), 'info')
        except ProcessLookupError:
            return
        self._step += 1
        if self._step < len(self.plan):
            QtCore.QTimer.singleShot(int(self.plan[self._step][1] * 1000), self._send)


class ProcessRegistry(QtCore.QObject):
    """Every process the GUI started (so that they can be stopped when the GUI closes)."""

    def __init__(self):
        super().__init__()
        self.items = []

    def add(self, mp):
        self.items.append(mp)
        return mp

    def running(self):
        return [m for m in self.items if m.alive()]

    def stop_all(self, wait_s=None):
        """Stop everything that is running and wait (with the event loop running) until it is gone or the plan is over."""
        live = self.running()
        for m in live:
            m.stop()
        total = max([sum(d for _, d in m.plan) for m in live] + [0]) + 2.0
        end = time.time() + (wait_s if wait_s is not None else total)
        while time.time() < end and self.running():
            QtWidgets.QApplication.processEvents()
            time.sleep(0.05)
        return not self.running()


class LogPane(QtWidgets.QPlainTextEdit):
    def __init__(self, maxlines=6000):
        super().__init__()
        self.setReadOnly(True)
        self.setFont(QtGui.QFont('monospace'))
        self.setMaximumBlockCount(maxlines)
        self.setLineWrapMode(QtWidgets.QPlainTextEdit.NoWrap)

    def add(self, line, kind):
        fmt = QtGui.QTextCharFormat()
        fmt.setForeground(QtGui.QColor(R.LINE_COLORS.get(kind, '#222')))
        if kind in ('fail', 'error', 'pass'):
            fmt.setFontWeight(QtGui.QFont.Bold)
        cur = self.textCursor()
        cur.movePosition(QtGui.QTextCursor.End)
        cur.insertText(line + '\n', fmt)
        self.verticalScrollBar().setValue(self.verticalScrollBar().maximum())


# =============================================================================================== calibration tab
class CalibTab(QtWidgets.QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self.mp = None
        self.fields = {}
        self.sub_combo = None
        self.cur = None
        self.result_btns = []
        h = QtWidgets.QHBoxLayout(self)
        left = QtWidgets.QVBoxLayout()
        self.list = QtWidgets.QListWidget()
        self.list.setMaximumWidth(330)
        for c in R.CALIB:
            self.list.addItem(('[moves the rover]  ' if c['moves'] else '') + c['title'])
        left.addWidget(QtWidgets.QLabel('Scripts that exist in this checkout:'))
        left.addWidget(self.list, 1)
        extra = R.extra_real_scripts()
        nw = QtWidgets.QLabel('<span style="color:#555">Not wired in: %s%s</span>' % (
            '; '.join('%s (%s)' % (a, b) for a, b in R.NOT_WIRED if 'tools/real' not in a),
            ('. Found tools/real: ' + ', '.join(os.path.basename(x) for x in extra)) if extra else '. tools/real/check_*.py: not in this checkout (real-rover branch only)'))
        nw.setWordWrap(True)
        nw.setTextFormat(QtCore.Qt.RichText)
        left.addWidget(nw)
        h.addLayout(left)
        right = QtWidgets.QVBoxLayout()
        self.title = QtWidgets.QLabel()
        self.title.setStyleSheet('font-size:16px; font-weight:bold;')
        self.measures = QtWidgets.QLabel()
        self.measures.setWordWrap(True)
        self.safety = QtWidgets.QLabel()
        self.safety.setWordWrap(True)
        self.safety.setStyleSheet('background:#fff3cd; padding:4px;')
        self.howto = QtWidgets.QTextEdit()          # scrolls: the camera entries have a long how-to
        self.howto.setReadOnly(True)
        self.howto.setMaximumHeight(96)
        self.howto.setStyleSheet('background:#e3f2fd;')
        self.cmd_lbl = QtWidgets.QLabel()
        self.cmd_lbl.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.cmd_lbl.setWordWrap(True)
        self.drift = QtWidgets.QLabel()
        self.drift.setWordWrap(True)
        self.form_box = QtWidgets.QGroupBox('Arguments (read from the argparse of the script)')
        self.form = QtWidgets.QFormLayout(self.form_box)
        for w in (self.title, self.measures, self.safety, self.howto, self.form_box, self.cmd_lbl, self.drift):
            right.addWidget(w)
        bar = QtWidgets.QHBoxLayout()
        self.run_btn = QtWidgets.QPushButton('Run')
        self.run_btn.clicked.connect(self.run)
        self.stop_btn = QtWidgets.QPushButton('Stop')
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self.stop)
        self.status = QtWidgets.QLabel('not run')
        self.elapsed = QtWidgets.QLabel('')
        for w in (self.run_btn, self.stop_btn, self.status, self.elapsed):
            bar.addWidget(w)
        bar.addStretch(1)
        right.addLayout(bar)
        inp = QtWidgets.QHBoxLayout()
        self.input = QtWidgets.QLineEdit()
        self.input.setPlaceholderText('text for the script (for example the distance you measured), then Send')
        self.input.returnPressed.connect(self.send)
        sb = QtWidgets.QPushButton('Send')
        sb.clicked.connect(self.send)
        eb = QtWidgets.QPushButton('Send Enter')
        eb.clicked.connect(lambda: self.send(True))
        for w in (self.input, sb, eb):
            inp.addWidget(w)
        right.addLayout(inp)
        self.preview = QtWidgets.QLabel('')
        self.preview.setAlignment(QtCore.Qt.AlignCenter)
        self.preview.setMinimumHeight(0)
        self.preview.setMaximumHeight(210)
        self.preview.setStyleSheet('background:#222; color:#bbb;')
        self.preview.hide()
        self._preview_mtime = 0.0
        right.addWidget(self.preview)
        self.log = LogPane()
        right.addWidget(self.log, 1)
        self.res_box = QtWidgets.QGroupBox('Result values found in the output')
        self.res_lay = QtWidgets.QVBoxLayout(self.res_box)
        self.res_lay.addWidget(QtWidgets.QLabel('none yet'))
        right.addWidget(self.res_box)
        h.addLayout(right, 1)
        self.tick = QtCore.QTimer(self)
        self.tick.timeout.connect(self._tick)
        self.list.currentRowChanged.connect(self.select)
        self.list.setCurrentRow(0)

    # ---- selection and form
    def select(self, row):
        if row < 0 or (self.mp is not None and self.mp.alive()):
            return
        self.cur = R.CALIB[row]
        c = self.cur
        self.title.setText(c['title'])
        self.measures.setText('<b>What it measures.</b> ' + c['measures'])
        self.safety.setText('<b>Safety.</b> ' + c['safety'])
        self.howto.setHtml('<b>How to do it.</b> ' + html.escape(c['howto']) if c.get('howto') else '')
        self.howto.setVisible(bool(c.get('howto')))
        self.preview.setVisible(bool(c.get('preview')))
        self.preview.setText('annotated preview appears here while the script runs (detected corners)')
        self._preview_mtime = 0.0
        self._build_form()
        self._check_help()

    def select_id(self, sid):
        for i, c in enumerate(R.CALIB):
            if c['id'] == sid:
                self.list.setCurrentRow(i)
                return True
        return False

    def _clear_form(self):
        while self.form.rowCount():
            self.form.removeRow(0)
        self.fields = {}
        self.sub_combo = None

    def _build_form(self):
        self._clear_form()
        c = self.cur
        if c.get('positional') is not None:
            p = c['positional']
            cb = QtWidgets.QComboBox()
            cb.addItems(p['choices'])
            cb.setCurrentText(p['default'])
            cb.currentIndexChanged.connect(self._cmd_preview)
            self.fields['__positional__'] = cb
            self.form.addRow('mode', cb)
        if 'sub' in c:
            self.sub_combo = QtWidgets.QComboBox()
            self.sub_combo.addItems(sorted(c['sub']))
            self.sub_combo.currentIndexChanged.connect(self._rebuild_sub)
            self.form.addRow('test', self.sub_combo)
            self._add_fields(R.fields_for(c, self.sub_combo.currentText()))
        else:
            self._add_fields(R.fields_for(c))
        self._cmd_preview()

    def _rebuild_sub(self):
        for k in [k for k in self.fields if k != '__positional__']:
            w = self.fields.pop(k)
            self.form.removeRow(w)
        self._add_fields(R.fields_for(self.cur, self.sub_combo.currentText()))
        self._cmd_preview()
        self._check_help()

    def _add_fields(self, fields):
        for f in fields:
            if f['kind'] == 'bool':
                w = QtWidgets.QCheckBox(f['help'])
                w.setChecked(bool(f['default']))
                w.stateChanged.connect(self._cmd_preview)
                self.form.addRow(f['flag'], w)
            else:
                w = QtWidgets.QLineEdit(str(f['default']))
                w.setToolTip(f['help'])
                w.textChanged.connect(self._cmd_preview)
                lab = QtWidgets.QLabel('%s <span style="color:#777">%s%s</span>' % (f['flag'], f['help'], ' (required)' if f.get('required') else ''))
                lab.setTextFormat(QtCore.Qt.RichText)
                self.form.addRow(lab, w)
            self.fields[f['flag']] = w

    def values(self):
        v = {}
        for k, w in self.fields.items():
            v[k] = w.isChecked() if isinstance(w, QtWidgets.QCheckBox) else (w.currentText() if isinstance(w, QtWidgets.QComboBox) else w.text())
        return v

    def command(self):
        return R.build_command(self.cur, self.values(), self.sub_combo.currentText() if self.sub_combo else None)

    def _cmd_preview(self, *_):
        try:
            self.cmd_lbl.setText('<span style="color:#555">command: </span><code>%s</code>' % html.escape(R.shell_quote(self.command())))
        except ValueError as e:
            self.cmd_lbl.setText('<span style="color:#c62828">%s</span>' % html.escape(str(e)))

    def _check_help(self):
        """Compare the arguments of the form with the --help output of the script (the form must never offer a flag the script lacks).
        A script with sub-commands is asked twice: `--help` (global flags) and `<sub> --help` (the flags of that test)."""
        c = self.cur
        sub = self.sub_combo.currentText() if self.sub_combo else None
        calls = [[R.script_path(c), '--help']] + ([[R.script_path(c), sub, '--help']] if sub else [])
        self.drift.setText('checking --help of the script ...')
        texts, codes = [], []

        def run_next(i=0):
            if i >= len(calls):
                return finish()
            p = QtCore.QProcess(self)
            p.setProcessChannelMode(QtCore.QProcess.MergedChannels)

            def done(code, status, p=p):
                texts.append(bytes(p.readAll()).decode('utf-8', 'replace'))
                codes.append(code)
                run_next(i + 1)
            p.finished.connect(done)
            p.start('python3', calls[i])

        def finish():
            if self.cur is not c:
                return
            have = R.parse_help_flags('\n'.join(texts))
            want = set(c.get('pre', [])) | R.fixed_flags(c) | {f['flag'] for f in R.fields_for(c, sub)}
            missing = sorted(want - have)
            if any(x != 0 for x in codes) and not have:
                self.drift.setText('<span style="color:#c62828">--help failed (exit %s): %s</span>' % (codes, html.escape(texts[-1][-200:])))
            elif missing:
                self.drift.setText('<span style="color:#c62828">WARNING: the script no longer lists %s: this form is out of date</span>' % ', '.join(missing))
            else:
                self.drift.setText('<span style="color:#2e7d32">--help of the script lists all %d arguments of this form.</span>' % len(want))
        run_next()

    # ---- run / stop
    def run(self):
        if self.mp is not None and self.mp.alive():
            return
        c = self.cur
        try:
            argv = self.command()
        except ValueError as e:
            QtWidgets.QMessageBox.warning(self, 'Arguments', str(e))
            return
        if not os.path.exists(R.script_path(c)):
            QtWidgets.QMessageBox.warning(self, 'Script missing', 'Not found: %s' % R.script_path(c))
            return
        if c['moves'] and QtWidgets.QMessageBox.warning(
                self, 'The rover will move', '%s\n\nCommand:\n%s\n\nE-stop state: %s\n\nStart the script?' % (c['safety'], R.shell_quote(argv), self.win.estop_state_text()),
                QtWidgets.QMessageBox.Ok | QtWidgets.QMessageBox.Cancel) != QtWidgets.QMessageBox.Ok:
            return
        self.log.clear()
        self._clear_results()
        if c.get('preview'):
            try:
                os.remove(c['preview'])
            except OSError:
                pass
            self._preview_mtime = 0.0
        self.mp = ManagedProcess(c['title'], argv, 'script', log_file=R.log_path(c['id']), parent=self)
        self.win.registry.add(self.mp)
        self.mp.output.connect(self.log.add)
        self.mp.finished.connect(self._done)
        if self.mp.start():
            self.run_btn.setEnabled(False)
            self.stop_btn.setEnabled(True)
            self.status.setText('<span style="color:#1565c0">running</span>')
            self.tick.start(250)

    def stop(self):
        if self.mp is not None:
            self.mp.stop()
            self.status.setText('<span style="color:#ef8f00">stopping ...</span>')

    def send(self, enter=False):
        if self.mp is not None and self.mp.running:
            self.mp.write_line('' if enter is True else self.input.text())
            self.input.clear()

    def _tick(self):
        if self.mp is not None:
            self.elapsed.setText('%.1f s' % self.mp.elapsed())
        self._refresh_preview()

    def _refresh_preview(self):
        """Annotated PNG that the camera scripts rewrite while they run (a file, so it works over SSH / remote display too)."""
        path = (self.cur or {}).get('preview')
        if not path or not os.path.exists(path):
            return
        try:
            mt = os.path.getmtime(path)
            if mt == self._preview_mtime:
                return
            pm = QtGui.QPixmap(path)
            if not pm.isNull():
                self._preview_mtime = mt
                self.preview.setPixmap(pm.scaledToHeight(200, QtCore.Qt.SmoothTransformation))
        except OSError:
            pass

    def _done(self, code, stopped):
        self.tick.stop()
        self._tick()
        text, color = R.exit_text(code, stopped)
        self.status.setText('<b style="color:%s">%s</b>' % (color, text))
        self.run_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)
        self._show_results(R.parse_results(self.cur, '\n'.join(self.mp.output_text)))
        self.win.say('%s: %s, log %s' % (self.cur['title'], text, self.mp.log_file))

    # ---- results
    def _clear_results(self):
        while self.res_lay.count():
            w = self.res_lay.takeAt(0).widget()
            if w:
                w.deleteLater()

    def _show_results(self, results):
        self._clear_results()
        if not results:
            self.res_lay.addWidget(QtWidgets.QLabel('no value in a known format'))
            return
        for r in results:
            row = QtWidgets.QWidget()
            hl = QtWidgets.QHBoxLayout(row)
            hl.setContentsMargins(0, 0, 0, 0)
            hl.addWidget(QtWidgets.QLabel('<b>%s = %g</b> &nbsp; (for %s)' % (r['label'], r['value'], ', '.join('%s.%s' % (n.replace('_node', ''), p) for n, p in r['targets']))))
            b = QtWidgets.QPushButton('Apply to parameter')
            b.setToolTip('Sets the value on the running node(s) (restart-needed parameters are stored and used after the restart). '
                         'To write it into the YAML use Profiles > Export to config.')
            b.clicked.connect(lambda _=False, r=r: self.apply(r))
            hl.addWidget(b)
            hl.addStretch(1)
            self.res_lay.addWidget(row)

    def apply(self, r):
        done = []
        for node, name in r['targets']:
            row = self.win.row(node, name)
            if row is None or row.state != 'ok':
                done.append('%s.%s: node offline, not set' % (node, name))
                continue
            row.set_editor(r['value'])
            self.win.set_param(row, r['value'])
            done.append('%s.%s set to %g' % (node, name, r['value']))
        self.win.say('; '.join(done))
        QtWidgets.QMessageBox.information(self, 'Apply to parameter', '\n'.join(done) + '\n\nThese parameters are read when the node starts: restart the node '
                                          '(Restart node button of the parameter tab, or the Start / Stop tab). To keep the value for the next start use '
                                          'Profiles > Export to config.')


# =============================================================================================== start / stop tab
class StartTab(QtWidgets.QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self.args_cache = {}
        self.arg_widgets = {}
        self.defaults = {}
        self.cur = None
        self.procs = []              # (ManagedProcess, LogPane, label)
        self.node_procs = {}         # node -> ManagedProcess started by the GUI
        self.presets_file = os.path.join(R.P.PROFILE_DIR, 'start_presets.json')
        h = QtWidgets.QHBoxLayout(self)
        left = QtWidgets.QVBoxLayout()
        self.list = QtWidgets.QListWidget()
        self.list.setMaximumWidth(330)
        for l in R.LAUNCHES:
            self.list.addItem(('[can drive] ' if l['moves'] else '') + l['title'])
        self.list.addItem('PoC bench map (simulator test, poc_bench.py)')
        left.addWidget(QtWidgets.QLabel('What to start (launch files that exist):'))
        left.addWidget(self.list)
        nb = QtWidgets.QGroupBox('Single node')
        nl = QtWidgets.QVBoxLayout(nb)
        self.node_combo = QtWidgets.QComboBox()
        import tuner_catalog as C
        self.node_combo.addItems(sorted({p.node for p in C.CATALOG}))
        nl.addWidget(self.node_combo)
        bl = QtWidgets.QHBoxLayout()
        b1 = QtWidgets.QPushButton('Start node')
        b1.clicked.connect(lambda: self.start_node(self.node_combo.currentText()))
        b2 = QtWidgets.QPushButton('Restart node')
        b2.clicked.connect(lambda: self.win.restart_node(self.node_combo.currentText()))
        bl.addWidget(b1)
        bl.addWidget(b2)
        nl.addLayout(bl)
        nlab = QtWidgets.QLabel('Starts <code>ros2 run</code> with a params file written from the values in the parameter tabs. Restart works only for nodes started here; '
                                'a node of a launch file is restarted with its launch (it needs the launch arguments and the other nodes).')
        nlab.setWordWrap(True)
        nlab.setTextFormat(QtCore.Qt.RichText)
        nl.addWidget(nlab)
        left.addWidget(nb)
        left.addStretch(1)
        h.addLayout(left)
        right = QtWidgets.QVBoxLayout()
        self.title = QtWidgets.QLabel()
        self.title.setStyleSheet('font-size:16px; font-weight:bold;')
        self.note = QtWidgets.QLabel()
        self.note.setWordWrap(True)
        self.estop = QtWidgets.QLabel()
        right.addWidget(self.title)
        right.addWidget(self.note)
        right.addWidget(self.estop)
        pb = QtWidgets.QHBoxLayout()
        pb.addWidget(QtWidgets.QLabel('Preset:'))
        self.preset = QtWidgets.QComboBox()
        pb.addWidget(self.preset)
        ab = QtWidgets.QPushButton('Apply preset')
        ab.clicked.connect(self.apply_preset)
        sb = QtWidgets.QPushButton('Save form as preset ...')
        sb.clicked.connect(self.save_preset)
        pb.addWidget(ab)
        pb.addWidget(sb)
        pb.addStretch(1)
        right.addLayout(pb)
        self.form_box = QtWidgets.QGroupBox('Launch arguments (read from the launch file with --show-args)')
        self.form = QtWidgets.QFormLayout(self.form_box)
        sc = QtWidgets.QScrollArea()
        sc.setWidgetResizable(True)
        sc.setWidget(self.form_box)
        sc.setMinimumHeight(190)
        sc.setMaximumHeight(260)
        right.addWidget(sc)
        lk = QtWidgets.QHBoxLayout()
        self.lock_chk = QtWidgets.QCheckBox('Gazebo lock (flock)')
        self.lock_edit = QtWidgets.QLineEdit(os.environ.get('IGVC_GZ_LOCK', '/tmp/gz.lock'))
        self.lock_chk.setChecked(True)
        self.lock_edit.textChanged.connect(lambda *_: self._preview())
        self.lock_chk.stateChanged.connect(lambda *_: self._preview())
        lk.addWidget(self.lock_chk)
        lk.addWidget(self.lock_edit, 1)
        self.lock_row = QtWidgets.QWidget()
        self.lock_row.setLayout(lk)
        right.addWidget(self.lock_row)
        self.cmd_lbl = QtWidgets.QLabel()
        self.cmd_lbl.setWordWrap(True)
        self.cmd_lbl.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        right.addWidget(self.cmd_lbl)
        bar = QtWidgets.QHBoxLayout()
        self.start_btn = QtWidgets.QPushButton('Start')
        self.start_btn.setStyleSheet('font-weight:bold;')
        self.start_btn.clicked.connect(self.start_selected)
        self.stop_btn = QtWidgets.QPushButton('Stop selected')
        self.stop_btn.clicked.connect(self.stop_selected)
        self.stopall_btn = QtWidgets.QPushButton('Stop everything started here')
        self.stopall_btn.clicked.connect(lambda: [m.stop() for m in self.win.registry.running()])
        for w in (self.start_btn, self.stop_btn, self.stopall_btn):
            bar.addWidget(w)
        bar.addStretch(1)
        right.addLayout(bar)
        self.table = QtWidgets.QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(['Process', 'Status', 'PID', 'Elapsed'])
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.table.setColumnWidth(0, 340)
        self.table.setMaximumHeight(110)
        self.table.itemSelectionChanged.connect(self._show_log)
        right.addWidget(self.table)
        self.logs = QtWidgets.QStackedWidget()
        self.logs.addWidget(QtWidgets.QLabel('Nothing started yet.'))
        right.addWidget(self.logs, 1)
        h.addLayout(right, 1)
        self.tick = QtCore.QTimer(self)
        self.tick.timeout.connect(self._tick)
        self.tick.start(500)
        self.list.currentRowChanged.connect(self.select)
        self.list.setCurrentRow(0)

    # ---- selection and form
    def select(self, row):
        if row < 0:
            return
        self.cur = ('bench', None) if row >= len(R.LAUNCHES) else ('launch', R.LAUNCHES[row])
        self.lock_row.setVisible(self.cur[0] == 'launch' and self.cur[1].get('lock', False))
        self.preset.clear()
        self.preset.addItems(list(R.PRESETS) + list(self._user_presets()))
        if self.cur[0] == 'bench':
            self.title.setText('PoC bench map (poc_bench.py)')
            self.note.setText('Runs one of the six simulated PoC maps headless with the stack and judges it. Takes the Gazebo lock itself. The simulator nodes run on the '
                              'domain of this GUI (IGVC_TEST_DOMAIN is set to ROS_DOMAIN_ID).')
            self._build_form([{'name': 'map', 'desc': 'map number 1 to 6', 'default': '1'}, {'name': 'out', 'desc': 'output folder', 'default': '/tmp/tuner_poc_bench'}])
            return
        spec = self.cur[1]
        self.title.setText(spec['title'])
        self.note.setText(spec['note'] + ('  File: ' + spec['file']))
        if spec['id'] in self.args_cache:
            self._build_form(self.args_cache[spec['id']])
        else:
            self._load_args(spec)

    def _load_args(self, spec):
        self._clear_form()
        self.form.addRow(QtWidgets.QLabel('loading the arguments of the launch file ...'))
        p = QtCore.QProcess(self)
        p.setProcessChannelMode(QtCore.QProcess.MergedChannels)

        def done(code, status, spec=spec, p=p):
            text = bytes(p.readAll()).decode('utf-8', 'replace')
            args = R.parse_show_args(text)
            self.args_cache[spec['id']] = args
            if self.cur and self.cur[1] is spec:
                self._build_form(args if args else [])
                if not args:
                    self.form.addRow(QtWidgets.QLabel('<span style="color:#c62828">no arguments read (exit %s): %s</span>' % (code, html.escape(text[-160:]))))
        p.finished.connect(done)
        p.start(spec['show'][0], spec['show'][1:])

    def _clear_form(self):
        while self.form.rowCount():
            self.form.removeRow(0)
        self.arg_widgets = {}
        self.defaults = {}

    def _build_form(self, args):
        self._clear_form()
        for a in args:
            d = a['default'] if a['default'] is not None else ''
            self.defaults[a['name']] = d
            if R.launch_arg_kind(a) == 'bool':
                w = QtWidgets.QCheckBox()
                w.setChecked(d == 'true')
                w.stateChanged.connect(self._preview)
            else:
                w = QtWidgets.QLineEdit(d)
                w.textChanged.connect(self._preview)
            w.setToolTip(a['desc'])
            lab = QtWidgets.QLabel('%s <span style="color:#777">%s</span>' % (a['name'], html.escape(a['desc'][:110])))
            lab.setTextFormat(QtCore.Qt.RichText)
            lab.setToolTip(a['desc'])
            self.form.addRow(lab, w)
            self.arg_widgets[a['name']] = w
        self._preview()

    def changed_values(self):
        out = {}
        for k, w in self.arg_widgets.items():
            v = ('true' if w.isChecked() else 'false') if isinstance(w, QtWidgets.QCheckBox) else w.text()
            if v != self.defaults.get(k, ''):
                out[k] = v
        return out

    def _argv(self):
        if self.cur[0] == 'bench':
            v = {k: (w.text()) for k, w in self.arg_widgets.items()}
            return R.poc_bench_command(v.get('map', '1'), v.get('out', '/tmp/tuner_poc_bench'))
        spec = self.cur[1]
        lock = self.lock_edit.text().strip() if (spec.get('lock') and self.lock_chk.isChecked()) else None
        return R.launch_command(spec, self.changed_values(), lock)

    def _preview(self, *_):
        if self.cur is None:
            return
        try:
            self.cmd_lbl.setText('<span style="color:#555">command: </span><code>%s</code>' % html.escape(R.shell_quote(self._argv())))
        except Exception as e:      # noqa: BLE001
            self.cmd_lbl.setText(str(e))

    # ---- presets
    def _user_presets(self):
        try:
            with open(self.presets_file, 'r', encoding='utf-8') as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def apply_preset(self):
        name = self.preset.currentText()
        allp = dict(R.PRESETS)
        allp.update(self._user_presets())
        pv = allp.get(name, {})
        if self.cur[0] != 'launch' or self.cur[1]['id'] not in pv:
            QtWidgets.QMessageBox.information(self, 'Preset', 'The preset "%s" has nothing for "%s". Select the launch it belongs to (%s).' % (
                name, self.title.text(), ', '.join(R.LAUNCH_BY_ID[k]['title'] for k in pv if k in R.LAUNCH_BY_ID) or 'none'))
            return
        ok, skipped = R.apply_preset(pv[self.cur[1]['id']], set(self.arg_widgets))
        for k, v in ok.items():
            w = self.arg_widgets[k]
            if isinstance(w, QtWidgets.QCheckBox):
                w.setChecked(v == 'true')
            else:
                w.setText(v)
        if skipped:
            self.win.say('preset: the launch file has no argument %s (skipped)' % ', '.join(skipped))

    def save_preset(self):
        if self.cur[0] != 'launch':
            return
        name, ok = QtWidgets.QInputDialog.getText(self, 'Save preset', 'Name of the preset:')
        if not ok or not name.strip():
            return
        allp = self._user_presets()
        allp[name.strip()] = {self.cur[1]['id']: self.changed_values()}
        os.makedirs(os.path.dirname(self.presets_file), exist_ok=True)
        with open(self.presets_file, 'w', encoding='utf-8') as f:
            json.dump(allp, f, indent=1)
        self.select(self.list.currentRow())
        self.preset.setCurrentText(name.strip())

    # ---- start / stop
    def start_selected(self, confirm=True):
        live = set(self.win.live_paths)
        if self.cur[0] == 'bench':
            argv = self._argv()
            env = {'IGVC_TEST_DOMAIN': os.environ.get('ROS_DOMAIN_ID', '0')}
            return self._start('PoC bench map %s' % self.arg_widgets['map'].text(), argv, 'script', env, moves=False, confirm=confirm)
        spec = self.cur[1]
        dup = R.refuse_second_copy(spec['key_nodes'], live)
        if dup:
            QtWidgets.QMessageBox.warning(self, 'Already running', 'These nodes are already live on ROS_DOMAIN_ID %s: %s.\nStopping the other copy first avoids two copies of the stack '
                                          '(two planners, two /cmd_vel publishers). Nothing was started.' % (os.environ.get('ROS_DOMAIN_ID', '0'), ', '.join(dup)))
            return None
        return self._start(spec['title'], self._argv(), 'launch', {}, spec['moves'], confirm)

    def _start(self, title, argv, kind, env, moves, confirm=True):
        if moves and confirm and QtWidgets.QMessageBox.warning(
                self, 'This can drive the rover',
                'Starting "%s" can drive the motors.\n\nChecklist:\n  [ ] wheels off the ground, or a clear area around the rover\n  [ ] E-stop within reach\n'
                '  [ ] battery checked (voltage)\n\nE-stop state now: %s\n\nCommand:\n%s' % (title, self.win.estop_state_text(), R.shell_quote(argv)),
                QtWidgets.QMessageBox.Ok | QtWidgets.QMessageBox.Cancel) != QtWidgets.QMessageBox.Ok:
            return None
        mp = ManagedProcess(title, argv, kind, env_extra=env, log_file=R.log_path('start_' + title.split()[0].lower()), parent=self)
        self.win.registry.add(mp)
        pane = LogPane()
        mp.output.connect(pane.add)
        mp.finished.connect(lambda c, s: self._tick())
        self.procs.append((mp, pane, title))
        self.logs.addWidget(pane)
        self._refresh_table()
        if mp.start():
            self.table.selectRow(len(self.procs) - 1)
        self._tick()
        return mp

    def stop_selected(self):
        r = self.table.currentRow()
        if 0 <= r < len(self.procs):
            self.procs[r][0].stop()

    def _show_log(self):
        r = self.table.currentRow()
        if 0 <= r < len(self.procs):
            self.logs.setCurrentWidget(self.procs[r][1])

    def _refresh_table(self):
        self.table.setRowCount(len(self.procs))
        for i, (mp, pane, title) in enumerate(self.procs):
            for c in range(4):
                if self.table.item(i, c) is None:
                    self.table.setItem(i, c, QtWidgets.QTableWidgetItem(''))
            self.table.item(i, 0).setText(title)

    def _tick(self):
        e = self.win.hub.last('/estop')
        self.estop.setText('E-stop on /estop: %s' % ('<b style="color:#c62828">LATCHED</b>' if (e is not None and e.data) else ('clear' if e is not None else 'no /estop message seen yet')))
        self.estop.setTextFormat(QtCore.Qt.RichText)
        for i, (mp, pane, title) in enumerate(self.procs):
            if i >= self.table.rowCount():
                break
            if mp.alive() or mp.code is None:
                st, col = ('stopping' if mp.stopped else 'running'), ('#ef8f00' if mp.stopped else '#2e7d32')
            else:
                st, col = R.exit_text(mp.code, mp.stopped)
            it = self.table.item(i, 1)
            it.setText(st)
            it.setForeground(QtGui.QColor(col))
            self.table.item(i, 2).setText(str(mp.pid or ''))
            self.table.item(i, 3).setText('%.0f s' % mp.elapsed() if mp.alive() else '')

    # ---- single nodes
    def start_node(self, node):
        if node in self.node_procs and self.node_procs[node].alive():
            self.win.say('%s was already started here' % node)
            return None
        if node in self.win.live_paths and node not in self.node_procs:
            QtWidgets.QMessageBox.warning(self, 'Already running', '%s is live on this domain (started elsewhere). Stop that copy first; the GUI only controls what it started.' % node)
            return None
        values = {}
        for b in self.win.boxes.get(node, []):
            for r in b.rows:
                if r.p.kind in ('float', 'int', 'bool', 'str', 'choice'):
                    values[r.p.name] = r.editor_value()
        path = R.write_params_file(node, values)
        mp = self._start('node ' + node, R.node_command(node, path), 'launch', {}, False)
        if mp is not None:
            self.node_procs[node] = mp
        return mp
