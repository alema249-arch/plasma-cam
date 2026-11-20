import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import matplotlib
import matplotlib.patches as mpatches
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import os
import threading
import queue
import time
import re
import math
import serial
import serial.tools.list_ports
from tkinterdnd2 import DND_FILES, TkinterDnD

matplotlib.rcParams['font.family'] = ['Yu Gothic', 'MS Gothic', 'Meiryo', 'sans-serif']

from dxf_reader import read_dxf, Segment, arc_to_points
from gcode_generator import generate_gcode, generate_from_plan
from kerf_offset import compute_offset_points, compute_path_types
import settings_manager

MACHINE_W = 1200
MACHINE_H = 800
COLORS = ['#2196F3', '#4CAF50', '#FF5722', '#9C27B0', '#FF9800']

# アプリのバージョン。機能追加のたびにここを上げる（タイトルバーに表示される）
APP_VERSION = 'v1.0'


class PlasmaCamApp:
    def __init__(self, root):
        self.root = root
        self.root.title(f'Plasma CAM {APP_VERSION} - GRBL')
        self.root.geometry('1500x900')
        self._layout_file = os.path.join(
            os.path.dirname(__file__), 'layouts.json')
        self._layouts = self._load_layout_file()

        # dxf_entries: list of {'name', 'paths', 'offset_x', 'offset_y'}
        self.dxf_entries = []
        self._all_artists = []   # list of dicts per (entry, path)
        self._legend_text = None

        self.ser = None
        self.streaming = False
        self.polling = False
        self.torch_x = 0.0
        self.torch_y = 0.0
        self.torch_z = 0.0
        self.height_map_points = []  # 不陸補正用の測定点 [(機械X, 機械Y, 機械Z), ...]
        # 測定点が無いときは補正の行が入らないので、既定ONでも他の動作に影響しない
        self.height_map_enabled = tk.BooleanVar(value=True)
        self.serial_lock = threading.Lock()
        self._tx_queue = queue.Queue()   # GUIスレッドはここに積むだけ
        self._grbl_settings = {}         # 直近に読んだGRBL設定 {'0':'10', ...}
        self._settings_capture = False   # True中は $N=値 行をログに出さず溜めるだけ
        self._dump_lines = []            # $$の表示用に溜めた (番号, 行)。番号順に並べて出す
        self._dump_lock = threading.Lock()
        self.cut_from_current_pos = tk.BooleanVar(value=True)   # 現在位置を起点に切断（既定ON）
        self.cut_origin_corner = tk.StringVar(value='右上')      # 起点にする図形の角

        # drag state
        self._drag_mode = None
        self._drag_start_px = None
        self._drag_transform = None
        self._drag_xlim = None
        self._drag_ylim = None
        self._drag_offset_start = None
        self._drag_entry_idx = None

        # 設定ファイルからロード
        self._saved_settings, self._thickness_speeds = settings_manager.load()

        self._build_menu()
        self._build_ui()
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)

        # ウィンドウへのDXFドラッグ&ドロップに対応
        self.root.drop_target_register(DND_FILES)
        self.root.dnd_bind('<<Drop>>', self._on_drop_files)

    # ------------------------------------------------------------------ scroll tab helper
    def _make_scroll_tab(self, notebook, label):
        """スクロール可能なタブを作成し、内側フレームを返す"""
        outer = ttk.Frame(notebook)
        notebook.add(outer, text=label)

        canvas = tk.Canvas(outer, borderwidth=0, highlightthickness=0)
        scrollbar = ttk.Scrollbar(outer, orient=tk.VERTICAL, command=canvas.yview)
        canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        inner = ttk.Frame(canvas)
        win_id = canvas.create_window((0, 0), window=inner, anchor='nw')

        def on_frame_configure(e):
            canvas.configure(scrollregion=canvas.bbox('all'))

        def on_canvas_configure(e):
            canvas.itemconfig(win_id, width=e.width)

        def on_mousewheel(e):
            canvas.yview_scroll(int(-1 * (e.delta / 120)), 'units')

        inner.bind('<Configure>', on_frame_configure)
        canvas.bind('<Configure>', on_canvas_configure)
        canvas.bind('<Enter>', lambda e: canvas.bind_all('<MouseWheel>', on_mousewheel))
        canvas.bind('<Leave>', lambda e: canvas.unbind_all('<MouseWheel>'))

        return inner

    # ------------------------------------------------------------------ menu
    def _build_menu(self):
        mb = tk.Menu(self.root)
        fm = tk.Menu(mb, tearoff=0)
        fm.add_command(label='DXFを追加', command=self.open_dxf)
        fm.add_command(label='Gコードを保存', command=self.save_gcode)
        fm.add_separator()
        fm.add_command(label='終了', command=self._on_close)
        mb.add_cascade(label='ファイル', menu=fm)

        # レイアウトメニュー
        lm = tk.Menu(mb, tearoff=0)
        lm.add_command(label='現在のレイアウトを保存...', command=self._save_layout_as)
        lm.add_command(label='デフォルトに戻す',          command=self._apply_default_layout)
        lm.add_separator()
        self._layout_menu = lm
        self._rebuild_layout_menu()
        mb.add_cascade(label='レイアウト', menu=lm)

        self.root.config(menu=mb)

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        """
        レイアウト:
        [ キャンバス ] [ 設定 ] [ 機械制御 ] [ コマンド入力 ]
        [   (大)    ] [      ] [          ] [ コンソール表示]
        """
        h_pane = tk.PanedWindow(self.root, orient=tk.HORIZONTAL,
                                sashwidth=5, sashrelief='raised', bg='#aaa')
        h_pane.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        # ── 列1: キャンバス ──────────────────────────────
        cf = ttk.LabelFrame(h_pane, text='マシンビュー')
        h_pane.add(cf, minsize=380, stretch='always')

        self._build_dxf_file_panel(cf)

        # キャンバス上部ツールバー
        canvas_tb = tk.Frame(cf, bg='#f0f0f0')
        canvas_tb.pack(fill=tk.X)
        self._goto_mode = tk.BooleanVar(value=False)
        self._goto_btn = tk.Checkbutton(
            canvas_tb, text='🎯 クリックで移動',
            variable=self._goto_mode,
            indicatoron=False,
            selectcolor='#ffcc00',
            bg='#e0e0e0', activebackground='#ffcc00',
            font=('Yu Gothic UI', 9, 'bold'),
            relief='raised', padx=8, pady=3,
            cursor='hand2',
            command=self._on_goto_mode_toggle)
        self._goto_btn.pack(side=tk.LEFT, padx=6, pady=3)
        self._goto_pos_label = tk.Label(
            canvas_tb, text='', bg='#f0f0f0',
            fg='#333', font=('Consolas', 9))
        self._goto_pos_label.pack(side=tk.LEFT, padx=8)

        self.fig = Figure(figsize=(8, 7))
        self.ax = self.fig.add_subplot(111)
        self.fig.subplots_adjust(bottom=0.04, top=0.96, left=0.08, right=0.98)
        self.canvas_widget = FigureCanvasTkAgg(self.fig, master=cf)
        self.canvas_widget.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        ttk.Label(cf, text='左ドラッグ:DXF移動  右ドラッグ:視点  ホイール:ズーム  🎯ONでクリック移動',
                  foreground='#666', font=('', 8)).pack(pady=1)
        self._init_canvas()
        self._connect_canvas_events()

        # ── 列2: 設定（スクロール対応） ───────────────────────
        col2 = ttk.LabelFrame(h_pane, text='⚙ 設定')
        h_pane.add(col2, minsize=200, stretch='never')

        _cv2  = tk.Canvas(col2, borderwidth=0, highlightthickness=0)
        _sb2  = ttk.Scrollbar(col2, orient=tk.VERTICAL, command=_cv2.yview)
        _cv2.configure(yscrollcommand=_sb2.set)
        _sb2.pack(side=tk.RIGHT, fill=tk.Y)
        _cv2.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        t1 = ttk.Frame(_cv2)
        _wid2 = _cv2.create_window((0, 0), window=t1, anchor='nw')

        def _cfg2(e): _cv2.configure(scrollregion=_cv2.bbox('all'))
        def _cw2(e):  _cv2.itemconfig(_wid2, width=e.width)
        def _mw2(e):  _cv2.yview_scroll(int(-1*(e.delta/120)), 'units')
        t1.bind('<Configure>', _cfg2)
        _cv2.bind('<Configure>', _cw2)
        _cv2.bind('<Enter>', lambda e: _cv2.bind_all('<MouseWheel>', _mw2))
        _cv2.bind('<Leave>', lambda e: _cv2.unbind_all('<MouseWheel>'))

        # ── 列3: 機械制御（スクロール対応） ─────────────────
        col3 = ttk.LabelFrame(h_pane, text='🎮 機械制御')
        h_pane.add(col3, minsize=200, stretch='never')

        _cv3  = tk.Canvas(col3, borderwidth=0, highlightthickness=0)
        _sb3  = ttk.Scrollbar(col3, orient=tk.VERTICAL, command=_cv3.yview)
        _cv3.configure(yscrollcommand=_sb3.set)
        _sb3.pack(side=tk.RIGHT, fill=tk.Y)
        _cv3.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        t2 = ttk.Frame(_cv3)   # _build_control_tab に渡す
        _wid3 = _cv3.create_window((0, 0), window=t2, anchor='nw')

        def _cfg3(e): _cv3.configure(scrollregion=_cv3.bbox('all'))
        def _cw3(e):  _cv3.itemconfig(_wid3, width=e.width)
        def _mw3(e):  _cv3.yview_scroll(int(-1*(e.delta/120)), 'units')
        t2.bind('<Configure>', _cfg3)
        _cv3.bind('<Configure>', _cw3)
        _cv3.bind('<Enter>', lambda e: _cv3.bind_all('<MouseWheel>', _mw3))
        _cv3.bind('<Leave>', lambda e: _cv3.unbind_all('<MouseWheel>'))

        # ── 列4: コマンド入力 + コンソール (縦2分割) ─────
        col4 = tk.PanedWindow(h_pane, orient=tk.VERTICAL,
                              sashwidth=5, sashrelief='raised', bg='#aaa')
        h_pane.add(col4, minsize=220, stretch='never')

        # 上: コマンド入力
        cmd_frm = ttk.LabelFrame(col4, text='⌨ GRBLコマンド入力')
        col4.add(cmd_frm, minsize=80, stretch='never')

        self.manual_cmd = tk.StringVar()
        self._cmd_hist = []
        self._cmd_hist_idx = 0

        in_row = ttk.Frame(cmd_frm)
        in_row.pack(fill=tk.X, padx=4, pady=(4, 2))
        ttk.Label(in_row, text='>>>',
                  font=('Consolas', 10, 'bold'),
                  foreground='#2255cc').pack(side=tk.LEFT, padx=(0, 3))
        cmd_entry = ttk.Entry(in_row, textvariable=self.manual_cmd,
                              font=('Consolas', 10))
        cmd_entry.pack(side=tk.LEFT, fill=tk.X, expand=True)
        cmd_entry.bind('<Return>', lambda e: self._send_manual_cmd())
        cmd_entry.bind('<Up>',     lambda e: self._cmd_history(-1))
        cmd_entry.bind('<Down>',   lambda e: self._cmd_history(1))

        def _on_paste(e):
            try:
                text = self.root.clipboard_get()
            except tk.TclError:
                return
            lines = [l.strip() for l in text.replace('\r', '\n').split('\n') if l.strip()]
            if len(lines) <= 1:
                return  # 1行なら通常のペーストに任せる
            self.manual_cmd.set('\n'.join(lines))
            self.root.after(10, self._send_manual_cmd)
            return 'break'  # デフォルトのペースト動作をキャンセル

        cmd_entry.bind('<<Paste>>', _on_paste)

        btn_row = ttk.Frame(cmd_frm)
        btn_row.pack(fill=tk.X, padx=4, pady=(0, 4))
        ttk.Button(btn_row, text='送信',
                   command=self._send_manual_cmd).pack(side=tk.LEFT, padx=(0, 6))
        for lbl, cmd in [('$X', '$X'), ('?', '?'), ('$$', '$$'), ('$H', '$H')]:
            ttk.Button(btn_row, text=lbl, width=4,
                       command=lambda c=cmd: self._quick_cmd(c)
                       ).pack(side=tk.LEFT, padx=1)

        # 下: コンソール表示
        con_frm = tk.Frame(col4, bg='#0a0a0a')
        col4.add(con_frm, minsize=120, stretch='always')

        con_top = tk.Frame(con_frm, bg='#1a1a2e', height=22)
        con_top.pack(fill=tk.X)
        con_top.pack_propagate(False)
        tk.Label(con_top, text='📟 コンソール表示',
                 bg='#1a1a2e', fg='#88ccff',
                 font=('Yu Gothic UI', 9, 'bold')).pack(side=tk.LEFT, padx=6)
        tk.Button(con_top, text='クリア', bg='#2a2a4e', fg='#ccc',
                  relief='flat', font=('', 8), cursor='hand2',
                  command=self._clear_console).pack(side=tk.RIGHT, padx=4)

        log_f = tk.Frame(con_frm, bg='#0a0a0a')
        log_f.pack(fill=tk.BOTH, expand=True)
        con_sb = tk.Scrollbar(log_f)
        self.console = tk.Text(log_f, bg='#0a0a0a', fg='#00ff88',
                               font=('Consolas', 9), wrap='word',
                               insertbackground='white', state=tk.DISABLED,
                               yscrollcommand=con_sb.set, bd=0)
        con_sb.config(command=self.console.yview)
        con_sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.console.pack(fill=tk.BOTH, expand=True, padx=2, pady=2)
        # DISABLED状態でもテキスト選択・コピー・ペーストを可能にする
        self.console.bind('<Control-c>', lambda e: self.console.event_generate('<<Copy>>'))
        self.console.bind('<Control-a>', lambda e: (
            self.console.tag_add(tk.SEL, '1.0', tk.END),
            self.console.mark_set(tk.INSERT, '1.0'),
            self.console.see(tk.INSERT), 'break'))
        self.console.bind('<Button-1>', lambda e: self.console.focus_set())
        # Ctrl+V でクリップボードのテキストをコマンド入力欄に転送して送信
        def _console_paste(e=None):
            try:
                text = self.root.clipboard_get()
            except tk.TclError:
                return 'break'
            self.manual_cmd.set(text.strip())
            self.root.after(10, self._send_manual_cmd)
            return 'break'
        self.console.bind('<Control-v>', _console_paste)

        # 右クリックコンテキストメニュー
        ctx_menu = tk.Menu(self.console, tearoff=0)
        ctx_menu.add_command(label='コピー',     command=lambda: self.console.event_generate('<<Copy>>'))
        ctx_menu.add_command(label='全選択',     command=lambda: (
            self.console.tag_add(tk.SEL, '1.0', tk.END),
            self.console.mark_set(tk.INSERT, '1.0')))
        ctx_menu.add_separator()
        ctx_menu.add_command(label='貼り付けて送信', command=_console_paste)
        def _show_ctx(e):
            self.console.focus_set()
            ctx_menu.tk_popup(e.x_root, e.y_root)
        self.console.bind('<Button-3>', _show_ctx)

        # PanedWindow への参照を保持（レイアウト保存用）
        self._h_pane = h_pane
        self._col4   = col4

        # 起動時にレイアウトを適用
        def _init_sash(e=None):
            w = self.root.winfo_width()
            h = self.root.winfo_height()
            if w < 600:
                return
            saved = self._layouts.get('__last__')
            if saved:
                self._apply_layout_dict(saved)
            else:
                self._apply_default_layout()
            self.root.state('zoomed')   # 起動時は最大化
            self.root.unbind('<Map>')
        self.root.bind('<Map>', _init_sash)

        self._build_settings_tab(t1)
        self._build_control_tab(t2)

        # 停止ショートカットキー（Del / Esc）
        self.root.bind('<Delete>', lambda e: self._soft_reset())
        self.root.bind('<Escape>', lambda e: self._soft_reset())

    # ------------------------------------------------------------------ DXF file panel (machine view)
    def _build_dxf_file_panel(self, parent):
        ff = ttk.LabelFrame(parent, text='DXFファイル')
        ff.pack(fill=tk.X, padx=4, pady=(0, 2))

        list_frame = ttk.Frame(ff)
        list_frame.pack(fill=tk.X, padx=5, pady=(1, 0))
        self.file_listbox = tk.Listbox(list_frame, height=2, selectmode=tk.SINGLE, font=('', 9))
        sb = ttk.Scrollbar(list_frame, orient=tk.VERTICAL, command=self.file_listbox.yview)
        self.file_listbox.config(yscrollcommand=sb.set)
        self.file_listbox.pack(side=tk.LEFT, fill=tk.X, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.file_listbox.bind('<<ListboxSelect>>', self._on_file_select)

        btn_row = ttk.Frame(ff)
        btn_row.pack(fill=tk.X, padx=5, pady=1)
        ttk.Button(btn_row, text='DXF追加', command=self.open_dxf).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0,2))
        ttk.Button(btn_row, text='削除',    command=self._delete_selected_file).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2,0))

        self.info_label = ttk.Label(ff, text='未選択', font=('', 8))
        self.info_label.pack(padx=5, pady=(0,1))

    # ------------------------------------------------------------------ canvas
    def _init_canvas(self):
        self.ax.clear()
        self.ax.set_aspect('equal')
        self.ax.grid(True, alpha=0.3)

        rect = mpatches.Rectangle(
            (0, 0), MACHINE_W, MACHINE_H,
            linewidth=2, edgecolor='#607D8B', facecolor='#FAFAFA',
            linestyle='--', zorder=0
        )
        self.ax.add_patch(rect)
        self.ax.text(MACHINE_W / 2, MACHINE_H + 20,
                     f'マシンサイズ  {MACHINE_W} × {MACHINE_H} mm',
                     ha='center', fontsize=9, color='#607D8B')

        for x, y, label in [(0, 0, '(0,0)'), (MACHINE_W, 0, f'({MACHINE_W},0)'),
                             (0, MACHINE_H, f'(0,{MACHINE_H})'),
                             (MACHINE_W, MACHINE_H, f'({MACHINE_W},{MACHINE_H})')]:
            self.ax.text(x, y, label, fontsize=7, color='#90A4AE',
                         ha='center', va='center')

        self.torch_cross, = self.ax.plot([0], [0], 'r+',
                                         markersize=22, markeredgewidth=2.5, zorder=10)
        self.torch_dot, = self.ax.plot([0], [0], 'ro', markersize=7, zorder=11)

        self.ax.set_xlim(-80, MACHINE_W + 80)
        self.ax.set_ylim(-60, MACHINE_H + 60)
        self.ax.set_title(f'マシン: {MACHINE_W} × {MACHINE_H} mm  |  トーチ: (0.000, 0.000)')
        self.canvas_widget.draw()

    def _connect_canvas_events(self):
        cw = self.canvas_widget
        cw.mpl_connect('scroll_event',         self._on_scroll)
        cw.mpl_connect('button_press_event',   self._on_press)
        cw.mpl_connect('button_release_event', self._on_release)
        cw.mpl_connect('motion_notify_event',  self._on_motion)

    def _on_scroll(self, event):
        if event.inaxes != self.ax or event.xdata is None:
            return
        factor = 0.8 if event.button == 'up' else 1.25
        cx, cy = event.xdata, event.ydata
        self.ax.set_xlim([cx + (x - cx) * factor for x in self.ax.get_xlim()])
        self.ax.set_ylim([cy + (y - cy) * factor for y in self.ax.get_ylim()])
        self.canvas_widget.draw_idle()

    def _on_goto_mode_toggle(self):
        if self._goto_mode.get():
            self._goto_btn.config(relief='sunken', bg='#ffcc00')
            self._goto_pos_label.config(text='キャンバスをクリックして移動先を指定')
        else:
            self._goto_btn.config(relief='raised', bg='#e0e0e0')
            self._goto_pos_label.config(text='')

    def _on_press(self, event):
        if event.inaxes != self.ax:
            return

        # 🎯 移動モードON かつ 左クリック → その座標へ移動
        if self._goto_mode.get() and event.button == 1:
            x = round(event.xdata, 3)
            y = round(event.ydata, 3)
            self._goto_pos_label.config(
                text=f'→ X={x:.3f}  Y={y:.3f}')
            if self.ser and self.ser.is_open:
                self._send_serial(f'G0 X{x:.3f} Y{y:.3f}')
            else:
                self._goto_pos_label.config(
                    text=f'⚠ 未接続  X={x:.3f}  Y={y:.3f}')
            return

        self._drag_start_px = (event.x, event.y)
        self._drag_transform = self.ax.transData.inverted().frozen()
        if event.button == 1:
            self._drag_mode = 'dxf'
            idx = self._selected_entry_idx()
            if idx is not None:
                e = self.dxf_entries[idx]
                self._drag_offset_start = (e['offset_x'], e['offset_y'])
                self._drag_entry_idx = idx
            else:
                self._drag_offset_start = (0.0, 0.0)
                self._drag_entry_idx = None
        elif event.button == 3:
            self._drag_mode = 'pan'
            self._drag_xlim = list(self.ax.get_xlim())
            self._drag_ylim = list(self.ax.get_ylim())

    def _on_release(self, event):
        self._drag_mode = None
        self._drag_start_px = None

    def _on_motion(self, event):
        if self._drag_mode is None or self._drag_start_px is None:
            return
        dpx = event.x - self._drag_start_px[0]
        dpy = event.y - self._drag_start_px[1]
        p0 = self._drag_transform.transform([0, 0])
        p1 = self._drag_transform.transform([dpx, dpy])
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]

        if self._drag_mode == 'dxf' and self._drag_entry_idx is not None:
            ox = self._drag_offset_start[0] + dx
            oy = self._drag_offset_start[1] + dy
            e = self.dxf_entries[self._drag_entry_idx]
            e['offset_x'] = ox
            e['offset_y'] = oy
            self._update_entry_display(self._drag_entry_idx)
        elif self._drag_mode == 'pan':
            self.ax.set_xlim([v - dx for v in self._drag_xlim])
            self.ax.set_ylim([v - dy for v in self._drag_ylim])
            self.canvas_widget.draw_idle()

    def _update_entry_display(self, entry_idx):
        """Fast redraw for a single entry during drag (optimized with blit)."""
        if entry_idx >= len(self.dxf_entries):
            return
        e = self.dxf_entries[entry_idx]
        ox, oy = e['offset_x'], e['offset_y']

        # キャッシュされたアーティストのみ更新
        changed_artists = []
        for art in self._all_artists:
            if art['entry_idx'] != entry_idx or art['line'] is None:
                continue
            pts = art['path'].get_display_points()
            if not pts:
                continue
            xs = [p[0] + ox for p in pts]
            ys = [p[1] + oy for p in pts]
            art['line'].set_xdata(xs)
            art['line'].set_ydata(ys)
            changed_artists.append(art['line'])

            off_pts = art['offset_pts']
            if art['offset_line'] is not None and off_pts:
                oxs = [p[0] + ox for p in off_pts]
                oys = [p[1] + oy for p in off_pts]
                art['offset_line'].set_xdata(oxs)
                art['offset_line'].set_ydata(oys)
                changed_artists.append(art['offset_line'])
                sx, sy = oxs[0], oys[0]
            else:
                sx, sy = xs[0] if xs else 0, ys[0] if ys else 0

            art['marker'].set_xdata([sx])
            art['marker'].set_ydata([sy])
            changed_artists.append(art['marker'])
            if art['label'] is not None:
                art['label'].set_position((sx, sy))
                changed_artists.append(art['label'])

        # 起点マーク(★)と外枠もドラッグに追従させる
        self._update_origin_artists()

        if changed_artists:
            self.canvas_widget.draw_idle()

    def _update_origin_artists(self):
        """起点マーク(★)と外枠を、今の配置に合わせて動かす（ドラッグ中の追従用）。
        フル再描画(_draw_paths)せずに既存アーティストの座標だけ更新する。"""
        arts = getattr(self, '_origin_artists', [])
        if len(arts) != 3:
            return
        if not (self.cut_from_current_pos.get() and self.dxf_entries):
            return
        try:
            margin = float(self.lead_in_length.get())
        except (ValueError, AttributeError):
            margin = 0.0
        b = self._layout_bounds(margin)
        origin = self._cut_origin_point()
        if b is None or origin is None:
            return
        xmin, ymin, xmax, ymax = b
        rect, star, txt = arts
        rect.set_xdata([xmin, xmax, xmax, xmin, xmin])
        rect.set_ydata([ymin, ymin, ymax, ymax, ymin])
        star.set_xdata([origin[0]])
        star.set_ydata([origin[1]])
        txt.xy = (origin[0], origin[1])

    def _balanced_limits(self, xmin, xmax, ymin, ymax,
                          pad_frac=0.6, min_pad=30, min_aspect=1.0):
        """余白込みのxlim/ylimを計算する。
        縦横比が偏平（横に細長い/縦に細長い）図形でも、表示枠の縦横比が
        min_aspect を下回らないよう余白を足し、見えにくくなるのを防ぐ
        （アスペクト比固定のため、偏平な枠はキャンバス内で極端に薄く描画されてしまう）。
        """
        w = xmax - xmin
        h = ymax - ymin
        padx = max(w * pad_frac, min_pad)
        pady = max(h * pad_frac, min_pad)
        total_w = w + 2 * padx
        total_h = h + 2 * pady
        if total_h < total_w * min_aspect:
            pady = (total_w * min_aspect - h) / 2
        elif total_w < total_h * min_aspect:
            padx = (total_h * min_aspect - w) / 2
        return xmin - padx, xmax + padx, ymin - pady, ymax + pady

    def highlight_path(self, entry, path_idx):
        """指定パスをハイライト表示してキャンバスを中央寄せ"""
        if entry is None or path_idx is None:
            return
        ox = entry.get('offset_x', 0.0)
        oy = entry.get('offset_y', 0.0)
        path = entry['paths'][path_idx]
        pts  = path.get_display_points()
        if not pts:
            return

        xs = [p[0] + ox for p in pts]
        ys = [p[1] + oy for p in pts]

        # 既存ハイライトを消す
        if hasattr(self, '_highlight_artist') and self._highlight_artist:
            try:
                self._highlight_artist.remove()
            except Exception:
                pass
            self._highlight_artist = None
        if hasattr(self, '_highlight_bbox') and self._highlight_bbox:
            try:
                self._highlight_bbox.remove()
            except Exception:
                pass
            self._highlight_bbox = None

        # ハイライト線（黄色・太め）
        hl, = self.ax.plot(xs, ys,
                           color='#ffff00', linewidth=3.5,
                           alpha=0.9, zorder=10, linestyle='-')
        self._highlight_artist = hl

        # 開始点マーカー
        bx, = self.ax.plot([xs[0]], [ys[0]], 'o',
                           color='#ff4444', markersize=10, zorder=11)
        self._highlight_bbox = bx

        # キャンバスをそのパスに中央寄せ（ズーム付き）
        xmin, xmax = min(xs), max(xs)
        ymin, ymax = min(ys), max(ys)
        x0, x1, y0, y1 = self._balanced_limits(xmin, xmax, ymin, ymax)
        self.ax.set_xlim(x0, x1)
        self.ax.set_ylim(y0, y1)

        self.canvas_widget.draw_idle()

    def clear_highlight(self):
        for attr in ('_highlight_artist', '_highlight_bbox'):
            artist = getattr(self, attr, None)
            if artist:
                try:
                    artist.remove()
                except Exception:
                    pass
                setattr(self, attr, None)
        self.canvas_widget.draw_idle()

    def _draw_paths(self):
        for art in self._all_artists:
            for key in ('line', 'offset_line', 'marker', 'label'):
                a = art.get(key)
                if a is not None:
                    try:
                        a.remove()
                    except Exception:
                        pass
        self._all_artists = []

        if self._legend_text is not None:
            try:
                self._legend_text.remove()
            except Exception:
                pass
            self._legend_text = None

        if not hasattr(self, 'torch_cross'):
            self._init_canvas()

        try:
            kerf = float(self.kerf_width.get())
        except (ValueError, AttributeError):
            kerf = 0.0

        multi = len(self.dxf_entries) > 1
        legend_lines = ['切断順  (●開始点)']
        path_global_idx = 0

        for entry_idx, entry in enumerate(self.dxf_entries):
            ox, oy = entry['offset_x'], entry['offset_y']
            paths = entry['paths']
            # キャッシュを使用（なければ計算して保存）
            inner_flags = entry.get('path_types') or compute_path_types(paths)

            # 内側(穴)→外側 の順に並べ替え（Gコード生成と順番を合わせる）
            order = sorted(range(len(paths)),
                           key=lambda idx: (0 if inner_flags[idx] else 1))
            paths_sorted = [paths[idx]       for idx in order]
            flags_sorted = [inner_flags[idx] for idx in order]

            for j, path in enumerate(paths_sorted):
                pts = path.get_display_points()
                is_inner = flags_sorted[j]
                ptype = '内側(穴)' if is_inner else ('外側' if path.closed else '開路')
                color = COLORS[path_global_idx % len(COLORS)]

                off_pts = None
                if kerf > 0 and path.closed:
                    off_pts = compute_offset_points(path, kerf, is_inner=is_inner)

                prefix = f'[{entry["name"][:10]}] ' if multi else ''
                legend_lines.append(f'  {path_global_idx + 1}: {prefix}{ptype}')

                art = {
                    'entry_idx': entry_idx,
                    'path': path,
                    'offset_pts': off_pts,
                    'line': None, 'offset_line': None,
                    'marker': None, 'label': None,
                }

                if pts:
                    xs = [p[0] + ox for p in pts]
                    ys = [p[1] + oy for p in pts]

                    if off_pts:
                        line, = self.ax.plot(xs, ys, color=color, linewidth=1.0,
                                             linestyle='--', alpha=0.45, zorder=2)
                        oxs = [p[0] + ox for p in off_pts]
                        oys = [p[1] + oy for p in off_pts]
                        off_line, = self.ax.plot(oxs, oys, color=color, linewidth=1.8, zorder=3)
                        sx, sy = oxs[0], oys[0]
                    else:
                        line, = self.ax.plot(xs, ys, color=color, linewidth=1.5, zorder=2)
                        off_line = None
                        sx, sy = xs[0], ys[0]

                    marker, = self.ax.plot(sx, sy, 'o', color=color, markersize=8, zorder=4)
                    lbl = self.ax.annotate(
                        f' {path_global_idx + 1}',
                        xy=(sx, sy),
                        fontsize=9, fontweight='bold', color=color, zorder=5,
                        annotation_clip=False,
                    )
                    art.update(line=line, offset_line=off_line, marker=marker, label=lbl)

                self._all_artists.append(art)
                path_global_idx += 1

        self._legend_text = self.ax.text(
            0.01, 0.99, '\n'.join(legend_lines),
            transform=self.ax.transAxes,
            fontsize=8, verticalalignment='top',
            bbox=dict(boxstyle='round,pad=0.4', facecolor='white', alpha=0.85)
        )
        # 「現在位置を起点」ON時: 外接矩形と基準点(★)をプレビュー表示する。
        # 鉄板のどこに置けば収まるかを一目で確認できるようにする。
        for a in getattr(self, '_origin_artists', []):
            try:
                a.remove()
            except Exception:
                pass
        self._origin_artists = []
        if self.cut_from_current_pos.get() and self.dxf_entries:
            try:
                margin = float(self.lead_in_length.get())
            except (ValueError, AttributeError):
                margin = 0.0
            b = self._layout_bounds(margin)
            origin = self._cut_origin_point()
            if b is not None and origin is not None:
                xmin, ymin, xmax, ymax = b
                rect, = self.ax.plot(
                    [xmin, xmax, xmax, xmin, xmin],
                    [ymin, ymin, ymax, ymax, ymin],
                    color='#00A000', linewidth=1.2, linestyle=':',
                    zorder=1, alpha=0.85)
                ox0, oy0 = origin
                star, = self.ax.plot(
                    ox0, oy0, marker='*', color='#00A000', markersize=18,
                    markeredgecolor='black', markeredgewidth=0.6, zorder=6)
                txt = self.ax.annotate(
                    '起点', xy=(ox0, oy0), xytext=(6, 6),
                    textcoords='offset points', fontsize=9, fontweight='bold',
                    color='#00A000', zorder=6, annotation_clip=False)
                self._origin_artists = [rect, star, txt]

        n_files = len(self.dxf_entries)
        self.ax.set_title(
            f'{n_files}ファイル  {path_global_idx}パス  |  '
            f'マシン: {MACHINE_W} × {MACHINE_H} mm'
        )
        self.canvas_widget.draw()

    def _fit_view(self):
        """全パスが収まるようにビューをフィット"""
        if not self.dxf_entries:
            self._reset_view()
            return
        all_xs, all_ys = [], []
        for entry in self.dxf_entries:
            ox, oy = entry['offset_x'], entry['offset_y']
            for path in entry['paths']:
                for p in path.get_display_points():
                    all_xs.append(p[0] + ox)
                    all_ys.append(p[1] + oy)
        if not all_xs:
            self._reset_view()
            return
        xmin, xmax = min(all_xs), max(all_xs)
        ymin, ymax = min(all_ys), max(all_ys)
        x0, x1, y0, y1 = self._balanced_limits(
            xmin, xmax, ymin, ymax, pad_frac=0.15, min_aspect=0.7)
        self.ax.set_xlim(x0, x1)
        self.ax.set_ylim(y0, y1)
        self.canvas_widget.draw_idle()

    def _reset_view(self):
        """マシン全体が見えるデフォルトビューに戻す"""
        self.ax.set_xlim(-80, MACHINE_W + 80)
        self.ax.set_ylim(-60, MACHINE_H + 60)
        self.canvas_widget.draw_idle()

    def _update_torch_display(self, x, y, z=None):
        # 数値のパネル表示は廃止（キャンバス上のタイトルと十字マーカーで見える）
        self.torch_cross.set_data([x], [y])
        self.torch_dot.set_data([x], [y])
        z_str = f'  Z={z:.3f}' if z is not None else ''
        # 表示ラベルのみX/Yを入れ替え（十字マーカーの位置・実際の送信座標は不変）
        self.ax.set_title(
            f'トーチ位置: X={y:.3f}  Y={x:.3f}{z_str} mm  |  '
            f'マシン: {MACHINE_W} × {MACHINE_H} mm'
        )
        self.canvas_widget.draw_idle()

    # ------------------------------------------------------------------ settings tab
    def _build_settings_tab(self, parent):
        def g(p, label, var, r, c):
            ttk.Label(p, text=label, font=('', 8)).grid(row=r, column=c*2,   sticky='e', padx=(3,1), pady=(0,1))
            ttk.Entry(p, textvariable=var, width=6).grid(row=r, column=c*2+1, sticky='w', padx=(0,3), pady=(0,1))

        # ---- プラズマ設定 (2列グリッド) ----
        sf = ttk.LabelFrame(parent, text='プラズマ設定')
        sf.pack(fill=tk.X, padx=5, pady=(2, 1))

        s = self._saved_settings
        self.feed_rate        = tk.StringVar(value=s.get('feed_rate',        '3000'))
        self.kerf_width       = tk.StringVar(value=s.get('kerf_width',       '1.5'))
        self.lead_in_length   = tk.StringVar(value=s.get('lead_in_length',   '5.0'))
        self.lead_out_length  = tk.StringVar(value=s.get('lead_out_length',  '3.0'))
        self.pierce_delay     = tk.StringVar(value=s.get('pierce_delay',     '0.5'))
        self.post_cut_delay   = tk.StringVar(value=s.get('post_cut_delay',   '0.0'))
        self.pierce_z_height  = tk.StringVar(value=s.get('pierce_z_height',  '0.5'))
        self.cut_z_height     = tk.StringVar(value=s.get('cut_z_height',     '1.5'))
        self.home_z_clearance = tk.StringVar(value=s.get('home_z_clearance', '10.0'))
        self.cool_total_sec_var = tk.StringVar(value=s.get('cool_total_sec', '3.0'))
        self.first_fire_sec     = tk.StringVar(value=s.get('first_fire_sec', '3.5'))
        self.circle_overcut     = tk.StringVar(value=s.get('circle_overcut', '3.0'))

        g(sf, 'カット速度(mm/min)',  self.feed_rate,       0, 0)
        g(sf, 'カーフ幅(mm)',        self.kerf_width,      0, 1)
        g(sf, 'リードイン(mm)',      self.lead_in_length,  1, 0)
        g(sf, 'リードアウト(mm)',    self.lead_out_length, 1, 1)
        g(sf, 'ピアス待機(秒)',      self.pierce_delay,    2, 0)
        g(sf, '切断後待機(秒)',      self.post_cut_delay,  2, 1)
        g(sf, 'ピアスZ上昇(mm)',     self.pierce_z_height,  3, 0)
        g(sf, 'ホーム退避Z(mm)',    self.home_z_clearance, 3, 1)
        g(sf, '次発火間隔(秒)',      self.cool_total_sec_var, 4, 0)
        g(sf, '初回発火待ち(秒)',    self.first_fire_sec,     4, 1)

        li_f = ttk.Frame(sf)
        li_f.grid(row=5, column=0, columnspan=4, sticky='w', padx=6, pady=1)
        self.lead_in_type = tk.StringVar(value=s.get('lead_in_type', 'line'))
        ttk.Label(li_f, text='リードイン:', font=('',8)).pack(side=tk.LEFT)
        ttk.Radiobutton(li_f, text='直線', variable=self.lead_in_type, value='line').pack(side=tk.LEFT)
        ttk.Radiobutton(li_f, text='円弧', variable=self.lead_in_type, value='arc').pack(side=tk.LEFT)

        # ステンシル: 板が製品で全輪郭が「板の穴」→ 穴/外形判定を反転し
        # リードインを常に捨て材側（文字の内側）から入れる。
        # 起動時は必ずOFF。前回ステンシルを切っても保存値を引き継がず、
        # 普通の部品を誤ってステンシルモードで切る事故を防ぐ。
        self.stencil_mode = tk.BooleanVar(value=False)
        ttk.Checkbutton(li_f, text='ステンシル(板の穴)',
                        variable=self.stencil_mode,
                        command=self._stencil_toggled).pack(side=tk.LEFT, padx=(8, 0))

        # 切る向き（穴／外形）。Gコード上の向き（画面で見た向き）で指定する
        self._DIR_LABELS = {'asis': 'そのまま', 'ccw': '反時計回り', 'cw': '時計回り'}
        dir_f = ttk.Frame(sf)
        dir_f.grid(row=6, column=0, columnspan=4, sticky='w', padx=6, pady=1)
        self.hole_dir_var = tk.StringVar(
            value=self._DIR_LABELS.get(s.get('hole_direction', 'asis'), 'そのまま'))
        self.outer_dir_var = tk.StringVar(
            value=self._DIR_LABELS.get(s.get('outer_direction', 'asis'), 'そのまま'))
        ttk.Label(dir_f, text='穴の向き:', font=('', 8)).pack(side=tk.LEFT)
        ttk.Combobox(dir_f, textvariable=self.hole_dir_var, width=9, state='readonly',
                     values=list(self._DIR_LABELS.values())).pack(side=tk.LEFT, padx=(2, 6))
        ttk.Label(dir_f, text='外形の向き:', font=('', 8)).pack(side=tk.LEFT)
        ttk.Combobox(dir_f, textvariable=self.outer_dir_var, width=9, state='readonly',
                     values=list(self._DIR_LABELS.values())).pack(side=tk.LEFT, padx=2)

        # 説明ラベル（Z挙動＋発火タイミング）
        # wraplength: 長文でフレームの横幅が広がらないよう折り返す
        z_note = ttk.Label(sf,
            text='※ ピアス時: 上昇→待機→切断高さへ戻る（0で無効）',
            font=('', 7), foreground='#777', wraplength=250, justify=tk.LEFT)
        z_note.grid(row=8, column=0, columnspan=4, sticky='w', padx=6, pady=(0, 0))
        t_note = ttk.Label(sf,
            text='※ 次発火間隔=次の発火までの最短秒 / 初回発火待ち=初回着火の待ち',
            font=('', 7), foreground='#777', wraplength=260, justify=tk.LEFT)
        t_note.grid(row=9, column=0, columnspan=4, sticky='w', padx=6, pady=(0, 1))

        # 円の重ね切り（リードインが「円弧」のとき、円に対してだけ働く）
        g(sf, '重ね切り(mm)', self.circle_overcut, 7, 0)
        ttk.Label(sf, text='※ リードイン「円弧」選択時、円は円弧で入り、始点を越えてこの長さだけ余分に切る（0で無効）',
                  font=('', 7), foreground='#777', wraplength=260, justify=tk.LEFT
                  ).grid(row=10, column=0, columnspan=4, sticky='w', padx=6, pady=(0, 1))

        # 設定保存ボタン
        save_row = ttk.Frame(sf)
        save_row.grid(row=11, column=0, columnspan=4, sticky='ew', padx=4, pady=(0, 1))
        ttk.Button(save_row, text='💾 設定を保存',
                   command=self._save_settings_now).pack(fill=tk.X)

        # ---- コーナー減速（厚板用） ----
        cnf = ttk.LabelFrame(parent, text='コーナー減速（厚板用）')
        cnf.pack(fill=tk.X, padx=5, pady=(0, 1))
        self.corner_percent = tk.StringVar(value=s.get('corner_percent', '60'))
        self.corner_angle   = tk.StringVar(value=s.get('corner_angle',   '30'))
        self.corner_dist    = tk.StringVar(value=s.get('corner_dist',    '3'))
        self.corner_small_r = tk.StringVar(value=s.get('corner_small_r', '0'))
        g(cnf, 'コーナー速度(通常の%)', self.corner_percent, 0, 0)
        g(cnf, '減速する角度(°)',      self.corner_angle,   0, 1)
        g(cnf, '減速距離(mm)',         self.corner_dist,    1, 0)
        g(cnf, '小円弧の半径≦(mm)',    self.corner_small_r, 1, 1)
        ttk.Label(cnf, text='※ コーナー速度は通常のカット速度に対する割合（60=通常の60%）。0で無効。'
                            '角の前後の減速距離だけ遅くなる。'
                            '小円弧半径は0で無効（小さい穴もまるごと減速）',
                  font=('', 7), foreground='#777',
                  wraplength=260, justify=tk.LEFT).grid(
                      row=2, column=0, columnspan=4, sticky='w', padx=6, pady=(0, 1))

        # ---- 板厚 → カット速度・ピアス待機 ----
        tf = ttk.LabelFrame(parent, text='板厚 → カット速度・ピアス待機')
        tf.pack(fill=tk.X, padx=5, pady=(0, 1))
        t_row = ttk.Frame(tf)
        t_row.pack(fill=tk.X, padx=4, pady=(2, 0))
        ttk.Label(t_row, text='板厚:', font=('', 8)).pack(side=tk.LEFT)
        self._thickness_var = tk.StringVar()
        self._thickness_cb = ttk.Combobox(t_row, textvariable=self._thickness_var,
                                          width=6)
        self._thickness_cb.pack(side=tk.LEFT, padx=(2, 0))
        ttk.Label(t_row, text='mm', font=('', 8)).pack(side=tk.LEFT, padx=(1, 6))
        self._thickness_cb.bind('<<ComboboxSelected>>', self._apply_thickness)
        ttk.Button(t_row, text='登録', width=4,
                   command=self._register_thickness).pack(side=tk.LEFT, padx=1)
        ttk.Button(t_row, text='削除', width=4,
                   command=self._delete_thickness).pack(side=tk.LEFT, padx=1)
        ttk.Label(tf, text='※ 板厚を選ぶと速度・ピアス待機に反映。新規は板厚を入力し、'
                           '上の「カット速度」「ピアス待機」「ピアスZ上昇」「コーナー速度」を設定してから「登録」',
                  font=('', 7), foreground='#777',
                  wraplength=260, justify=tk.LEFT).pack(anchor='w', padx=6, pady=(0, 1))
        self._refresh_thickness_list()

        # 後方互換用（他の箇所から参照されるため）
        self.hot_pierce_ms      = tk.StringVar(value='0')
        self.cold_pierce_ms     = tk.StringVar(value='0')
        self.hot_start_distance = tk.StringVar(value='0')
        self.hot_start_time     = tk.StringVar(value='0')
        self.rapid_speed        = tk.StringVar(value='5000')

        # ---- 拡大縮小 ----
        sf = ttk.LabelFrame(parent, text='拡大縮小（選択ファイル・元サイズ比）')
        sf.pack(fill=tk.X, padx=5, pady=(0, 1))
        srow = ttk.Frame(sf)
        srow.pack(fill=tk.X, padx=4, pady=1)
        ttk.Label(srow, text='倍率:').pack(side=tk.LEFT)
        self.scale_var = tk.StringVar(value='1.00')
        ttk.Entry(srow, textvariable=self.scale_var, width=7).pack(side=tk.LEFT, padx=3)
        ttk.Button(srow, text='適用', width=5,
                   command=self._apply_scale_input).pack(side=tk.LEFT, padx=(0, 8))
        ttk.Button(srow, text='－5%', width=6,
                   command=lambda: self._scale_step(-0.05)).pack(side=tk.LEFT, padx=1)
        ttk.Button(srow, text='＋5%', width=6,
                   command=lambda: self._scale_step(0.05)).pack(side=tk.LEFT, padx=1)

        # 縦横どちらに倍率をかけるか（既定は両方＝今まで通りの一様拡大縮小）。
        # 横のみ/縦のみを選ぶと、上の「倍率」欄・±5%ボタンがそちらの軸だけに効く。
        axis_row = ttk.Frame(sf)
        axis_row.pack(fill=tk.X, padx=4, pady=(0, 1))
        ttk.Label(axis_row, text='適用軸:', font=('', 8)).pack(side=tk.LEFT)
        self.scale_axis_mode = tk.StringVar(value='両方')
        axis_cb = ttk.Combobox(axis_row, textvariable=self.scale_axis_mode,
                                values=['両方', '横のみ(X)', '縦のみ(Y)'],
                                width=10, state='readonly')
        axis_cb.pack(side=tk.LEFT, padx=3)
        axis_cb.bind('<<ComboboxSelected>>', lambda e: self._on_file_select())

        btn_row_gc = ttk.Frame(parent)
        btn_row_gc.pack(fill=tk.X, padx=5, pady=1)
        ttk.Button(btn_row_gc, text='⚙ CAM編集',
                   command=self.show_cam_editor).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0,2))
        ttk.Button(btn_row_gc, text='▶ プレビュー',
                   command=self.show_motion_preview).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2,2))
        ttk.Button(btn_row_gc, text='🔍 Gコード',
                   command=self.show_gcode_preview).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2,2))
        ttk.Button(btn_row_gc, text='💾 保存',
                   command=self.save_gcode).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2,0))

        # CAM設定ファイル 保存/読み込み
        cam_io_row = ttk.Frame(parent)
        cam_io_row.pack(fill=tk.X, padx=5, pady=(0, 1))
        ttk.Button(cam_io_row, text='📤 CAM設定を書き出し',
                   command=self.export_cam_settings).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0,2))
        ttk.Button(cam_io_row, text='📥 CAM設定を読み込み',
                   command=self.import_cam_settings).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2,0))

        # CAM計画（切断順序・リードイン方向）保存/読み込み
        cam_plan_row = ttk.Frame(parent)
        cam_plan_row.pack(fill=tk.X, padx=5, pady=(0, 1))
        ttk.Button(cam_plan_row, text='💾 CAM計画を保存',
                   command=self.save_cam_plan).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0,2))
        ttk.Button(cam_plan_row, text='📂 CAM計画を読み込み',
                   command=self.load_cam_plan).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2,0))

        btn_row_view = ttk.Frame(parent)
        btn_row_view.pack(fill=tk.X, padx=5, pady=(0, 1))
        ttk.Button(btn_row_view, text='🔭 全体を表示',
                   command=self._fit_view).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0,2))
        ttk.Button(btn_row_view, text='⌂ マシン全体',
                   command=self._reset_view).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2,0))

        # ---- シリアル接続 ----
        cf = ttk.LabelFrame(parent, text='シリアル接続 (GRBL)')
        cf.pack(fill=tk.X, padx=5, pady=(0, 2))

        row1 = ttk.Frame(cf)
        row1.pack(fill=tk.X, padx=5, pady=(1,0))
        ttk.Label(row1, text='COM:').pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(row1, textvariable=self.port_var, width=8)
        self.port_cb.pack(side=tk.LEFT, padx=3)
        ttk.Label(row1, text='Baud:').pack(side=tk.LEFT, padx=(4,0))
        self.baud_var = tk.StringVar(value='115200')
        ttk.Combobox(row1, textvariable=self.baud_var, values=['9600','38400','115200'], width=8).pack(side=tk.LEFT, padx=3)
        ttk.Button(row1, text='更新', command=self._refresh_ports, width=4).pack(side=tk.LEFT)

        row2 = ttk.Frame(cf)
        row2.pack(fill=tk.X, padx=5, pady=(0,1))
        self.connect_btn = ttk.Button(row2, text='接続', command=self._toggle_connect)
        self.connect_btn.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0,2))
        self.offline_btn = ttk.Button(row2, text='オフライン', command=self._toggle_offline)
        self.offline_btn.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2,0))

        self.conn_status = ttk.Label(cf, text='未接続', foreground='gray', font=('',8))
        self.conn_status.pack(padx=5, pady=(0,1))

        self._refresh_ports()

    # ------------------------------------------------------------------ thickness → speed helpers
    def _refresh_thickness_list(self, select=None):
        def fkey(k):
            try:
                return float(k)
            except ValueError:
                return float('inf')
        self._thickness_cb['values'] = sorted(self._thickness_speeds.keys(), key=fkey)
        if select is not None:
            self._thickness_var.set(select)

    def _apply_thickness(self, event=None):
        t = self._thickness_var.get().strip()
        if t not in self._thickness_speeds:
            return
        val = self._thickness_speeds[t]
        if isinstance(val, dict):
            speed = val.get('speed', '')
            pierce = val.get('pierce_delay')
        else:
            speed = val   # 旧形式（速度のみの文字列）との互換
            pierce = None
        corner = val.get('corner_percent') if isinstance(val, dict) else None
        pierce_z = val.get('pierce_z_height') if isinstance(val, dict) else None
        if speed:
            self.feed_rate.set(speed)
        msg = f'📏 板厚 {t}mm → カット速度 {speed} mm/min'
        if pierce is not None:
            self.pierce_delay.set(pierce)
            msg += f'・ピアス待機 {pierce}秒'
        if corner is not None:
            self.corner_percent.set(corner)
            msg += f'・コーナー速度 通常の{corner}%'
        if pierce_z is not None:
            self.pierce_z_height.set(pierce_z)
            msg += f'・ピアスZ上昇 {pierce_z}mm'
        self._log(msg, 'info')

    def _register_thickness(self):
        t = self._thickness_var.get().strip()
        try:
            key = f'{float(t):g}'
        except ValueError:
            messagebox.showwarning('警告', '板厚は数値で入力してください（例: 3.2）')
            return
        speed = self.feed_rate.get().strip()
        try:
            float(speed)
        except ValueError:
            messagebox.showwarning('警告', 'カット速度が数値ではありません')
            return
        pierce = self.pierce_delay.get().strip()
        try:
            float(pierce)
        except ValueError:
            messagebox.showwarning('警告', 'ピアス待機時間が数値ではありません')
            return
        corner = self.corner_percent.get().strip()
        try:
            float(corner)
        except ValueError:
            messagebox.showwarning('警告', 'コーナー速度が数値ではありません')
            return
        pierce_z = self.pierce_z_height.get().strip()
        try:
            float(pierce_z)
        except ValueError:
            messagebox.showwarning('警告', 'ピアスZ上昇が数値ではありません')
            return
        self._thickness_speeds[key] = {'speed': speed, 'pierce_delay': pierce,
                                       'corner_percent': corner,
                                       'pierce_z_height': pierce_z}
        self._save_settings_quiet()
        self._refresh_thickness_list(select=key)
        self._log(f'💾 板厚 {key}mm = カット速度 {speed} mm/min・'
                  f'ピアス待機 {pierce}秒・ピアスZ上昇 {pierce_z}mm・'
                  f'コーナー速度 通常の{corner}% を登録しました', 'info')

    def _delete_thickness(self):
        t = self._thickness_var.get().strip()
        if t not in self._thickness_speeds:
            messagebox.showwarning('警告', '登録済みの板厚を選択してください')
            return
        if not messagebox.askyesno('確認', f'板厚 {t}mm の登録を削除しますか？'):
            return
        del self._thickness_speeds[t]
        self._save_settings_quiet()
        self._refresh_thickness_list(select='')

    def _save_settings_quiet(self):
        """設定と板厚テーブルをエラー表示なしで保存する"""
        try:
            raw = {k: str(v) for k, v in self._get_settings().items()}
            settings_manager.save(raw, self._thickness_speeds)
        except Exception:
            pass

    # ------------------------------------------------------------------ control tab
    def _build_control_tab(self, parent):
        # 旧「現在のトーチ位置」パネルは廃止（座標はキャンバス上のタイトルと
        # 十字マーカーで常時見えるため）。GRBLの状態表示だけ1行残す
        self.grbl_state_label = ttk.Label(parent, text='状態: --',
                                          font=('', 9), foreground='gray')
        self.grbl_state_label.pack(pady=(2, 0))

        step_f = ttk.LabelFrame(parent, text='移動量 (mm)')
        step_f.pack(fill=tk.X, padx=5, pady=(0, 2))

        # 移動量（左）と 速度（右）を横に並べる
        content_row = ttk.Frame(step_f)
        content_row.pack(fill=tk.X)

        step_col = ttk.Frame(content_row)
        step_col.pack(side=tk.LEFT, fill=tk.Y)

        ttk.Separator(content_row, orient=tk.VERTICAL).pack(
            side=tk.LEFT, fill=tk.Y, padx=8, pady=2)

        speed_col = ttk.Frame(content_row)
        speed_col.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 4))

        # ── 移動量（左列）──
        step_row = ttk.Frame(step_col)
        step_row.pack(pady=1, fill=tk.X, padx=6)
        ttk.Label(step_row, text='XY:').pack(side=tk.LEFT)
        self.jog_step = tk.StringVar(value='10')
        ttk.Entry(step_row, textvariable=self.jog_step, width=5).pack(side=tk.LEFT, padx=2)
        # 増減ボタンは小フォントの2段組（上段=＋、下段=−）にして
        # 横幅を従来の2ボタン時代から増やさない
        ttk.Style().configure('Step.TButton', font=('', 8), padding=(2, 0))
        xy_btns = ttk.Frame(step_row)
        xy_btns.pack(side=tk.LEFT)
        for c, mag in enumerate((1, 5, 10)):
            ttk.Button(xy_btns, text=f'+{mag}', width=3, style='Step.TButton',
                       command=lambda m=mag: self._change_step(m)).grid(
                row=0, column=c, padx=1)
            ttk.Button(xy_btns, text=f'-{mag}', width=3, style='Step.TButton',
                       command=lambda m=mag: self._change_step(-m)).grid(
                row=1, column=c, padx=1)


        # Z軸専用移動距離
        z_step_row = ttk.Frame(step_col)
        z_step_row.pack(fill=tk.X, padx=6, pady=(0, 1))
        ttk.Label(z_step_row, text='Z :', foreground='#00897B',
                  font=('', 9, 'bold')).pack(side=tk.LEFT)
        self.jog_step_z = tk.StringVar(value='0.5')
        ttk.Entry(z_step_row, textvariable=self.jog_step_z, width=5).pack(side=tk.LEFT, padx=2)
        # XY行と同じ2段組の増減ボタン（±1 / ±5 / ±10）
        z_btns = ttk.Frame(z_step_row)
        z_btns.pack(side=tk.LEFT)
        for c, mag in enumerate((1, 5, 10)):
            ttk.Button(z_btns, text=f'+{mag}', width=3, style='Step.TButton',
                       command=lambda m=mag: self._change_step_z(m)).grid(
                row=0, column=c, padx=1)
            ttk.Button(z_btns, text=f'-{mag}', width=3, style='Step.TButton',
                       command=lambda m=mag: self._change_step_z(-m)).grid(
                row=1, column=c, padx=1)

        # ── 大移動の速度・距離（右列。速度の下に対応する大移動距離を
        # 置く。XYの速度欄とは別に、Zだけ速く動かせる。
        # 基板の最高速度($112)が上限） ──
        speed_z_row = ttk.Frame(speed_col)
        speed_z_row.pack(fill=tk.X, padx=6, pady=(1, 1))
        ttk.Label(speed_z_row, text='Z速度:', foreground='#00897B',
                  font=('', 9, 'bold')).pack(side=tk.LEFT)
        self.jog_speed_z = tk.StringVar(value='6000')
        ttk.Entry(speed_z_row, textvariable=self.jog_speed_z, width=6).pack(side=tk.LEFT, padx=2)

        z_fast_row = ttk.Frame(speed_col)
        z_fast_row.pack(fill=tk.X, padx=6, pady=(0, 3))
        ttk.Label(z_fast_row, text='Z(大):', foreground='#00897B',
                  font=('', 9, 'bold')).pack(side=tk.LEFT)
        self.jog_step_z_big = tk.StringVar(value='10')
        ttk.Entry(z_fast_row, textvariable=self.jog_step_z_big, width=5).pack(side=tk.LEFT, padx=2)

        speed_xy_row = ttk.Frame(speed_col)
        speed_xy_row.pack(fill=tk.X, padx=6, pady=(1, 1))
        ttk.Label(speed_xy_row, text='XY速度:').pack(side=tk.LEFT)
        self.jog_speed = tk.StringVar(value='3000')
        ttk.Entry(speed_xy_row, textvariable=self.jog_speed, width=6).pack(side=tk.LEFT, padx=2)

        speed_row = ttk.Frame(speed_col)
        speed_row.pack(fill=tk.X, padx=6, pady=(0, 2))
        ttk.Label(speed_row, text='XY(大):').pack(side=tk.LEFT)
        self.jog_step_big = tk.StringVar(value='50')
        ttk.Entry(speed_row, textvariable=self.jog_step_big, width=5).pack(side=tk.LEFT, padx=2)

        jf = ttk.LabelFrame(parent, text='ジョグ（手動移動）')
        jf.pack(fill=tk.X, padx=5, pady=(0, 2))

        pad_row = ttk.Frame(jf)
        pad_row.pack(pady=2)
        W = 5

        # ── XY ジョグ（内側=小移動、外側=大移動の2重構成。斜めは大移動のみ）──
        btn_grid = ttk.Frame(pad_row)
        btn_grid.pack(side=tk.LEFT)

        ttk.Button(btn_grid, text='Y+大', width=W,
                   command=lambda: self._jog(0, 1, 0, big=True)).grid(row=0, column=2, padx=3, pady=1)
        ttk.Button(btn_grid, text='↖大', width=W,
                   command=lambda: self._jog(-1, 1, 0, big=True)).grid(row=1, column=1, padx=3, pady=1)
        ttk.Button(btn_grid, text='Y+', width=W,
                   command=lambda: self._jog(0, 1, 0)).grid(row=1, column=2, padx=3, pady=1)
        ttk.Button(btn_grid, text='↗大', width=W,
                   command=lambda: self._jog(1, 1, 0, big=True)).grid(row=1, column=3, padx=3, pady=1)
        ttk.Button(btn_grid, text='X-大', width=W,
                   command=lambda: self._jog(-1, 0, 0, big=True)).grid(row=2, column=0, padx=3, pady=1)
        ttk.Button(btn_grid, text='X-', width=W,
                   command=lambda: self._jog(-1, 0, 0)).grid(row=2, column=1, padx=3, pady=1)
        ttk.Button(btn_grid, text='⌂原点', width=W,
                   command=self._goto_origin).grid(row=2, column=2, padx=3, pady=1)
        ttk.Button(btn_grid, text='X+', width=W,
                   command=lambda: self._jog(1, 0, 0)).grid(row=2, column=3, padx=3, pady=1)
        ttk.Button(btn_grid, text='X+大', width=W,
                   command=lambda: self._jog(1, 0, 0, big=True)).grid(row=2, column=4, padx=3, pady=1)
        ttk.Button(btn_grid, text='↙大', width=W,
                   command=lambda: self._jog(-1, -1, 0, big=True)).grid(row=3, column=1, padx=3, pady=1)
        ttk.Button(btn_grid, text='Y-', width=W,
                   command=lambda: self._jog(0, -1, 0)).grid(row=3, column=2, padx=3, pady=1)
        ttk.Button(btn_grid, text='↘大', width=W,
                   command=lambda: self._jog(1, -1, 0, big=True)).grid(row=3, column=3, padx=3, pady=1)
        ttk.Button(btn_grid, text='Y-大', width=W,
                   command=lambda: self._jog(0, -1, 0, big=True)).grid(row=4, column=2, padx=3, pady=1)

        # ── Z軸ジョグは誤操作防止のためXYパッドから離し、専用の色付き
        # パネルにまとめる（押し間違い防止＋見た目での識別）──
        ttk.Separator(pad_row, orient=tk.VERTICAL).pack(
            side=tk.LEFT, fill=tk.Y, padx=12, pady=4)

        Z_COLOR      = '#00897B'
        Z_COLOR_DARK = '#00695C'
        Z_BG         = '#E0F2F1'

        z_panel = tk.Frame(pad_row, bg=Z_BG, highlightbackground=Z_COLOR,
                           highlightthickness=1, bd=0)
        z_panel.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 2), pady=4)

        tk.Label(z_panel, text='Z軸', bg=Z_BG, fg=Z_COLOR_DARK,
                 font=('Yu Gothic UI', 9, 'bold')).pack(pady=(4, 3))

        def _z_btn(parent_, text, cmd):
            return tk.Button(
                parent_, text=text, width=W, command=cmd,
                bg=Z_COLOR, fg='white', activebackground=Z_COLOR_DARK,
                activeforeground='white', relief='raised', bd=1,
                font=('Yu Gothic UI', 9, 'bold'), cursor='hand2')

        _z_btn(z_panel, 'Z+大', lambda: self._jog(0, 0, 1, zbig=True)).pack(
            padx=6, pady=1)
        _z_btn(z_panel, 'Z+', lambda: self._jog(0, 0, 1)).pack(
            padx=6, pady=(1, 8))
        _z_btn(z_panel, 'Z-', lambda: self._jog(0, 0, -1)).pack(
            padx=6, pady=(0, 1))
        _z_btn(z_panel, 'Z-大', lambda: self._jog(0, 0, -1, zbig=True)).pack(
            padx=6, pady=(1, 4))

        mf = ttk.LabelFrame(parent, text='マシン制御')
        mf.pack(fill=tk.X, padx=5, pady=(0, 2))

        unlock_row = ttk.Frame(mf)
        unlock_row.pack(fill=tk.X, padx=5, pady=1)
        ttk.Button(unlock_row, text='🔓 アラーム解除 ($X)',
                   command=self._unlock).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 2))
        ttk.Button(unlock_row, text='原点復帰 ($H)',
                   command=self._home).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2, 0))
        ttk.Button(mf, text='ここを原点にする  (G92 X0 Y0)',
                   command=self._set_origin).pack(fill=tk.X, padx=5, pady=1)

        # GRBL設定の保護（ノイズ等で $$ が化けたとき用）
        grbl_row = ttk.Frame(mf)
        grbl_row.pack(fill=tk.X, padx=5, pady=1)
        ttk.Button(grbl_row, text='⬇ GRBL設定を保存',
                   command=self._grbl_backup).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 1))
        ttk.Button(grbl_row, text='🔍 設定チェック/復元',
                   command=self._grbl_check_restore).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(1, 0))
        ttk.Button(mf, text='🖨 GRBL設定一覧を印刷（正常値と意味）',
                   command=self._print_grbl_reference).pack(fill=tk.X, padx=5, pady=1)

        # X/Y軸入れ替え: 配線でX軸用ドライバーとY軸用ドライバーが逆に
        # 挿さっている機体向けの応急処置。送信するGコードのX⇔Y・I⇔J・G2⇔G3を
        # 入れ替え、受信するMPos/WPosのX/Yも入れ替えて表示する（結線を
        # やり直さなくても、ソフト側だけで正しい向きに動くようにする）。
        self.swap_xy_axes = tk.BooleanVar(
            value=self._saved_settings.get('swap_xy_axes', 'False') == 'True')
        ttk.Checkbutton(mf, text='X/Y軸を入れ替えて送信（配線が交差している機体用）',
                        variable=self.swap_xy_axes).pack(fill=tk.X, padx=5, pady=(0, 1))

        # A軸をX軸に連動: 基板にX2専用の挿し口が無く、X/Y/Z/Aが1本ずつしか
        # 無い機体で、ガントリー（2本モーターで同期させる軸）がX軸側だったため、
        # 2本目のモーターをA軸ドライバーに挿している場合用。
        # A軸は基板上ではXと無関係な独立軸のため、Xを動かすたびに同じ量だけ
        # A軸も動かす命令を自動的に追加し、2本のモーターを同期させる。
        self.sync_a_to_x = tk.BooleanVar(
            value=self._saved_settings.get('sync_a_to_x', 'False') == 'True')
        ttk.Checkbutton(mf, text='A軸をX軸に連動させる（デュアルX軸・A軸に2本目のモーター使用時）',
                        variable=self.sync_a_to_x).pack(fill=tk.X, padx=5, pady=(0, 1))

        btn_row = ttk.Frame(mf)
        btn_row.pack(fill=tk.X, padx=5, pady=1)
        ttk.Button(btn_row, text='一時停止  (!)',
                   command=self._feed_hold).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(btn_row, text='再開  (~)',
                   command=self._resume).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        # 停止ボタン（Ctrl+X ソフトリセット）
        stop_f = tk.Frame(mf, bg='#b71c1c')
        stop_f.pack(fill=tk.X, padx=5, pady=(0, 2))
        self._stop_reset_btn = tk.Button(
            stop_f, text='⏹ 停止  (Del / Esc)',
            bg='#c62828', fg='white', activebackground='#8b0000',
            font=('Yu Gothic UI', 10, 'bold'),
            relief='flat', cursor='hand2',
            command=self._soft_reset)
        self._stop_reset_btn.pack(fill=tk.X, padx=1, pady=1)

        sf2 = ttk.LabelFrame(parent, text='Gコード送信')
        sf2.pack(fill=tk.X, padx=5, pady=(0, 2))

        ttk.Checkbutton(
            sf2, text='現在のトーチ位置を起点に切断',
            variable=self.cut_from_current_pos,
            command=self._draw_paths       # 起点マーク表示を即更新
        ).pack(fill=tk.X, padx=5, pady=(1, 0))
        # 「基準の角」はチェックの下の行に置く（チェック行の幅を広げないため）
        cf = ttk.Frame(sf2)
        cf.pack(fill=tk.X, padx=5, pady=(0, 0))
        ttk.Label(cf, text='　　基準の角:').pack(side=tk.LEFT)
        corner_cb = ttk.Combobox(
            cf, textvariable=self.cut_origin_corner,
            values=['左下', '右下', '左上', '右上'],
            width=4, state='readonly')
        corner_cb.pack(side=tk.LEFT, padx=(1, 0))
        corner_cb.bind('<<ComboboxSelected>>', lambda e: self._draw_paths())

        ttk.Button(sf2, text='⬜ フレーム試走（トーチOFF）',
                   command=self._frame_test_run).pack(fill=tk.X, padx=5, pady=(2, 1))
        ttk.Button(sf2, text='📏 高さマップ（不陸補正）',
                   command=self.show_height_map_window).pack(fill=tk.X, padx=5, pady=(0, 1))

        self.send_btn = ttk.Button(sf2, text='Gコードを機械に送信',
                                   command=self._send_gcode, state=tk.DISABLED)
        self.send_btn.pack(fill=tk.X, padx=5, pady=1)
        self.progress = ttk.Progressbar(sf2, mode='determinate')
        self.progress.pack(fill=tk.X, padx=5, pady=(0, 1))
        self.stop_btn = ttk.Button(sf2, text='緊急停止  (即時トーチOFF)',
                                   command=self._soft_reset, state=tk.DISABLED)
        self.stop_btn.pack(fill=tk.X, padx=5, pady=(0, 3))

        # GRBLコンソールは右パネルの「コンソール表示」に統合済み

    # ------------------------------------------------------------------ file list helpers
    def _selected_entry_idx(self):
        sel = self.file_listbox.curselection()
        return sel[0] if sel else None

    def _update_file_listbox(self):
        self.file_listbox.delete(0, tk.END)
        for e in self.dxf_entries:
            self.file_listbox.insert(tk.END, f"{e['name']}  ({len(e['paths'])}パス)")

    def _update_info_label(self):
        if not self.dxf_entries:
            self.info_label.config(text='ファイル未選択')
            return
        total = sum(len(e['paths']) for e in self.dxf_entries)
        n_closed = sum(
            sum(1 for p in e['paths'] if p.closed)
            for e in self.dxf_entries
        )
        self.info_label.config(
            text=f'ファイル: {len(self.dxf_entries)}  '
                 f'パス: {total}  閉: {n_closed}'
        )

    # ------------------------------------------------------------------ scale (拡大縮小)
    _AXIS_MODE_MAP = {'両方': 'both', '横のみ(X)': 'x', '縦のみ(Y)': 'y'}

    def _current_scale_axis(self):
        return self._AXIS_MODE_MAP.get(self.scale_axis_mode.get(), 'both')

    def _on_file_select(self, event=None):
        idx = self._selected_entry_idx()
        if idx is not None and idx < len(self.dxf_entries):
            entry = self.dxf_entries[idx]
            axis = self._current_scale_axis()
            shown = entry.get('scale_y', 1.0) if axis == 'y' else entry.get('scale_x', 1.0)
            self.scale_var.set(f'{shown:.2f}')

    def _scale_step(self, delta):
        idx = self._selected_entry_idx()
        if idx is None or not self.dxf_entries:
            messagebox.showwarning('警告', 'ファイルを選択してください')
            return
        entry = self.dxf_entries[idx]
        axis = self._current_scale_axis()
        cur = entry.get('scale_y', 1.0) if axis == 'y' else entry.get('scale_x', 1.0)
        target = round(cur + delta, 4)
        self._set_entry_scale(entry, target, axis)

    def _apply_scale_input(self):
        idx = self._selected_entry_idx()
        if idx is None or not self.dxf_entries:
            messagebox.showwarning('警告', 'ファイルを選択してください')
            return
        try:
            target = float(self.scale_var.get())
        except ValueError:
            messagebox.showwarning('警告', '倍率は数値で入力してください（例: 1.5）')
            return
        self._set_entry_scale(self.dxf_entries[idx], target, self._current_scale_axis())

    def _set_entry_scale(self, entry, target, axis='both'):
        """entryを元サイズ×target倍にする（図形の中心位置は動かさない）。
        axis: 'both'=縦横とも同倍率、'x'=横のみ、'y'=縦のみ"""
        if not (0.01 <= target <= 100):
            messagebox.showwarning('警告', '倍率は 0.01〜100 の範囲で指定してください')
            cur = entry.get('scale_y', 1.0) if axis == 'y' else entry.get('scale_x', 1.0)
            self.scale_var.set(f'{cur:.2f}')
            return
        cur_x = entry.get('scale_x', 1.0)
        cur_y = entry.get('scale_y', 1.0)
        if axis == 'x':
            factor_x, factor_y = target / cur_x, 1.0
            new_x, new_y = target, cur_y
        elif axis == 'y':
            factor_x, factor_y = 1.0, target / cur_y
            new_x, new_y = cur_x, target
        else:
            factor_x, factor_y = target / cur_x, target / cur_y
            new_x, new_y = target, target
        if abs(factor_x - 1.0) > 1e-9 or abs(factor_y - 1.0) > 1e-9:
            self._scale_entry_geometry(entry, factor_x, factor_y)
            entry['scale_x'], entry['scale_y'] = new_x, new_y
            self._cam_plan = None  # 座標が変わるのでCAM計画を再計算させる
            self._draw_paths()
            self._log(f"🔍 {entry['name']} を 横{new_x:.2f}倍・縦{new_y:.2f}倍に変更", 'info')
        self.scale_var.set(f'{target:.2f}')

    @staticmethod
    def _scale_entry_geometry(entry, factor_x, factor_y):
        """図形座標をbbox中心固定で(factor_x, factor_y)倍に変換する。
        縦横が同倍率なら円弧はそのまま中心・半径をスケールする。
        縦横で倍率が異なる場合、円は楕円になりGRBLのG2/G3では表現できないため、
        円弧を直線の集まりに変換してから座標を変換する。"""
        pts = [p for path in entry['paths'] for p in path.get_display_points()]
        if not pts:
            return
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        cx = (min(xs) + max(xs)) / 2
        cy = (min(ys) + max(ys)) / 2

        def sp(p):
            return (cx + (p[0] - cx) * factor_x, cy + (p[1] - cy) * factor_y)

        uniform = abs(factor_x - factor_y) < 1e-9

        for path in entry['paths']:
            new_segments = []
            for seg in path.segments:
                if seg.type == 'arc' and not uniform:
                    # 非一様倍率では円が楕円になりG2/G3で表現できないため、
                    # 円弧を直線の集まりに変換してから座標変換する
                    arc_pts = arc_to_points(seg.data, resolution=36)
                    for i in range(len(arc_pts) - 1):
                        p1, p2 = sp(arc_pts[i]), sp(arc_pts[i + 1])
                        new_segments.append(Segment('line', p1, p2, (p1, p2)))
                elif seg.type == 'arc':
                    acx, acy, r, sa, ea, ccw = seg.data
                    seg.start = sp(seg.start)
                    seg.end = sp(seg.end)
                    seg.data = (*sp((acx, acy)), r * factor_x, sa, ea, ccw)
                    new_segments.append(seg)
                else:
                    seg.start = sp(seg.start)
                    seg.end = sp(seg.end)
                    seg.data = (seg.start, seg.end)
                    new_segments.append(seg)
            path.segments = new_segments
            path._cache = {}

    def _delete_selected_file(self):
        idx = self._selected_entry_idx()
        if idx is None:
            messagebox.showwarning('警告', 'ファイルを選択してください')
            return
        self.dxf_entries.pop(idx)
        self._update_file_listbox()
        if self.dxf_entries:
            new_idx = min(idx, len(self.dxf_entries) - 1)
            self.file_listbox.selection_set(new_idx)
            self._on_file_select()
        else:
            self.scale_var.set('1.00')
        self._draw_paths()
        self._update_info_label()

    # ------------------------------------------------------------------ serial
    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_cb['values'] = ports
        if ports:
            if not self.port_var.get() or self.port_var.get() not in ports:
                self.port_var.set(ports[0])
            self.connect_btn.config(state=tk.NORMAL)
        else:
            self.port_var.set('')
            # 機械未接続の場合はボタンをグレーに
            if not (self.ser and self.ser.is_open):
                self.connect_btn.config(state=tk.DISABLED)
            self.conn_status.config(text='デバイス未検出 (オフラインモード可)', foreground='#FFA500')

    def _toggle_offline(self):
        """オフラインモード: 機械なしでDXF・Gコード作業のみ行う"""
        if getattr(self, '_offline_mode', False):
            # オフライン解除
            self._offline_mode = False
            self.offline_btn.config(text='オフラインモードで使用')
            self.conn_status.config(text='未接続', foreground='gray')
            self.send_btn.config(state=tk.DISABLED)
            self.stop_btn.config(state=tk.DISABLED)
        else:
            # オフラインON
            self._offline_mode = True
            self.offline_btn.config(text='オフライン解除')
            self.conn_status.config(
                text='オフラインモード (DXF・Gコードのみ)', foreground='#2196F3')
            # Gコード保存は使えるようにする（送信ボタンは無効のまま）
            messagebox.showinfo('オフラインモード',
                'オフラインモードで起動しました。\n\n'
                '✅ DXF読み込み\n'
                '✅ 工具経路プレビュー\n'
                '✅ Gコード保存\n'
                '❌ 機械への送信（接続時のみ）')

    def _toggle_connect(self):
        if self.ser and self.ser.is_open:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        port = self.port_var.get()
        if not port:
            messagebox.showwarning('警告', 'COMポートを選択してください')
            return
        self.connect_btn.config(text='接続中...', state=tk.DISABLED)
        self.conn_status.config(text='接続中...', foreground='#FFA500')
        threading.Thread(target=self._connect_thread, args=(port,), daemon=True).start()

    def _connect_thread(self, port):
        try:
            baud = int(self.baud_var.get())
            # write_timeout: ノイズ等でUSBが応答しなくなったとき
            # write() が無期限ブロックしてアプリごと固まるのを防ぐ
            ser = serial.Serial(port, baud, timeout=0.2, write_timeout=1)
            time.sleep(2)
            ser.flushInput()
            ser.write(b'\r\n')
            time.sleep(0.3)
            resp = ser.read_all().decode('utf-8', errors='ignore').strip()

            grbl_ver = ''
            for line in resp.splitlines():
                if 'Grbl' in line or 'grbl' in line.lower():
                    grbl_ver = f'  ({line.strip()})'
                    break

            self.ser = ser
            self.polling = True
            threading.Thread(target=self._poll_thread, daemon=True).start()

            status_text = f'接続中: {port} @ {baud} bps{grbl_ver}'
            self.root.after(0, lambda: self._on_connect_success(status_text))

        except serial.SerialException as e:
            msg = str(e)
            if 'Access is denied' in msg or 'PermissionError' in msg:
                err = f'{port} にアクセスできません。\n他のアプリ（Arduino IDE等）が使用中の可能性があります。'
            elif 'could not open port' in msg.lower():
                err = f'{port} を開けません。\nデバイスが接続されているか確認してください。'
            else:
                err = msg
            self.root.after(0, lambda: self._on_connect_fail(err))
        except Exception as e:
            self.root.after(0, lambda: self._on_connect_fail(str(e)))

    def _on_connect_success(self, status_text):
        self.connect_btn.config(text='切断', state=tk.NORMAL)
        self.conn_status.config(text=status_text, foreground='green')
        self.send_btn.config(state=tk.NORMAL)
        self.stop_btn.config(state=tk.NORMAL)
        self._log(f'✅ {status_text}', 'info')

    def _on_connect_fail(self, err_msg):
        self.ser = None
        self.connect_btn.config(text='接続', state=tk.NORMAL)
        self.conn_status.config(text='未接続', foreground='gray')
        self._log(f'❌ 接続失敗: {err_msg}', 'error')
        messagebox.showerror('接続エラー', err_msg)

    def _disconnect(self):
        self.polling = False
        if self.ser:
            self.ser.close()
            self.ser = None
        self.connect_btn.config(text='接続')
        self.conn_status.config(text='未接続', foreground='gray')
        self.send_btn.config(state=tk.DISABLED)
        self.stop_btn.config(state=tk.DISABLED)
        self.progress['value'] = 0

    def _on_serial_lost(self):
        """USB切断などでシリアルが失われたときの後始末（GUIスレッドで呼ぶ）"""
        self.polling = False
        self.streaming = False
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.connect_btn.config(text='接続', state=tk.NORMAL)
        self.conn_status.config(text='⚠ 接続が切れました (USB/ノイズ)', foreground='red')
        self.send_btn.config(state=tk.DISABLED)
        self.stop_btn.config(state=tk.DISABLED)
        self.progress['value'] = 0
        self._log('❌ シリアル接続が切断されました。'
                  'USBケーブル・ノイズ対策を確認して再接続してください', 'error')

    def _send_serial(self, cmd: str):
        """GUIスレッドからノンブロッキング送信 — キューに積むだけ。
        X/Y入れ替え・A軸連動は、ここで変換してからキューに積む
        （ログにも実際に送る内容がそのまま出るようにするため）。"""
        if not self.ser or not self.ser.is_open:
            return
        prepared = self._prepare_line_for_serial(cmd.strip())
        self._tx_queue.put(('line', prepared))
        self._log_terminal(f'>>> {prepared}', 'send')

    def _send_realtime(self, byte: bytes):
        """リアルタイム1バイトコマンド（! ~ Ctrl-X など）— 即時送信。

        GRBLのリアルタイムコマンドは行データの途中に混ざっても
        正しく抜き取って処理される仕様のため、serial_lock は取らない。
        ロックを取るとストリーミング中の readline(最大2秒)を待たされ、
        停止操作が遅れてしまう。
        """
        if not self.ser or not self.ser.is_open:
            return
        try:
            self.ser.write(byte)
        except Exception as e:
            self._log_terminal(f'⚠ リアルタイムコマンド送信失敗: {e}', 'error')

    def _flush_tx_queue(self):
        """ポーリングスレッドのみが呼ぶ — キューのコマンドをシリアルに書き出す。

        書き込み失敗(SerialException)は握りつぶさず呼び出し元へ伝播させる
        （_poll_thread がUSB切断として検知・表示する）。
        """
        while not self._tx_queue.empty():
            try:
                kind, data = self._tx_queue.get_nowait()
            except queue.Empty:
                break
            self.ser.write((data + '\n').encode())

    def _swap_xy_line(self, line: str) -> str:
        """「X/Y軸を入れ替えて送信」ON時、送信直前の1行でX⇔Y・I⇔J・G2⇔G3を
        入れ替える。配線でX軸用ドライバーとY軸用ドライバーが逆に挿さっている
        機体向けの応急処置（本来は結線をやり直す方が望ましい）。
        円弧はX/Y入れ替え＝鏡映になるため、向き(G2/G3)も同時に反転させないと
        逆回りの円弧になってしまう。"""
        if not self.swap_xy_axes.get():
            return line
        line = re.sub(r'([XY])(-?\d+\.?\d*)',
                      lambda m: ('Y' if m.group(1) == 'X' else 'X') + m.group(2), line)
        line = re.sub(r'([IJ])(-?\d+\.?\d*)',
                      lambda m: ('J' if m.group(1) == 'I' else 'I') + m.group(2), line)
        m2 = re.match(r'^(G0?2)\b', line)
        m3 = re.match(r'^(G0?3)\b', line)
        if m2:
            line = 'G3' + line[len(m2.group(1)):]
        elif m3:
            line = 'G2' + line[len(m3.group(1)):]
        return line

    def _sync_a_axis_line(self, line: str) -> str:
        """「A軸をX軸に連動させる」ON時、X座標を含む行に同じ値のA座標を追加する。
        ガントリーの2本目モーターがA軸ドライバーに挿さっている機体向け。
        既にA軸の指定がある行（$系コマンドなど）はそのまま触らない。"""
        if not self.sync_a_to_x.get():
            return line
        if 'A' in line:
            return line
        m = re.search(r'X(-?\d+\.?\d*)', line)
        if m:
            line = line + f' A{m.group(1)}'
        return line

    def _prepare_line_for_serial(self, line: str) -> str:
        """送信直前の1行にA軸連動・X/Y入れ替えを順番に適用する。
        A軸連動はジョグパネルが意図した方の「X」に追従させたいので、
        X/Y入れ替えより先に判定する（入れ替えを併用していても、
        A軸が正しく元のX移動量に追従するように）。"""
        return self._swap_xy_line(self._sync_a_axis_line(line))

    # ------------------------------------------------------------------ terminal log (コンソール表示に統合)
    def _log_terminal(self, text, tag=None):
        """旧terminal → self.console に転送"""
        # タグを _log のタグ名に変換
        tag_map = {'send': 'send', 'error': 'error', 'alarm': 'error',
                   'ok': 'recv'}
        mapped = tag_map.get(tag, 'recv') if tag else 'recv'
        self.root.after(0, lambda: self._log(text, mapped))

    def _clear_terminal(self):
        self._clear_console()

    def _handle_grbl_line(self, line):
        """GRBLからの1行を解析してUI更新・ログ出力する（任意スレッドから呼び出し可）。"""
        if line.startswith('<') and line.endswith('>'):
            self._parse_position(line)
            self._parse_grbl_state(line)
        elif line.lower().startswith('ok'):
            self._flush_settings_dump()   # $$の一覧は、okの前に番号順で出す
            self._log_terminal('  ok', 'ok')
        elif line.lower().startswith('error'):
            self._flush_settings_dump()
            code = line.split(':')[1].strip() if ':' in line else '?'
            desc = self._grbl_error_desc(code)
            self._log_terminal(f'  ⚠ {line}  ({desc})', 'error')
        elif 'ALARM' in line.upper():
            self._flush_settings_dump()
            self._log_terminal(f'  🔴 {line}', 'alarm')
        elif re.match(r'^\$\d+=', line):
            # GRBL設定行（$N=値）。常にdictへ記録。取り込み中はログに出さない
            m = re.match(r'^\$(\d+)=(.+)$', line)
            if m:
                self._grbl_settings[m.group(1)] = m.group(2).strip()
            if not self._settings_capture:
                # 基板は$54,$53,…のように番号順でなく返すので、溜めてから番号順に出す
                with self._dump_lock:
                    first = not self._dump_lines
                    self._dump_lines.append((int(m.group(1)) if m else 0, line))
                if first:
                    # okが来なかった場合の保険。1.5秒後に溜めた分を出す
                    self.root.after(0, lambda: self.root.after(1500, self._flush_settings_dump))
        elif line:
            self._flush_settings_dump()
            self._log_terminal(f'  {line}')

    def _flush_settings_dump(self):
        """溜めておいた $N=値 の行を、番号の小さい順に並べてコンソールへ出す"""
        with self._dump_lock:
            lines, self._dump_lines = self._dump_lines, []
        for _, text in sorted(lines, key=lambda t: t[0]):
            self._log_terminal(f'  {text}')

    def _parse_grbl_state(self, resp):
        m = re.match(r'<([^:|>]+)', resp)
        if not m:
            return
        state = m.group(1)
        state_map = {
            'Idle':  ('Idle (待機中)',          'green'),
            'Run':   ('Run (実行中)',            '#2196F3'),
            'Hold':  ('Hold (一時停止)',         '#FF9800'),
            'Alarm': ('⚠ ALARM - アラーム解除を押してください', 'red'),
            'Door':  ('Door (ドア開)',           '#FF5722'),
            'Home':  ('Home (ホーミング中)',      '#9C27B0'),
            'Jog':   ('Jog (移動中)',            '#4CAF50'),
        }
        text, color = state_map.get(state, (state, 'gray'))
        self.root.after(0, lambda t=text, c=color:
                        self.grbl_state_label.config(text=f'状態: {t}', foreground=c))

    def _grbl_error_desc(self, code):
        descs = {
            '1':  'Gコードに無効文字',
            '2':  '行頭文字が無効',
            '5':  'ホームサイクルが必要',
            '9':  'アラームロック中 → $X で解除',
            '20': 'サポート外コマンド',
            '22': 'ホームスイッチ未設定',
            '24': 'コマンド再送が必要',
        }
        return descs.get(str(code), f'コード{code}')

    # ------------------------------------------------------------------ position polling
    def _poll_thread(self):
        """シリアルI/Oを一手に担うスレッド。GUIスレッドは書き込まない。"""
        rx_buf = ''
        while self.polling and self.ser and self.ser.is_open:
            try:
                # ── ストリーミング中はポーリングもTX送信も行わない ──────
                # フラグチェックだけでは、チェック直後に _stream_thread が
                # 始まった場合に読み書きが競合しうる（実際に発生していた）。
                # そのためこのスレッドの送受信一式も serial_lock で確実に
                # 排他する（_stream_thread 側も同じロックを使用）。
                if self.streaming:
                    time.sleep(0.05)
                    continue

                with self.serial_lock:
                    # ── TX キューを全部送信 ──────────────────
                    self._flush_tx_queue()

                    # ── 状態ポーリング ───────────────────────
                    self.ser.write(b'?')

                    # 受信データをためてから処理（ノンブロッキング read）
                    time.sleep(0.08)
                    waiting = self.ser.in_waiting
                    if waiting:
                        rx_buf += self.ser.read(waiting).decode('utf-8', errors='ignore')

                # 改行で切り出して処理
                while '\n' in rx_buf:
                    line, rx_buf = rx_buf.split('\n', 1)
                    line = line.strip()
                    if line:
                        self._handle_grbl_line(line)

            except serial.SerialException:
                # USB切断（プラズマノイズで多発しやすい）を検知して表示する。
                # ユーザー操作による切断(_disconnect)なら polling=False なので黙って終了
                if self.polling:
                    self.root.after(0, self._on_serial_lost)
                break
            except Exception:
                rx_buf = ''

            time.sleep(0.42)


    def _parse_position(self, resp):
        m = re.search(r'[MW]Pos:([-\d.]+),([-\d.]+),?([-\d.]*)', resp)
        if m:
            px_, py_ = float(m.group(1)), float(m.group(2))
            z = float(m.group(3)) if m.group(3) else None
            # X/Y入れ替え設定がONの間は、GRBLが返す実位置(物理軸)も
            # 入れ替えてソフト内部（論理軸＝DXF基準）の座標として扱う
            if self.swap_xy_axes.get():
                x, y = py_, px_
            else:
                x, y = px_, py_
            self.torch_x, self.torch_y = x, y
            if z is not None:
                self.torch_z = z
            self.root.after(0, lambda: self._update_torch_display(x, y, z))
        if resp and not resp.startswith('<'):
            self.root.after(0, lambda r=resp: self._log(f'<<< {r}', 'recv'))

    # ------------------------------------------------------------------ helpers
    def _change_step(self, delta):
        try:
            val = float(self.jog_step.get()) + delta
            val = max(0.1, val)
            self.jog_step.set(f'{val:.0f}' if val >= 1 else f'{val:.1f}')
        except ValueError:
            self.jog_step.set('10')

    def _change_step_z(self, delta):
        try:
            val = float(self.jog_step_z.get()) + delta
            val = max(0.01, val)
            self.jog_step_z.set(f'{val:.0f}' if val >= 1 else f'{val:.2f}')
        except ValueError:
            self.jog_step_z.set('0.5')

    # ------------------------------------------------------------------ jog / machine
    _JOG_MIN_INTERVAL = 0.15   # 最小ジョグ間隔(秒) — これより速い連打は無視

    def _jog(self, dx, dy, dz=0, big=False, zbig=False):
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning('警告', '先に接続してください')
            return

        # 連打レート制限
        now = time.monotonic()
        if now - getattr(self, '_last_jog_time', 0) < self._JOG_MIN_INTERVAL:
            return
        self._last_jog_time = now

        step = float(self.jog_step_big.get()) if big else float(self.jog_step.get())
        speed = int(float(self.jog_speed.get()))
        if dz and not dx and not dy:
            # Zだけ動かすときは、Z専用の速度を使う（未入力・不正ならXY速度）
            try:
                speed = int(float(self.jog_speed_z.get()))
            except (ValueError, AttributeError):
                pass
        axis = ''
        if dx:
            axis += f' X{dx * step:.3f}'
        if dy:
            axis += f' Y{dy * step:.3f}'
        if dz:
            try:
                z_step = float(self.jog_step_z_big.get() if zbig else self.jog_step_z.get())
            except (ValueError, AttributeError):
                z_step = step
            axis += f' Z{dz * z_step:.3f}'
        if not axis:
            return
        self._send_serial(f'$J=G21 G91{axis} F{speed}')

    def _goto_origin(self):
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning('警告', '先に接続してください')
            return
        self._send_serial('G90 G0 X0 Y0')

    def _layout_bounds(self, margin=0.0):
        """全DXFパスの表示点から外接矩形 (xmin, ymin, xmax, ymax) を返す。
        margin だけ四方に広げる（外形リードインのはみ出し分）。パス無しならNone。"""
        xs, ys = [], []
        for entry in self.dxf_entries:
            ox, oy = entry['offset_x'], entry['offset_y']
            for path in entry['paths']:
                for p in path.get_display_points():
                    xs.append(p[0] + ox)
                    ys.append(p[1] + oy)
        if not xs:
            return None
        return (min(xs) - margin, min(ys) - margin,
                max(xs) + margin, max(ys) + margin)

    def _cut_origin_point(self):
        """「現在位置を起点に切断」で基準にする角の座標 (x, y) を返す。
        cut_origin_corner（左下/右下/左上/右上）で選ぶ。パス無しならNone。
        外接矩形はリードイン分だけ広げてあるので、鉄板の角にこの点を合わせれば
        リードインを含む全体がその角より内側（切断は+方向）に必ず収まる。"""
        try:
            margin = float(self.lead_in_length.get())
        except (ValueError, AttributeError):
            margin = 0.0
        b = self._layout_bounds(margin)
        if b is None:
            return None
        xmin, ymin, xmax, ymax = b
        corner = self.cut_origin_corner.get()
        cx = xmax if '右' in corner else xmin
        cy = ymax if '上' in corner else ymin
        return (cx, cy)

    def _height_map_guide_targets(self):
        """高さマップのガイド測定用に、DXF全体の外接矩形の四隅＋中央を
        5点、実際の切断（G92で現在のトーチ位置=選んだ角、とする変換）と
        同じ座標変換で機械座標に変換して返す。
        戻り値: ([(label, mx, my), ...], None) か (None, エラーメッセージ)。"""
        if not self.dxf_entries:
            return None, 'DXFファイルを先に読み込んでください'
        if not self.cut_from_current_pos.get():
            return None, ('「現在のトーチ位置を起点に切断」にチェックを入れ、\n'
                          '切断で使う角にトーチを合わせてからやり直してください')
        origin = self._cut_origin_point()
        if origin is None:
            return None, '基準点が計算できませんでした'
        try:
            margin = float(self.lead_in_length.get())
        except (ValueError, AttributeError):
            margin = 0.0
        b = self._layout_bounds(margin)
        if b is None:
            return None, '図形の範囲が計算できませんでした'
        xmin, ymin, xmax, ymax = b
        fx, fy = origin
        # 現在のトーチ物理位置 = 選んだ角(fx,fy) となる変換
        # （_send_gcodeのG92適用時と同じ式）
        wx, wy = self.torch_x - fx, self.torch_y - fy

        # 1番＝起点にした角、2〜4番はそこから時計回りに隣の角へ、5番＝中央
        corner_coords = {
            '左上': (xmin, ymax), '右上': (xmax, ymax),
            '右下': (xmax, ymin), '左下': (xmin, ymin),
        }
        CW_ORDER = ['左上', '右上', '右下', '左下']   # この並びが時計回り
        origin_label = self.cut_origin_corner.get()
        start_idx = CW_ORDER.index(origin_label) if origin_label in CW_ORDER else 0
        ordered_labels = [CW_ORDER[(start_idx + i) % 4] for i in range(4)]
        local_pts = [(lbl, *corner_coords[lbl]) for lbl in ordered_labels]
        local_pts.append(('中央', (xmin + xmax) / 2, (ymin + ymax) / 2))
        return [(label, lx + wx, ly + wy) for label, lx, ly in local_pts], None

    def _frame_test_run(self):
        """切断範囲の外枠をトーチOFFのままなぞる試走。
        鉄板のどのあたりを使うかを切断前に確認するための機能。"""
        if not self.dxf_entries:
            messagebox.showwarning('警告', 'DXFファイルを先に開いてください')
            return
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning('警告', '先に接続してください')
            return
        if self.streaming:
            messagebox.showwarning('警告', '切断中は実行できません')
            return

        xs, ys = [], []
        for entry in self.dxf_entries:
            ox, oy = entry['offset_x'], entry['offset_y']
            for path in entry['paths']:
                for p in path.get_display_points():
                    xs.append(p[0] + ox)
                    ys.append(p[1] + oy)
        if not xs:
            messagebox.showwarning('警告', 'なぞれるパスがありません')
            return

        # 外形のピアスはbboxの外側に入るため、リードイン分の余白を持たせる
        try:
            margin = float(self.lead_in_length.get())
        except ValueError:
            margin = 0.0
        xmin, xmax = min(xs) - margin, max(xs) + margin
        ymin, ymax = min(ys) - margin, max(ys) + margin

        try:
            speed = int(float(self.jog_speed.get()))
        except ValueError:
            speed = 2000

        cmds = ['M5',
                'G21 G90',
                f'G0 X{xmin:.3f} Y{ymin:.3f}',
                f'G1 X{xmax:.3f} Y{ymin:.3f} F{speed}',
                f'G1 X{xmax:.3f} Y{ymax:.3f}',
                f'G1 X{xmin:.3f} Y{ymax:.3f}',
                f'G1 X{xmin:.3f} Y{ymin:.3f}',
                'G0 X0 Y0']

        if self.cut_from_current_pos.get():
            # 本番と同じく「現在のトーチ位置＝図形の選んだ角」の座標系で枠をなぞり、
            # 最後はG92を解除してから真の原点へ戻る（_send_gcodeと同じ手順）
            origin = self._cut_origin_point()
            if origin is None:
                messagebox.showwarning('警告', '基準点が計算できませんでした')
                return
            fx, fy = origin
            cmds = ([f'G92 X{fx:.3f} Y{fy:.3f}'] + cmds[:-1]
                    + ['G92.1', 'G0 X0 Y0'])

        self._log(f'⬜ フレーム試走: X {xmin:.1f}〜{xmax:.1f}  '
                  f'Y {ymin:.1f}〜{ymax:.1f}  '
                  f'(余白{margin:.1f}mm, F{speed})', 'info')
        for c in cmds:
            self._send_serial(c)

    def _unlock(self):
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning('警告', '先に接続してください')
            return
        self._send_serial('$X')
        self.conn_status.config(text='アラーム解除済み', foreground='green')

    def _home(self):
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning('警告', '先に接続してください')
            return
        if messagebox.askyesno('確認', '原点復帰を実行します ($H)\nホーミングスイッチが必要です。よろしいですか？'):
            self._send_serial('$H')

    def _set_origin(self):
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning('警告', '先に接続してください')
            return
        self._send_serial('G92 X0 Y0')
        self.torch_x = 0.0
        self.torch_y = 0.0
        self.root.after(0, lambda: self._update_torch_display(0.0, 0.0))
        messagebox.showinfo('完了', '現在位置を作業原点 (0, 0) に設定しました')

    def _feed_hold(self):
        self._send_realtime(b'!')

    def _resume(self):
        self._send_realtime(b'~')

    # ノイズで破損した行をスキップしてよいのは「XY平面の移動だけの行」に限る。
    # G90/G91/G92(座標系)・Z移動・M系(トーチ)・G4(待機)・$系は、
    # 1行欠けると以降の座標やトーチ状態が全部狂うためスキップ禁止。
    _SKIPPABLE_RE = re.compile(
        r'^(?:G0?[0123]\s*)?(?:[XYIJF]-?\d+\.?\d*\s*)+$')

    def _is_skippable_line(self, line):
        """破損時にスキップしても安全な行か（XY移動のみの行だけTrue）"""
        return bool(self._SKIPPABLE_RE.match(line.strip().upper()))

    # ------------------------------------------------------------------ GRBL設定 バックアップ/復元
    def _print_grbl_reference(self):
        """GRBL設定の「項目・意味・正常値」を印刷用HTMLにしてブラウザで開く。
        基板には何も送らない（$$の自動送信はしない方針）。直近に読んだ$$が
        あれば「今の値」欄を付け、正常値と違う行を赤くする。"""
        import tempfile
        import subprocess
        import webbrowser
        import grbl_reference
        try:
            page = grbl_reference.build_html(self._grbl_settings)
            tmp = tempfile.gettempdir()
            html_path = os.path.join(tmp, 'plasma_cam_grbl_settings.html')
            pdf_path = os.path.join(tmp, 'plasma_cam_grbl_settings.pdf')
            with open(html_path, 'w', encoding='utf-8') as f:
                f.write(page)
        except Exception as e:
            messagebox.showerror('エラー', f'一覧の作成に失敗しました:\n{e}')
            return
        with_cur = '（今の値つき）' if self._grbl_settings else \
            '。今の値も載せたいときは、先にコンソールに $$ を送ってから押してください'

        # Edgeで直接PDFにする（A4横1枚に固定される）。時間がかかるので別スレッドで行い、
        # Edgeが無い・失敗したときは、ブラウザでHTMLを開く
        def worker():
            ok = False
            for exe in (r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe',
                        r'C:\Program Files\Microsoft\Edge\Application\msedge.exe',
                        r'C:\Program Files\Google\Chrome\Application\chrome.exe'):
                if not os.path.exists(exe):
                    continue
                try:
                    if os.path.exists(pdf_path):
                        os.remove(pdf_path)
                    subprocess.run(
                        [exe, '--headless=new', '--disable-gpu', '--no-pdf-header-footer',
                         f'--print-to-pdf={pdf_path}', 'file:///' + html_path.replace('\\', '/')],
                        timeout=30, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
                    ok = os.path.exists(pdf_path)
                except Exception:
                    ok = False
                if ok:
                    break

            def done():
                if ok:
                    os.startfile(pdf_path)
                    self._log(f'🖨 GRBL設定一覧のPDFを開きました{with_cur}', 'info')
                else:
                    webbrowser.open('file:///' + html_path.replace('\\', '/'))
                    self._log(f'🖨 GRBL設定一覧を開きました（PDF化できなかったためブラウザ表示。'
                              f'印刷は横向き・余白最小で）{with_cur}', 'info')
            self.root.after(0, done)

        self._log('🖨 GRBL設定一覧を作成中…', 'info')
        threading.Thread(target=worker, daemon=True).start()

    def _read_grbl_settings(self, timeout=2.0):
        """$$ を送って現在のGRBL設定を {番号:値} で読み取る。
        バックグラウンドスレッドから呼ぶこと（最大 timeout 秒ブロックする）。
        読めなければ空dict。"""
        self._grbl_settings = {}
        self._settings_capture = True
        try:
            self._send_serial('$$')
            deadline = time.monotonic() + timeout
            last_n, stable = -1, 0
            while time.monotonic() < deadline:
                time.sleep(0.1)
                n = len(self._grbl_settings)
                if n > 0 and n == last_n:
                    stable += 1
                    if stable >= 4:      # 0.4秒増えなければ受信完了とみなす
                        break
                else:
                    stable = 0
                last_n = n
        finally:
            self._settings_capture = False
        return dict(self._grbl_settings)

    @staticmethod
    def _grbl_diff(backup, cur):
        """バックアップと現在値の差分 {番号:(正しい値, 今の値)} を返す。"""
        return {k: (backup[k], cur.get(k, '(無し)'))
                for k in backup if cur.get(k) != backup[k]}

    def _grbl_backup(self):
        """現在のGRBL設定を「正しい設定」としてファイルに保存する。"""
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning('警告', '先に接続してください')
            return
        if self.streaming:
            return
        if not messagebox.askyesno(
                '確認',
                '今のGRBL設定を「正しい設定」として保存します。\n\n'
                '※ $$ の値が正常なことを確認してから実行してください。\n'
                '（この保存値が、あとで復元するときの基準になります）'):
            return
        threading.Thread(target=self._grbl_backup_thread, daemon=True).start()

    def _grbl_backup_thread(self):
        vals = self._read_grbl_settings()
        if not vals:
            self.root.after(0, lambda: messagebox.showerror(
                'エラー', 'GRBL設定を読み取れませんでした。\n接続を確認してください。'))
            return
        try:
            settings_manager.save_grbl(vals)
        except Exception as e:
            self.root.after(0, lambda m=str(e): messagebox.showerror('エラー', f'保存に失敗しました:\n{m}'))
            return
        self.root.after(0, lambda n=len(vals):
                        self._log(f'💾 GRBL設定をバックアップしました（{n}項目）', 'info'))
        self.root.after(0, lambda n=len(vals): messagebox.showinfo(
            '完了', f'GRBL設定を保存しました（{n}項目）。\n'
                    'この値が今後の復元の基準になります。'))

    def _grbl_check_restore(self):
        """現在のGRBL設定をバックアップと照合し、違えば復元を提案する（手動）。"""
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning('警告', '先に接続してください')
            return
        if self.streaming:
            return
        backup = settings_manager.load_grbl()
        if not backup:
            messagebox.showwarning(
                'バックアップ無し',
                'まだ保存された設定がありません。\n'
                '先に「GRBL設定を保存（バックアップ）」を実行してください。')
            return
        threading.Thread(target=self._grbl_check_thread, args=(backup,), daemon=True).start()

    def _grbl_check_thread(self, backup):
        cur = self._read_grbl_settings()
        if not cur:
            self.root.after(0, lambda: messagebox.showerror(
                'エラー', 'GRBL設定を読み取れませんでした。'))
            return
        diffs = self._grbl_diff(backup, cur)
        self.root.after(0, lambda d=diffs: self._grbl_diffs_result(d))

    def _grbl_diffs_result(self, diffs):
        if not diffs:
            self._log('✅ GRBL設定は正常です（バックアップと一致）', 'info')
            messagebox.showinfo('チェック完了',
                                'GRBL設定はバックアップと一致しています。正常です。')
            return
        detail = '\n'.join(f'  ${k}:  今={bad}  →  正={good}'
                           for k, (good, bad) in sorted(diffs.items(), key=lambda x: int(x[0])))
        self._log(f'⚠ GRBL設定が {len(diffs)}項目 変化しています', 'error')
        if messagebox.askyesno(
                '設定が変化しています',
                f'次の設定がバックアップと違います:\n\n{detail}\n\n'
                '正しい値に復元しますか？'):
            self._grbl_restore(diffs)
            self._log(f'♻ GRBL設定を復元しました（{len(diffs)}項目）。$$ で確認できます', 'info')
            messagebox.showinfo('復元', '復元コマンドを送信しました。\n'
                                        '「GRBL設定チェック」を再実行すると確認できます。')

    def _grbl_restore(self, diffs):
        """差分のあった設定だけ、保存された正しい値に書き戻す。"""
        for k, (good, _bad) in diffs.items():
            self._send_serial(f'${k}={good}')

    # ------------------------------------------------------------------ 高さマップ（不陸補正）
    def _interpolate_height(self, mx, my):
        """登録した測定点(機械座標)から、逆距離加重法(IDW)で
        (mx, my)位置の高さを補間する。測定点が無ければNone。"""
        pts = self.height_map_points
        if not pts:
            return None
        for px_, py_, pz_ in pts:
            if (mx - px_) ** 2 + (my - py_) ** 2 < 1e-6:
                return pz_
        # 3点以上あれば、まず全体の傾き（平面 z=a+bx+cy）を当てはめ、
        # 平面とのずれ（残差）だけを距離の逆数で補う。IDWだけだと測定点の
        # 近くで高さが平らになり、傾いたテーブルで点の間の高さが大きくずれる
        plane = self._fit_height_plane(pts)
        if plane is None:
            weights = [1.0 / ((mx - px_) ** 2 + (my - py_) ** 2) for px_, py_, _ in pts]
            wsum = sum(weights)
            return sum(w * pz_ for w, (_, _, pz_) in zip(weights, pts)) / wsum
        a, b, c = plane
        weights = [1.0 / ((mx - px_) ** 2 + (my - py_) ** 2) for px_, py_, _ in pts]
        wsum = sum(weights)
        resid = sum(w * (pz_ - (a + b * px_ + c * py_))
                    for w, (px_, py_, pz_) in zip(weights, pts)) / wsum
        return a + b * mx + c * my + resid

    @staticmethod
    def _fit_height_plane(pts):
        """測定点に最小二乗で平面 z=a+bx+cy を当てはめて (a,b,c) を返す。
        3点未満・一直線上など解けないときは None。"""
        if len(pts) < 3:
            return None
        n = float(len(pts))
        sx = sum(p[0] for p in pts); sy = sum(p[1] for p in pts)
        sz = sum(p[2] for p in pts)
        sxx = sum(p[0] * p[0] for p in pts); syy = sum(p[1] * p[1] for p in pts)
        sxy = sum(p[0] * p[1] for p in pts)
        sxz = sum(p[0] * p[2] for p in pts); syz = sum(p[1] * p[2] for p in pts)
        # 正規方程式 [[n,sx,sy],[sx,sxx,sxy],[sy,sxy,syy]] [a,b,c] = [sz,sxz,syz]
        m = [[n, sx, sy, sz], [sx, sxx, sxy, sxz], [sy, sxy, syy, syz]]
        for col in range(3):
            piv = max(range(col, 3), key=lambda r: abs(m[r][col]))
            if abs(m[piv][col]) < 1e-9:
                return None
            m[col], m[piv] = m[piv], m[col]
            for r in range(3):
                if r != col:
                    k = m[r][col] / m[col][col]
                    m[r] = [m[r][j] - k * m[col][j] for j in range(4)]
        return m[0][3] / m[0][0], m[1][3] / m[1][1], m[2][3] / m[2][2]

    def _apply_height_compensation(self, lines, warp_origin_x, warp_origin_y,
                                    start_x, start_y, start_z):
        """不陸補正: 板の各測定点の高さの差に応じて、各発火(M3)の直前に
        絶対移動でZを補正する行を挿入する。

        補正の基準は「送信開始位置(start_x, start_y)での高さ」とし、
        そこでの補正量が0になるようにする（測定点が送信開始位置だけの
        場合は何も変わらない、既存動作と一致させるため）。
        Gコード中のZ移動は全て相対移動(G91 / G0 Z.. / G90の3行)なので、
        その実行を1行ずつ追跡して「今の絶対Z」を把握しながら、
        発火の直前にだけ絶対移動で補正を割り込ませる
        （発火前＝トーチは既に退避高さにいる安全なタイミングのため）。"""
        if not self.height_map_points:
            return lines

        base_h = self._interpolate_height(start_x, start_y)
        if base_h is None:
            return lines
        # 補正は「送信時のトーチが、開始位置で切るのにちょうどいい高さにある」前提。
        # ずれの確認用に、開始位置でのトーチの板からの高さを表示する
        self._log(f'📏 高さマップ: 開始位置の板の高さ {base_h:.3f} / トーチ {start_z:.3f}'
                  f'（板から {start_z - base_h:.2f}mm）', 'info')

        # 切断中のZ追従: 直線を分ける最大の長さ(mm)と、1区間でZを変える最大量(mm)
        FOLLOW_MAX_LEN = 10.0
        FOLLOW_MAX_DZ = 0.3

        out = []
        wo_x, wo_y = warp_origin_x, warp_origin_y   # 作業座標→機械座標の足し込み量
        cur_wx, cur_wy = start_x - wo_x, start_y - wo_y
        cur_z = start_z
        applied_offset = 0.0   # 今cur_zに加算済みの補正量（基準位置からの高さの差）
        applied_count = 0      # 着火前に補正した回数
        follow_count = 0       # 切断中にZを追従させた行数
        in_cut = False         # M3〜M5の間（トーチ点灯中）
        n = len(lines)

        def offset_at(wx, wy):
            """作業座標(wx,wy)での、基準位置からの板の高さの差"""
            h = self._interpolate_height(wx + wo_x, wy + wo_y)
            return applied_offset if h is None else h - base_h

        i = 0
        while i < n:
            line = lines[i]
            s = line.strip()

            if s == 'G91' and i + 2 < n and lines[i + 2].strip() == 'G90':
                mz = re.match(r'^G0 Z(-?[\d.]+)$', lines[i + 1].strip())
                if mz:
                    cur_z += float(mz.group(1))

            # G92.1以降の座標は、作業原点の解除後なので機械座標そのもの
            if s == 'G92.1':
                cur_wx, cur_wy = cur_wx + wo_x, cur_wy + wo_y
                wo_x = wo_y = 0.0

            prev_wx, prev_wy = cur_wx, cur_wy
            mx = re.search(r'X(-?[\d.]+)', line)
            my = re.search(r'Y(-?[\d.]+)', line)
            new_wx = float(mx.group(1)) if mx else cur_wx
            new_wy = float(my.group(1)) if my else cur_wy
            is_xy_move = bool(mx or my)

            handled = False
            if in_cut and is_xy_move and re.match(r'^G0?1\b', s):
                # 切断の直線: 板の高さの変化に合わせてZも一緒に動かす。
                # 長い線や傾きの急な所は途中で分け、Zが急に動かないようにする
                nominal = cur_z - applied_offset
                off_end = offset_at(new_wx, new_wy)
                seg = math.hypot(new_wx - prev_wx, new_wy - prev_wy)
                steps = max(1, math.ceil(seg / FOLLOW_MAX_LEN),
                            math.ceil(abs(off_end - applied_offset) / FOLLOW_MAX_DZ))
                fm = re.search(r'F[\d.]+', s)
                for k in range(1, steps):
                    t = k / steps
                    px = prev_wx + (new_wx - prev_wx) * t
                    py = prev_wy + (new_wy - prev_wy) * t
                    zk = nominal + offset_at(px, py)
                    out.append(f'G1 X{px:.3f} Y{py:.3f} Z{zk:.3f}'
                               + (f' {fm.group(0)}' if fm else ''))
                out.append(f'{s} Z{nominal + off_end:.3f}')
                applied_offset = off_end
                cur_z = nominal + off_end
                follow_count += 1
                handled = True
            elif in_cut and is_xy_move and re.match(r'^G0?[23]\b', s):
                # 切断の円弧: 終点の高さに合わせたZを付ける（らせん状に動く）
                nominal = cur_z - applied_offset
                off_end = offset_at(new_wx, new_wy)
                out.append(f'{s} Z{nominal + off_end:.3f}')
                applied_offset = off_end
                cur_z = nominal + off_end
                follow_count += 1
                handled = True
            elif not in_cut and is_xy_move and re.match(r'^G0?0\b', s):
                # 移動中の早送り: 行き先の板が今より高いなら、動く前に先にZを上げる
                # （動いた後に上げると、移動中にトーチが板に当たるため）
                off_t = offset_at(new_wx, new_wy)
                d = off_t - applied_offset
                if d > 1e-6:
                    cur_z += d
                    applied_offset = off_t
                    out.append('G90')
                    out.append(f'G0 Z{cur_z:.3f}')

            # M3(着火)だけを対象にする。startswith('M3')だとジョブ末尾のM30まで
            # 着火と見なし、終了位置の座標で誤った補正を入れてしまう
            if re.match(r'^M3(\s|$)', s):
                machine_x = new_wx + wo_x
                machine_y = new_wy + wo_y
                offset = offset_at(new_wx, new_wy)
                # 今の補正量との差だけ動かす（発火を重ねても積み上がらない）
                delta = offset - applied_offset
                if abs(delta) > 1e-6:
                    cur_z += delta
                    applied_offset = offset
                    out.append('G90')
                    out.append(f'G0 Z{cur_z:.3f}')
                applied_count += 1
                self._log(
                    f'📏 高さ補正: X{machine_x:.1f} Y{machine_y:.1f} '
                    f'補正{offset:+.3f}mm → Z{cur_z:.3f}', 'info')
                in_cut = True
            elif s == 'M5':
                in_cut = False

            # ジョブ終了時は、補正で加算したぶんを戻して開始時の高さにする
            # （戻さないと、実行するたびにZが補正量だけずれたまま終わる）
            if s == 'M30' and abs(applied_offset) > 1e-6:
                out.append('G90')
                out.append(f'G0 Z{cur_z - applied_offset:.3f}')

            if not handled:
                out.append(line)
            cur_wx, cur_wy = new_wx, new_wy
            i += 1

        self._log(f'📏 高さマップ: 着火前の補正 {applied_count}回、'
                  f'切断中のZ追従 {follow_count}行', 'info')

        return out

    def show_height_map_window(self):
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning('警告', '先に接続してください')
            return
        HeightMapWindow(self.root, self)

    # ------------------------------------------------------------------ G-code streaming
    def _send_gcode(self):
        if not self.dxf_entries:
            messagebox.showwarning('警告', 'DXFファイルを先に開いてください')
            return
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning('警告', '先に接続してください')
            return
        if self.streaming:
            return
        if not self._thickness_var.get().strip():
            if not messagebox.askyesno(
                    '確認',
                    '板厚が選択されていません。\n'
                    'カット速度・ピアス待機が板厚に合っていない可能性があります。\n'
                    'このまま送信しますか？'):
                return
        try:
            settings = self._get_settings()
        except ValueError:
            messagebox.showerror('エラー', '設定値に無効な数値があります')
            return
        if not messagebox.askyesno('確認', 'Gコードを機械に送信します。\nよろしいですか？'):
            return

        # 送信直前のトーチ物理位置を記録しておき、走行終了後にここへ戻す
        start_x, start_y, start_z = self.torch_x, self.torch_y, self.torch_z

        gcode = self._build_gcode(settings)
        lines = []
        for l in gcode.split('\n'):
            stripped = l.strip()
            if not stripped or stripped.startswith(';'):
                continue
            if ';' in stripped:
                stripped = stripped[:stripped.index(';')].strip()
            if stripped:
                lines.append(stripped)

        # ストリーミング開始前にTXキューを空にする（残留ジョグコマンドを捨てる）
        while not self._tx_queue.empty():
            try: self._tx_queue.get_nowait()
            except queue.Empty: break

        # 現在位置を起点に切断する場合:
        # 図形全体の外接矩形の「選んだ角」を基準点とし、
        # 「現在のトーチ物理位置 = その角」となるようG92で作業原点を設定する。
        # こうすると鉄板の角にトーチを合わせるだけで、切断が必ず内側(+方向)に
        # 収まり、材料の無駄が出ない。座標値は変更しないのでマイナス移動も無い。
        warp_origin_x, warp_origin_y = 0.0, 0.0
        if self.cut_from_current_pos.get():
            origin = self._cut_origin_point()
            if origin is not None:
                fx, fy = origin
                # G92 X{fx} Y{fy} は「今の機械座標(start_x,start_y) = 作業座標(fx,fy)」
                # という意味。作業座標wxに対応する機械座標は
                # wx + (start_x - fx) であり、+fx ではない
                # （2026-07-28: ここが+fxになっていたバグを修正。
                #   安全範囲が実際とズレて誤検知を起こしていた可能性が高い）
                warp_origin_x, warp_origin_y = start_x - fx, start_y - fy
                # 先頭に G92 を追加（現在トーチ位置 = 図形の選んだ角）
                lines = [f'G92 X{fx:.3f} Y{fy:.3f}'] + lines
                # 末尾の「G0 X0 Y0」（ホーム移動）の前に G92.1 を挿入する。
                # G92 が有効なままだと G0 X0 Y0 がマシン座標の負の位置に移動し
                # ソフトリミット error:15 が発生するため、G92 オフセットを解除してから
                # 真のマシン原点へ戻す。
                for i in range(len(lines) - 1, -1, -1):
                    if lines[i].strip().upper() == 'G0 X0 Y0':
                        lines.insert(i, 'G92.1')
                        break
                self.torch_x = fx
                self.torch_y = fy
                self.root.after(0, lambda: self._update_torch_display(fx, fy))

        # 走行終了後、原点(0,0)ではなく送信直前の物理位置へ戻す。
        # （G92使用時はG92.1で解除済みなので、ここは真のマシン座標で良い）
        for i in range(len(lines) - 1, -1, -1):
            if lines[i].strip().upper() == 'G0 X0 Y0':
                lines[i] = f'G0 X{start_x:.3f} Y{start_y:.3f}'
                break

        # 高さマップ（不陸補正）: 測定点が登録されていれば、各発火の直前に
        # その場所の高さに合わせたZ補正を割り込ませる
        if self.height_map_enabled.get():
            lines = self._apply_height_compensation(
                lines, warp_origin_x, warp_origin_y, start_x, start_y, start_z)

        # 座標ワープ検知用の安全範囲（作業図形のbbox + 余裕）を計算する。
        # GRBLの通信にはチェックサムが無く、ノイズで座標の数値が化けても
        # 文法上は正常な行としてそのまま実行されてしまう。実際の位置が
        # この範囲を大きく外れたら異常とみなしてストリーミングを中断する。
        xs, ys = [start_x], [start_y]  # 末尾の開始位置への復帰も許容範囲に含める
        for entry in self.dxf_entries:
            ox, oy = entry['offset_x'], entry['offset_y']
            for path in entry['paths']:
                for p in path.get_display_points():
                    xs.append(p[0] + ox + warp_origin_x)
                    ys.append(p[1] + oy + warp_origin_y)
        try:
            warp_margin = float(self.lead_in_length.get()) + 50.0
        except ValueError:
            warp_margin = 50.0
        safe_bounds = (min(xs) - warp_margin, max(xs) + warp_margin,
                       min(ys) - warp_margin, max(ys) + warp_margin)

        # GRBL設定の自動照合・自動書き込みはしない（2026-07-21変更）。
        # 設定確認は設定タブの「🔍設定チェック/復元」ボタンをユーザーが
        # 明示的に押したときだけ行う。ここではそのまま送信する。
        self.send_btn.config(state=tk.DISABLED)
        self._begin_stream(lines, safe_bounds)

    def _begin_stream(self, lines, safe_bounds=None):
        """GRBLアラーム解除($X)を先頭に付けてストリーミングを開始する。"""
        lines = ['$X', ''] + lines
        self.streaming = True
        self.send_btn.config(state=tk.DISABLED)
        threading.Thread(target=self._stream_thread, args=(lines, safe_bounds), daemon=True).start()

    def _stream_thread(self, lines, safe_bounds=None):
        """GRBLバッファ充填方式ストリーミング (128バイトバッファ活用)"""
        GRBL_BUF = 128
        total = len(lines)
        sent_count = 0      # 送信済み行数
        ack_count  = 0      # ok受信済み行数
        buf_used   = 0      # バッファ使用量(バイト)
        line_lens  = []     # 各行のバイト数
        error_msg  = None
        timeout_count = 0   # 連続タイムアウト回数
        error_skip_count = 0  # 連続でスキップした行数（ok受信でリセット）
        skipped_total = 0     # ジョブ全体でスキップした行数（完了報告用）
        MAX_ERROR_SKIP = 5    # 連続でこれを超えたら異常と判断して停止
        POSCHECK_SEC = 3.0  # 座標ワープ検知の?問い合わせ間隔（秒）。
                            # 行数基準だと、細かい線分が大量にある図形で
                            # ?を異常な頻度で送ってしまい、それ自体が通信の
                            # 負荷になっていた可能性があるため時間基準にした
        last_poscheck_time = time.monotonic()
        warp_strike = 0          # 範囲外が連続した回数（移動中の一時的なズレを区別するため）
        WARP_STRIKE_LIMIT = 2    # これ以上連続したら異常と判断

        self.ser.timeout = 2  # ストリーミング中は少し長め
        self.ser.reset_input_buffer()  # 残留データをクリア（ポーリング応答など）

        # 送信するGコードの先頭20行をコンソールに表示（デバッグ用）
        preview = '\n'.join(f'  [{i+1}] {l}' for i, l in enumerate(lines[:20]))
        self.root.after(0, lambda p=preview:
                        self._log(f'📤 送信開始 (全{total}行):\n{p}', 'info'))

        try:
            while ack_count < total:
                if not self.streaming:
                    break

                # バッファに余裕があれば次の行を送信
                while sent_count < total:
                    line = self._prepare_line_for_serial(lines[sent_count])
                    encoded = (line + '\n').encode()
                    ln = len(encoded)
                    if buf_used + ln > GRBL_BUF and line_lens:
                        break  # バッファが埋まるので待つ
                    with self.serial_lock:
                        self.ser.write(encoded)
                    line_lens.append(ln)
                    buf_used += ln
                    sent_count += 1

                # 座標ワープ検知: 一定時間ごとに?で実位置を問い合わせる
                # （?はGRBLのリアルタイムコマンドでバッファを消費しない。
                #   行数基準だと細かい線分の多い図形で送りすぎてしまうため
                #   時間基準にしている）
                now_mono = time.monotonic()
                if (safe_bounds is not None
                        and now_mono - last_poscheck_time >= POSCHECK_SEC):
                    last_poscheck_time = now_mono
                    try:
                        with self.serial_lock:
                            self.ser.write(b'?')
                    except Exception:
                        pass

                # GRBLからの応答を1行読む
                with self.serial_lock:
                    resp = self.ser.readline().decode('utf-8', errors='ignore').strip()

                if not resp:
                    timeout_count += 1
                    # 応答が2回連続(約4秒)途絶えたら ? で生存確認する。
                    # 長い直線切断中やHold中は ok が数十秒来ないことがあり、
                    # 従来はそれだけで30秒タイムアウト停止していた。
                    # 動いていれば <Run...> 等が返り、誤停止を防げる。
                    if timeout_count >= 2:
                        try:
                            with self.serial_lock:
                                self.ser.write(b'?')
                        except Exception:
                            pass
                    waiting = self.ser.in_waiting
                    if timeout_count == 5:
                        self.root.after(0, lambda n=ack_count, s=sent_count, w=waiting:
                                        self._log(
                                            f'⚠️ GRBL応答なし(10秒): ok受信済={n}件, 送信済={s}行, '
                                            f'受信バッファ={w}bytes', 'error'))
                    elif timeout_count == 15:
                        # 30秒経っても応答なし → 強制停止
                        error_msg = f'GRBL応答タイムアウト(30秒): ok受信={ack_count}/{total}行'
                        self.root.after(0, lambda n=ack_count, t=total:
                                        self._log(
                                            f'🔴 タイムアウト強制停止: ok受信={n}/{t}行\n'
                                            f'  → USBケーブルまたはGRBL接続を確認してください', 'error'))
                        break
                    continue
                prev_timeouts = timeout_count   # 直前まで応答が途絶えていたか
                timeout_count = 0

                r_low = resp.lower()

                if r_low.startswith('ok'):
                    if line_lens:
                        buf_used -= line_lens.pop(0)
                    ack_count += 1
                    error_skip_count = 0   # 正常応答が来たら連続カウントを戻す
                    pct = int(ack_count / total * 100)
                    self.root.after(0, lambda v=pct: self.progress.configure(value=v))
                    # 節目ごとに進捗をコンソールに表示
                    if ack_count % 50 == 0 or ack_count == total:
                        self.root.after(0, lambda n=ack_count, t=total:
                                        self._log(f'  ✓ {n}/{t} 行完了', 'info'))

                elif r_low.startswith('error'):
                    err_line = lines[ack_count] if ack_count < total else '?'
                    # XY移動だけの行はノイズによる1行破損とみなして
                    # スキップし切断を続行する（軌跡が僅かに直線化するだけ）。
                    # それ以外（トーチ制御M3/M5・待機G4・座標系G90/G91/G92・
                    # Z移動・$系）は1行欠けると以降の高さ/座標/トーチ状態が
                    # 全部狂うため必ず停止する。
                    skippable = self._is_skippable_line(err_line)
                    error_skip_count += 1
                    if skippable and error_skip_count <= MAX_ERROR_SKIP:
                        skipped_total += 1
                        if line_lens:
                            buf_used -= line_lens.pop(0)
                        ack_count += 1
                        self.root.after(0, lambda r=resp, l=err_line, n=ack_count:
                                        self._log(
                                            f'⚠️ 行{n}が通信ノイズで破損 ({r}) → '
                                            f'スキップして続行: {l}', 'error'))
                        continue
                    ctx_start = max(0, ack_count - 2)
                    ctx_end   = min(total, ack_count + 3)
                    ctx = '\n'.join(
                        f'  {">>>" if i == ack_count else "   "} [{i+1}] {lines[i]}'
                        for i in range(ctx_start, ctx_end))
                    reason = (f'エラーが連続{MAX_ERROR_SKIP}回を超えたため停止しました'
                              if skippable else
                              'スキップできない行（トーチ制御・座標系・Z移動など）が'
                              '破損したため停止しました')
                    error_msg = (f'行 {ack_count+1}: {err_line}\n'
                                 f'エラー: {resp}\n{reason}\n\n'
                                 f'前後のコマンド:\n{ctx}')
                    self.root.after(0, lambda r=resp, l=err_line, n=ack_count+1:
                                    self._log(f'❌❌❌ 行{n}でエラー: {l}  →  {r}', 'error'))
                    break

                elif 'alarm' in r_low:
                    # ALARMはGRBLを即ロックする → error:9で後続コマンドが全滅するため停止
                    # （? への応答 <Alarm|...> もここで捕捉して停止する）
                    error_msg = f'GRBL ALARM: {resp}\n行 {ack_count+1} 付近で発生'
                    self.root.after(0, lambda r=resp, n=ack_count+1:
                                    self._log(f'🔴🔴🔴 ALARM発生 (行{n}付近): {r}', 'error'))
                    break

                elif r_low.startswith('grbl') or 'to unlock' in r_low:
                    # 起動バナー（Grbl 1.1h ['$' for help]）や起動時ロックの
                    # メッセージを切断中に受信した＝基板が再起動した。
                    # 再起動でGRBL内の未実行コマンドは破棄され、G92原点や
                    # G90/G91等のモードも初期化されるため、続行すると
                    # 「区間の切り飛ばし」や「原点ズレの切断」になる。
                    # 「okがノイズで欠落」の復旧ロジックに誤判定させず必ず停止する
                    error_msg = (
                        f'GRBLが切断中に再起動しました: {resp}\n'
                        f'行 {ack_count+1} 付近で発生\n\n'
                        '再起動でGRBL内の未実行コマンドと作業原点(G92)が消えるため、\n'
                        '続行せず停止しました。\n\n'
                        '再開する前に:\n'
                        '1. 🔍設定チェック/復元 でGRBL設定の化けを確認\n'
                        '2. ジョブを最初からやり直してください\n'
                        '（再起動の原因は電源の瞬間低下やノイズが疑われます）')
                    self.root.after(0, lambda r=resp, n=ack_count+1: self._log(
                        f'🔴🔴🔴 GRBL再起動を検知 (行{n}付近): {r} → 停止', 'error'))
                    try:
                        # PC側で送信待ちのデータを破棄し、再起動後のGRBLに
                        # 残りのコマンドが中途半端に届いて実行されるのを防ぐ。
                        # さらにCtrl-Xで、既にGRBL側に届いていた分も破棄する
                        self.ser.reset_output_buffer()
                        self._send_realtime(b'\x18')
                    except Exception:
                        pass
                    break

                elif resp.startswith('<'):
                    # ? 生存確認への応答（状態レポート）— 位置と状態を画面に反映
                    self._parse_position(resp)
                    self._parse_grbl_state(resp)
                    # 応答が途絶えていたのにGRBLはIdle(待機中)
                    # → 送信済みの行は全部処理済みで、ok がノイズで化けて
                    #   消えたということ。行数カウントを実態に合わせて復旧する
                    #   （従来はこのズレが「最後のok待ちで30秒タイムアウト停止」
                    #   になっていた）
                    if resp.startswith('<Idle') and prev_timeouts >= 2 and line_lens:
                        lost = len(line_lens)
                        ack_count += lost
                        line_lens.clear()
                        buf_used = 0
                        self.root.after(0, lambda n=lost: self._log(
                            f'♻ ok応答{n}件がノイズで欠落 → 行数カウントを復旧して続行',
                            'info'))

                    # 座標ワープ検知: 実位置(MPos)が図形の範囲を大きく外れて
                    # いたら、通信ノイズで座標の数値が化けたとみなし停止する
                    # （GRBLにチェックサムが無いため、化けても文法上正常な行は
                    #   エラーにならずそのまま実行されてしまう）。
                    # ただし早送り移動の途中でたまたま確認すると、まだ目的地に
                    # 到着していないだけで一時的に範囲外に見えることがあるため、
                    # 1回だけでは止めず、2回連続で範囲外が出たときのみ異常とする
                    # （移動中の一時的なズレなら次の確認で範囲内に戻るはず）。
                    if safe_bounds is not None:
                        xmin, xmax, ymin, ymax = safe_bounds
                        px, py = self.torch_x, self.torch_y
                        if not (xmin <= px <= xmax and ymin <= py <= ymax):
                            warp_strike += 1
                        else:
                            warp_strike = 0
                        if warp_strike >= WARP_STRIKE_LIMIT:
                            error_msg = (
                                f'座標ワープ検知: 実位置 X{px:.3f} Y{py:.3f} が'
                                f'想定範囲(X {xmin:.1f}〜{xmax:.1f} '
                                f'/ Y {ymin:.1f}〜{ymax:.1f})を{warp_strike}回連続で外れました\n'
                                '通信ノイズで座標が化けた可能性が高いため停止しました')
                            self.root.after(0, lambda x=px, y=py, n=warp_strike: self._log(
                                f'🔴🔴🔴 座標ワープ検知: X{x:.3f} Y{y:.3f} が'
                                f'想定範囲外({n}回連続) → 緊急停止', 'error'))
                            try:
                                self._send_realtime(b'\x18')  # Ctrl-X ソフトリセット
                            except Exception:
                                pass
                            break

                elif resp:
                    self.root.after(0, lambda r=resp: self._log(f'<<< {r}', 'recv'))

        except Exception as e:
            error_msg = f'例外エラー: {e}'
            self.root.after(0, lambda m=str(e):
                            self._log(f'💥 例外: {m}', 'error'))
        finally:
            self.streaming = False
            # ストリーミング中に押されたジョグ等の残留コマンドを捨てる
            # （終了直後にまとめて送信されて機械が勝手に動くのを防ぐ）
            while not self._tx_queue.empty():
                try:
                    self._tx_queue.get_nowait()
                except queue.Empty:
                    break
            try:
                self.ser.timeout = 0.2   # 通常ポーリング用に戻す
            except Exception:
                pass
            completed = not error_msg
            if completed:
                done_msg = f'✅ 送信完了 (全{total}行)'
                if skipped_total:
                    done_msg += f'  ⚠ うち{skipped_total}行はノイズ破損でスキップ'
                self.root.after(0, lambda m=done_msg: self._log(m, 'info'))
            else:
                self.root.after(0, lambda m=error_msg:
                                messagebox.showerror('GRBLエラー', m))
            self.root.after(0, lambda: self.send_btn.config(state=tk.NORMAL))
            self.root.after(0, lambda: self.progress.configure(value=0))

    # ------------------------------------------------------------------ DXF
    def open_dxf(self):
        filenames = filedialog.askopenfilenames(
            title='DXFファイルを選択（複数選択可）',
            filetypes=[('DXF files', '*.dxf'), ('All files', '*.*')]
        )
        if not filenames:
            return
        self._load_dxf_batch(list(filenames))

    def _on_drop_files(self, event):
        """ウィンドウにドラッグ&ドロップされたDXFファイルを読み込む"""
        paths = self.root.tk.splitlist(event.data)
        dxf_paths = [p for p in paths if p.lower().endswith('.dxf')]
        if not dxf_paths:
            messagebox.showwarning('警告', 'DXFファイルをドロップしてください')
            return
        self._load_dxf_batch(dxf_paths)

    def _load_dxf_batch(self, filenames):
        """複数DXFを相対位置を保ったまま一括読み込み。

        パズルピースのように共通座標系で作られた複数ファイルは、
        ファイルごとに自動配置するとズレるため、
        全ファイル合算の座標範囲から共通オフセットを1つだけ計算して
        全ファイルに同じ値を適用する。
        """
        if len(filenames) == 1:
            self._load_dxf_file(filenames[0])
            return

        loaded = []
        for filename in filenames:
            try:
                paths = read_dxf(filename)
                name = os.path.basename(filename)
                etypes = getattr(read_dxf, '_last_entity_types', {})
                etype_str = '  '.join(f'{k}×{v}' for k, v in sorted(etypes.items()))
                self._log(f'📂 {name}  [{etype_str}]  →  {len(paths)}パス', 'info')
                if paths:
                    loaded.append((name, paths))
                else:
                    self._log('  ⚠ パスが0本: スキップ', 'error')
            except Exception as e:
                self._log(f'❌ {os.path.basename(filename)} 読み込みエラー: {e}', 'error')

        if not loaded:
            messagebox.showerror('エラー', '読み込めるDXFがありませんでした')
            return

        # 全ファイル合算の座標範囲 → 共通オフセット（相対位置を維持）
        margin = 20.0
        all_pts = [p for _, paths in loaded
                   for path in paths for p in path.get_display_points()]
        xs = [p[0] for p in all_pts]
        ys = [p[1] for p in all_pts]
        if (min(xs) >= 0 and min(ys) >= 0
                and max(xs) <= MACHINE_W and max(ys) <= MACHINE_H):
            # マシン範囲内なら元の座標を維持（LightBurnと同じ挙動）
            ox, oy = 0.0, 0.0
            self._log(f'  {len(loaded)}ファイル: 元の座標を維持（パズル配置対応）', 'info')
        else:
            ox = round(margin - min(xs), 1)
            oy = round(margin - min(ys), 1)
            self._log(f'  {len(loaded)}ファイル一括配置: 共通オフセット '
                      f'({ox:.1f}, {oy:.1f}) で相対位置を維持', 'info')

        for name, paths in loaded:
            path_types = compute_path_types(paths)
            self.dxf_entries.append({
                'name': name,
                'paths': paths,
                'offset_x': ox,
                'offset_y': oy,
                'scale_x': 1.0,
                'scale_y': 1.0,
                'path_types': path_types,
            })

        self._cam_plan = None
        self._update_file_listbox()
        self.file_listbox.selection_clear(0, tk.END)
        self.file_listbox.selection_set(len(self.dxf_entries) - 1)
        self._on_file_select()
        self._draw_paths()
        self._fit_view()
        self._update_info_label()

    def _load_dxf_file(self, filename):
        try:
            paths = read_dxf(filename)
            name = os.path.basename(filename)

            # ── 診断ログ & 自動配置オフセット計算 ────────────
            etypes = getattr(read_dxf, '_last_entity_types', {})
            etype_str = '  '.join(f'{k}×{v}' for k, v in sorted(etypes.items()))
            self._log(f'📂 {name}  [{etype_str}]  →  {len(paths)}パス', 'info')
            init_ox, init_oy = 0.0, 0.0
            margin = 20.0
            if len(paths) == 0:
                self._log('  ⚠ パスが0本: 未対応エンティティか空ファイルの可能性', 'error')
            else:
                all_pts = [p for path in paths for p in path.get_display_points()]
                if all_pts:
                    xs = [p[0] for p in all_pts]
                    ys = [p[1] for p in all_pts]
                    self._log(f'  座標範囲  X={min(xs):.1f}〜{max(xs):.1f}'
                              f'  Y={min(ys):.1f}〜{max(ys):.1f}', 'info')
                    # 座標がマシン範囲内に収まっていれば元の座標を維持する
                    # （パズルピースなど共通座標系のファイルがズレないように）
                    if (min(xs) >= 0 and min(ys) >= 0
                            and max(xs) <= MACHINE_W and max(ys) <= MACHINE_H):
                        self._log('  元の座標を維持（パズル配置対応）', 'info')
                    else:
                        # 範囲外のみ左下をマージン位置に自動配置
                        init_ox = round(margin - min(xs), 1)
                        init_oy = round(margin - min(ys), 1)
                        self._log(f'  マシン範囲外のため自動配置 '
                                  f'({init_ox:.1f}, {init_oy:.1f})', 'info')
                else:
                    self._log('  ⚠ パスはあるが表示点ゼロ', 'error')
            # ──────────────────────────────────────────────

            # 一度だけ compute_path_types を実行してキャッシュ
            path_types = compute_path_types(paths)

            self.dxf_entries.append({
                'name': name,
                'paths': paths,
                'offset_x': init_ox,
                'offset_y': init_oy,
                'scale_x': 1.0,
                'scale_y': 1.0,
                'path_types': path_types,  # キャッシュ
            })
            self._cam_plan = None  # DXF変更時はCAM計画をリセット
            self._update_file_listbox()
            self.file_listbox.selection_clear(0, tk.END)
            self.file_listbox.selection_set(len(self.dxf_entries) - 1)
            self._on_file_select()
            self._draw_paths()
            self._fit_view()
            self._update_info_label()
        except Exception as e:
            self._log(f'❌ DXF読み込みエラー: {e}', 'error')
            messagebox.showerror('エラー', f'DXFの読み込みに失敗しました:\n{e}')

    def _get_settings(self):
        return {
            'feed_rate':        float(self.feed_rate.get()),
            'kerf_width':       float(self.kerf_width.get()),
            'lead_in_length':   float(self.lead_in_length.get()),
            'lead_in_type':     self.lead_in_type.get(),
            'lead_out_length':  float(self.lead_out_length.get()),
            'pierce_delay':     float(self.pierce_delay.get()),
            'post_cut_delay':   float(self.post_cut_delay.get()),
            'pierce_z_height':  float(self.pierce_z_height.get()),
            'cut_z_height':     float(self.cut_z_height.get()),
            'home_z_clearance': float(self.home_z_clearance.get()),
            'stencil_mode':     self.stencil_mode.get(),
            'swap_xy_axes':     self.swap_xy_axes.get(),
            'sync_a_to_x':      self.sync_a_to_x.get(),
            # 切断間の最短間隔(秒)。0で無効（手動発火）。移動時間を差し引く
            'cool_total_sec':   float(self.cool_total_sec_var.get()),
            # 初回発火の待ち(秒)。最初の穴だけ着火に要する時間を確保。0で無効
            'first_fire_sec':   float(self.first_fire_sec.get()),
            # 円の重ね切り長さ(mm)。リードイン「円弧」のとき円だけに働く。0で無効
            'circle_overcut':   float(self.circle_overcut.get()),
            # 切る向き: 'asis'(そのまま) / 'ccw'(反時計回り) / 'cw'(時計回り)
            'hole_direction':   self._dir_key(self.hole_dir_var.get()),
            'outer_direction':  self._dir_key(self.outer_dir_var.get()),
            # コーナー減速（厚板用）。通常速度に対する%。0で無効
            'corner_percent':   float(self.corner_percent.get()),
            'corner_angle':     float(self.corner_angle.get()),
            'corner_dist':      float(self.corner_dist.get()),
            'corner_small_r':   float(self.corner_small_r.get()),
        }

    def _dir_key(self, label):
        """切る向きの表示名('反時計回り'など)を内部キー('ccw'など)に直す"""
        for k, v in self._DIR_LABELS.items():
            if v == label:
                return k
        return 'asis'

    def _stencil_toggled(self):
        """ステンシルモード切替: 穴/外形の判定が変わるためCAM計画を作り直す"""
        self._cam_plan = None
        mode = 'ON' if self.stencil_mode.get() else 'OFF'
        self._log(f'ステンシルモード {mode}: 穴/外形判定とリードイン方向を再計算します')

    # ------------------------------------------------------------------ CAM editor
    def show_cam_editor(self):
        """切断順序・リードイン方向を手動編集するウィンドウ"""
        if not self.dxf_entries:
            messagebox.showwarning('警告', 'DXFファイルを先に開いてください')
            return
        CamEditorWindow(self.root, self.dxf_entries, self)

    def _build_gcode(self, settings=None):
        """CAM計画を使ってGコードを生成する（全箇所共通）"""
        if settings is None:
            settings = self._get_settings()
        plan = self.get_cam_plan()
        return generate_from_plan(plan, settings)

    def get_cam_plan(self):
        """現在の cam_plan を返す（なければ自動生成）"""
        if hasattr(self, '_cam_plan') and self._cam_plan:
            return self._cam_plan
        # 自動生成
        from gcode_generator import _hierarchical_order
        plan = []
        for entry in self.dxf_entries:
            ox = entry.get('offset_x', 0.0)
            oy = entry.get('offset_y', 0.0)
            order, inner_flags = _hierarchical_order(
                entry['paths'], ox, oy, stencil=self.stencil_mode.get())
            for idx in order:
                path = entry['paths'][idx]
                pts = path.get_display_points()
                ptype = '穴' if inner_flags[idx] else '外形'
                # 穴は内側(捨て材)へ、外形は外側(捨て材)へピアス
                plan.append({
                    'entry':    entry,
                    'path_idx': idx,
                    'path':     path,
                    'is_inner': inner_flags[idx],
                    'leadin':   'inside' if inner_flags[idx] else 'outside',
                    'label':    f"{entry['name']} [{ptype}]",
                })
        self._cam_plan = plan
        return plan

    def apply_cam_plan(self, plan):
        self._cam_plan = plan

    def show_motion_preview(self):
        """トーチ動作シミュレーションウィンドウ"""
        if not self.dxf_entries:
            messagebox.showwarning('警告', 'DXFファイルを先に開いてください')
            return
        try:
            settings = self._get_settings()
            plan = self.get_cam_plan()
            gcode = self._build_gcode(settings)
        except Exception as e:
            messagebox.showerror('エラー', str(e))
            return

        # パスセグメントから直接アニメーション用移動リストを構築（アーク対応）
        moves = self._build_moves_from_paths(plan)
        if not moves:
            # フォールバック: Gコードパース
            moves = self._parse_gcode_moves(gcode)
        if not moves:
            messagebox.showwarning('警告', '移動データがありません')
            return

        SimWindow(self.root, moves, self.dxf_entries)

    def _build_moves_from_paths(self, plan):
        """パスセグメントから直接アニメーション用移動リストを構築。
        アーク（R部）を正確に補間する。リードインも含む。"""
        from kerf_offset import compute_offset_points
        from gcode_generator import (_calc_lead_start_dir, _common_settings,
                                     _want_ccw, _orient_path, _orient_pts,
                                     _try_circle_plan, circle_plan_points,
                                     make_lead_arc, lead_arc_points,
                                     _overcut_points)
        try:
            kerf       = float(self.kerf_width.get())
            lead_in    = float(self.lead_in_length.get())
            gp = _common_settings(self._get_settings())
        except Exception:
            kerf, lead_in = 0.0, 0.0
            gp = {'hole_dir': 'asis', 'outer_dir': 'asis',
                  'lead_in_type': 'line', 'circle_overcut': 0.0}

        moves = []

        for item in plan:
            entry    = item['entry']
            is_inner = item.get('is_inner', False)
            leadin   = item.get('leadin', 'inside')
            # Gコード生成と同じ「穴/外形の切る向き」にそろえる
            want_ccw = _want_ccw(is_inner, gp)
            path     = _orient_path(item['path'], want_ccw)
            ox = entry.get('offset_x', 0.0)
            oy = entry.get('offset_y', 0.0)

            # 円（リードイン「円弧」時）: 円弧で入って一周し、重ね切りまで再現
            circle_plan = _try_circle_plan(path, is_inner, leadin, gp)
            if circle_plan:
                cpts = [(x + ox, y + oy) for x, y in circle_plan_points(circle_plan)]
                moves.append({'x': cpts[0][0], 'y': cpts[0][1],
                              'rapid': True, 'torch': False})
                for x, y in cpts[1:]:
                    moves.append({'x': x, 'y': y, 'rapid': False, 'torch': True})
                continue

            # カーフ補正ありでも弧を保持するため高解像度で点列を取得
            off_pts_raw = None
            use_offset  = False
            if kerf > 0 and path.closed:
                off_pts_raw = _orient_pts(
                    compute_offset_points(path, kerf, is_inner=is_inner, resolution=64),
                    want_ccw)
                if off_pts_raw and len(off_pts_raw) >= 2:
                    pts = [(p[0] + ox, p[1] + oy) for p in off_pts_raw]
                    use_offset = True

            if not use_offset:
                raw = path.get_display_points(resolution=72)
                pts = [(p[0] + ox, p[1] + oy) for p in raw]

            if not pts:
                continue

            # リードイン始点を計算してアニメーションに反映
            lead_start = _calc_lead_start_dir(
                path, off_pts_raw, leadin, lead_in, ox, oy)

            sx, sy = pts[0]
            lead_arc = make_lead_arc(path, off_pts_raw, leadin, gp)
            ovc = gp.get('circle_overcut', 0.0) if path.closed else 0.0
            if lead_arc:
                # 円弧リードイン: ピアス位置へ早送り → 円弧で輪郭の始点へ
                apts = [(x + ox, y + oy) for x, y in lead_arc_points(lead_arc)]
                moves.append({'x': apts[0][0], 'y': apts[0][1],
                              'rapid': True, 'torch': False})
                for x, y in apts[1:]:
                    moves.append({'x': x, 'y': y, 'rapid': False, 'torch': True})
            elif lead_start and lead_in > 0:
                # 早送り → リードイン始点
                moves.append({'x': lead_start[0], 'y': lead_start[1],
                              'rapid': True, 'torch': False})
                # トーチ点火 → リードイン（切断速度で移動）
                moves.append({'x': sx, 'y': sy, 'rapid': False, 'torch': True})
            else:
                # リードインなし: 早送りで切断開始点へ
                moves.append({'x': sx, 'y': sy, 'rapid': True, 'torch': False})

            # 切断（トーチON）
            for p in pts[1:]:
                moves.append({'x': p[0], 'y': p[1], 'rapid': False, 'torch': True})

            # 重ね切り: 始点を越えて輪郭に沿って少し余分に切る
            if ovc > 0:
                loop = list(pts)
                if loop[0] != loop[-1]:
                    loop.append(loop[0])
                for x, y in _overcut_points(loop, ovc):
                    moves.append({'x': x, 'y': y, 'rapid': False, 'torch': True})

            cur_x, cur_y = pts[-1]

        return moves

    def _parse_gcode_moves(self, gcode):
        """GコードをパースしてMoveリストに変換（G2/G3アーク補間対応）
        各Move: {'x','y','rapid':bool,'torch':bool}
        """
        moves = []
        cur_x, cur_y = 0.0, 0.0
        torch_on = False

        for line in gcode.split('\n'):
            s = line.strip()
            if not s or s.startswith(';'):
                continue
            if ';' in s:
                s = s[:s.index(';')].strip()
            up = s.upper()

            if up.startswith('M30'):
                continue   # プログラム終了。M3(トーチON)と誤認しない
            if up.startswith('M3'):
                torch_on = True
                continue
            if up.startswith('M5'):
                torch_on = False
                continue

            mx = re.search(r'X([-\d.]+)', up)
            my = re.search(r'Y([-\d.]+)', up)
            mi = re.search(r'I([-\d.]+)', up)
            mj = re.search(r'J([-\d.]+)', up)

            ex = float(mx.group(1)) if mx else cur_x
            ey = float(my.group(1)) if my else cur_y

            if up.startswith('G0'):
                moves.append({'x': ex, 'y': ey, 'rapid': True, 'torch': torch_on})
                cur_x, cur_y = ex, ey

            elif up.startswith('G1'):
                moves.append({'x': ex, 'y': ey, 'rapid': False, 'torch': torch_on})
                cur_x, cur_y = ex, ey

            elif up.startswith('G2') or up.startswith('G3'):
                ccw = up.startswith('G3')
                ii = float(mi.group(1)) if mi else 0.0
                jj = float(mj.group(1)) if mj else 0.0
                acx = cur_x + ii
                acy = cur_y + jj
                r = math.hypot(cur_x - acx, cur_y - acy)
                if r > 1e-10:
                    sa = math.atan2(cur_y - acy, cur_x - acx)
                    ea = math.atan2(ey - acy, ex - acx)
                    if ccw:
                        if ea <= sa:
                            ea += 2 * math.pi
                    else:
                        if ea >= sa:
                            ea -= 2 * math.pi
                    arc_len = abs(ea - sa) * r
                    # 0.3mm 刻みで補間（短いアークも滑らかに描画）
                    steps = max(12, int(arc_len / 0.3))
                    for k in range(1, steps + 1):
                        angle = sa + (ea - sa) * k / steps
                        moves.append({
                            'x': acx + r * math.cos(angle),
                            'y': acy + r * math.sin(angle),
                            'rapid': False, 'torch': torch_on,
                        })
                cur_x, cur_y = ex, ey

        return moves

    def show_gcode_preview(self):
        """Gコードプレビューウィンドウを表示"""
        if not self.dxf_entries:
            messagebox.showwarning('警告', 'DXFファイルを先に開いてください')
            return
        try:
            settings = self._get_settings()
            plan = self.get_cam_plan()
            gcode = self._build_gcode(settings)
        except ValueError:
            messagebox.showerror('エラー', '設定値に無効な数値があります')
            return
        except Exception as e:
            messagebox.showerror('エラー', str(e))
            return

        win = tk.Toplevel(self.root)
        win.title('Gコードプレビュー')
        win.geometry('720x620')
        win.configure(bg='#0e0e0e')

        # ── ツールバー ──
        toolbar = tk.Frame(win, bg='#1a1a2e', pady=4)
        toolbar.pack(fill=tk.X)

        lines = gcode.split('\n')
        stat = tk.Label(toolbar,
                        text=f'  行数: {len(lines)}   文字数: {len(gcode)}',
                        bg='#1a1a2e', fg='#aaccff', font=('', 9))
        stat.pack(side=tk.LEFT, padx=8)

        tk.Button(toolbar, text='💾 保存', bg='#2255cc', fg='white',
                  relief='flat', cursor='hand2', font=('', 9, 'bold'),
                  command=lambda: self._save_from_preview(gcode)
                  ).pack(side=tk.RIGHT, padx=6)
        tk.Button(toolbar, text='📋 コピー', bg='#334455', fg='white',
                  relief='flat', cursor='hand2', font=('', 9),
                  command=lambda: self._copy_to_clipboard(gcode)
                  ).pack(side=tk.RIGHT, padx=2)

        # ── 検索バー ──
        search_bar = tk.Frame(win, bg='#1a1a2e', pady=3)
        search_bar.pack(fill=tk.X)
        tk.Label(search_bar, text='🔍', bg='#1a1a2e', fg='#aaccff').pack(side=tk.LEFT, padx=6)
        search_var = tk.StringVar()
        search_entry = tk.Entry(search_bar, textvariable=search_var,
                                bg='#2a2a3e', fg='white', insertbackground='white',
                                relief='flat', font=('Consolas', 9), width=20)
        search_entry.pack(side=tk.LEFT, padx=4)
        search_result = tk.Label(search_bar, text='', bg='#1a1a2e',
                                 fg='#88ccff', font=('', 8))
        search_result.pack(side=tk.LEFT, padx=4)

        # ── テキスト + 行番号 ──
        text_frame = tk.Frame(win, bg='#0e0e0e')
        text_frame.pack(fill=tk.BOTH, expand=True, padx=4, pady=(4, 0))

        # 行番号キャンバス
        line_canvas = tk.Canvas(text_frame, width=48, bg='#1a1a1a',
                                highlightthickness=0)
        line_canvas.pack(side=tk.LEFT, fill=tk.Y)

        v_sb = tk.Scrollbar(text_frame, orient=tk.VERTICAL)
        h_sb = tk.Scrollbar(win, orient=tk.HORIZONTAL)
        v_sb.pack(side=tk.RIGHT, fill=tk.Y)

        text = tk.Text(text_frame, bg='#0e0e0e', fg='#cccccc',
                       font=('Consolas', 10), wrap='none',
                       insertbackground='white',
                       yscrollcommand=v_sb.set,
                       xscrollcommand=h_sb.set,
                       state=tk.NORMAL)
        text.pack(fill=tk.BOTH, expand=True)
        v_sb.config(command=text.yview)
        h_sb.pack(fill=tk.X, padx=4, pady=(0, 4))
        h_sb.config(command=text.xview)

        # カラータグ設定
        text.tag_config('comment', foreground='#555577')
        text.tag_config('rapid',   foreground='#ff8844')
        text.tag_config('feed',    foreground='#44cc88')
        text.tag_config('arc',     foreground='#44aaff')
        text.tag_config('torch',   foreground='#ffcc00')
        text.tag_config('coord',   foreground='#aaddff')
        text.tag_config('search',  background='#ffcc00', foreground='#000')

        # Gコードを挿入してシンタックスハイライト
        for line in lines:
            s = line.strip()
            if s.startswith(';') or not s:
                tag = 'comment'
            elif s.startswith('G0'):
                tag = 'rapid'
            elif s.startswith('G1'):
                tag = 'feed'
            elif s.startswith('G2') or s.startswith('G3'):
                tag = 'arc'
            elif s.startswith('M3') or s.startswith('M5'):
                tag = 'torch'
            else:
                tag = 'coord'
            text.insert(tk.END, line + '\n', tag)

        text.config(state=tk.DISABLED)

        # 行番号描画
        def _draw_linenos(e=None):
            line_canvas.delete('all')
            first = text.index('@0,0')
            last  = text.index(f'@0,{text.winfo_height()}')
            fl = int(first.split('.')[0])
            ll = int(last.split('.')[0])
            for n in range(fl, ll + 1):
                y = text.dlineinfo(f'{n}.0')
                if y:
                    line_canvas.create_text(
                        44, y[1] + y[3]//2,
                        text=str(n), anchor='e',
                        fill='#556677', font=('Consolas', 9))

        text.bind('<Configure>', _draw_linenos)
        text.bind('<KeyRelease>', _draw_linenos)

        def _on_yview(*args):
            text.yview(*args)
            _draw_linenos()

        v_sb.config(command=_on_yview)

        # 検索機能
        def _do_search(*_):
            text.config(state=tk.NORMAL)
            text.tag_remove('search', '1.0', tk.END)
            kw = search_var.get().strip()
            if not kw:
                search_result.config(text='')
                text.config(state=tk.DISABLED)
                return
            count = 0
            start = '1.0'
            while True:
                pos = text.search(kw, start, stopindex=tk.END)
                if not pos:
                    break
                end = f'{pos}+{len(kw)}c'
                text.tag_add('search', pos, end)
                start = end
                count += 1
                if count == 1:
                    text.see(pos)
            search_result.config(text=f'{count} 件')
            text.config(state=tk.DISABLED)

        search_var.trace_add('write', _do_search)
        win.after(100, _draw_linenos)

    def _save_from_preview(self, gcode):
        self.save_gcode(gcode_override=gcode)

    def _copy_to_clipboard(self, text):
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        messagebox.showinfo('コピー完了', 'Gコードをクリップボードにコピーしました')

    def save_gcode(self, gcode_override=None):
        if not self.dxf_entries:
            messagebox.showwarning('警告', 'DXFファイルを先に開いてください')
            return
        try:
            settings = self._get_settings()
        except ValueError:
            messagebox.showerror('エラー', '設定値に無効な数値があります')
            return
        filename = filedialog.asksaveasfilename(
            title='Gコードを保存',
            defaultextension='.gcode',
            filetypes=[('G-code', '*.gcode *.nc *.tap'), ('All files', '*.*')]
        )
        if not filename:
            return
        try:
            gcode = gcode_override if gcode_override else self._build_gcode(settings)
            with open(filename, 'w') as f:
                f.write(gcode)
            messagebox.showinfo('完了', f'Gコードを保存しました:\n{filename}')
        except Exception as e:
            messagebox.showerror('エラー', f'保存に失敗しました:\n{e}')

    # ------------------------------------------------------------------ console
    def _log(self, text, tag='normal'):
        """コンソールにログを追記"""
        self.console.configure(state=tk.NORMAL)
        colors = {'send': '#88ccff', 'recv': '#00ff88', 'error': '#ff4444', 'info': '#ffcc00'}
        self.console.insert(tk.END, text + '\n', tag)
        self.console.tag_config('send',  foreground=colors['send'])
        self.console.tag_config('recv',  foreground=colors['recv'])
        self.console.tag_config('error', foreground=colors['error'])
        self.console.tag_config('info',  foreground=colors['info'])
        self.console.configure(state=tk.DISABLED)
        self.console.see(tk.END)

    def _clear_console(self):
        self.console.configure(state=tk.NORMAL)
        self.console.delete('1.0', tk.END)
        self.console.configure(state=tk.DISABLED)

    def _quick_cmd(self, cmd):
        self.manual_cmd.set(cmd)
        self._send_manual_cmd()

    def _send_manual_cmd(self):
        cmd = self.manual_cmd.get().strip()
        if not cmd:
            return
        self.manual_cmd.set('')
        # 複数行ペースト対応（改行で分割して1行ずつ送信）
        lines = [l.strip() for l in cmd.replace('\r', '\n').split('\n') if l.strip()]
        for line in lines:
            if not self._cmd_hist or self._cmd_hist[-1] != line:
                self._cmd_hist.append(line)
            self._cmd_hist_idx = len(self._cmd_hist)
            if not self.ser or not self.ser.is_open:
                self._log(f'>>> {line}', 'send')
                self._log('  ⚠ 未接続', 'error')
                return
            self._send_serial(line)

    def _cmd_history(self, direction):
        """↑↓キーでコマンド履歴を辿る"""
        if not self._cmd_hist:
            return
        self._cmd_hist_idx = max(0, min(len(self._cmd_hist) - 1,
                                        self._cmd_hist_idx + direction))
        self.manual_cmd.set(self._cmd_hist[self._cmd_hist_idx])

    # ------------------------------------------------------------------ layout
    DEFAULT_LAYOUT = {
        'geometry': '1500x900',
        'h_sash': [820, 1040, 1260],   # h_pane の sash x 座標
        'v_sash': 315,                  # col4 の sash y 座標
    }

    def _load_layout_file(self):
        import json
        if os.path.exists(self._layout_file):
            try:
                with open(self._layout_file, 'r', encoding='utf-8') as f:
                    return json.load(f)
            except Exception:
                pass
        return {}

    def _save_layout_file(self):
        import json
        with open(self._layout_file, 'w', encoding='utf-8') as f:
            json.dump(self._layouts, f, ensure_ascii=False, indent=2)

    def _current_layout_dict(self):
        """現在のウィンドウサイズ・サッシ位置を辞書で返す"""
        geo = self.root.geometry()
        h_sash = []
        try:
            for i in range(3):
                x, _ = self._h_pane.sash_coord(i)
                h_sash.append(x)
        except Exception:
            h_sash = self.DEFAULT_LAYOUT['h_sash']
        try:
            _, y = self._col4.sash_coord(0)
            v_sash = y
        except Exception:
            v_sash = self.DEFAULT_LAYOUT['v_sash']
        return {'geometry': geo, 'h_sash': h_sash, 'v_sash': v_sash}

    def _apply_layout_dict(self, d):
        """辞書からレイアウトを適用する"""
        try:
            self.root.geometry(d.get('geometry', '1500x900'))
            self.root.update_idletasks()
            for i, x in enumerate(d.get('h_sash', [])):
                self._h_pane.sash_place(i, x, 0)
            self._col4.sash_place(0, 0, d.get('v_sash', 315))
        except Exception as e:
            print('レイアウト適用エラー:', e)

    def _apply_default_layout(self):
        self._apply_layout_dict(self.DEFAULT_LAYOUT)

    def _save_layout_as(self):
        """名前を付けてレイアウトを保存"""
        from tkinter.simpledialog import askstring
        name = askstring('レイアウト保存', 'レイアウト名を入力してください:',
                         parent=self.root)
        if not name or not name.strip():
            return
        name = name.strip()
        self._layouts[name] = self._current_layout_dict()
        self._layouts['__last__'] = self._current_layout_dict()
        self._save_layout_file()
        self._rebuild_layout_menu()
        messagebox.showinfo('保存完了', f'レイアウト「{name}」を保存しました。')

    def _load_layout(self, name):
        d = self._layouts.get(name)
        if d:
            self._apply_layout_dict(d)
            self._layouts['__last__'] = d
            self._save_layout_file()

    def _delete_layout(self, name):
        if name in self._layouts:
            if messagebox.askyesno('確認', f'「{name}」を削除しますか？'):
                del self._layouts[name]
                self._save_layout_file()
                self._rebuild_layout_menu()

    def _rebuild_layout_menu(self):
        """保存済みレイアウト一覧をメニューに反映"""
        # 固定メニュー2項目 + separator の後をクリア
        end = self._layout_menu.index('end')
        if end is not None and end >= 3:
            for _ in range(end - 2):
                self._layout_menu.delete(3)

        saved = [k for k in self._layouts if not k.startswith('__')]
        if saved:
            for name in saved:
                sub = tk.Menu(self._layout_menu, tearoff=0)
                sub.add_command(label='適用',
                                command=lambda n=name: self._load_layout(n))
                sub.add_command(label='削除',
                                command=lambda n=name: self._delete_layout(n))
                self._layout_menu.add_cascade(label=f'  {name}', menu=sub)

    # ------------------------------------------------------------------ CAM設定ファイル入出力
    # ------------------------------------------------------------------ CAM計画ファイル入出力
    def save_cam_plan(self):
        """CAM計画（切断順序・リードイン方向）をJSONファイルに保存"""
        import json
        plan = self.get_cam_plan()
        if not plan:
            messagebox.showwarning('警告', 'CAM計画がありません。DXFを先に読み込んでください。')
            return
        filename = filedialog.asksaveasfilename(
            title='CAM計画を保存',
            defaultextension='.cam_plan.json',
            filetypes=[('CAM計画ファイル', '*.cam_plan.json'),
                       ('JSONファイル', '*.json'), ('すべて', '*.*')]
        )
        if not filename:
            return
        data = {
            '_comment': 'Plasma CAM plan — cutting order & lead-in settings',
            'plan': [
                {
                    'entry_name': item['entry']['name'],
                    'path_idx':   item['path_idx'],
                    'is_inner':   item['is_inner'],
                    'leadin':     item.get('leadin', 'inside'),
                    'label':      item.get('label', ''),
                }
                for item in plan
            ]
        }
        try:
            with open(filename, 'w', encoding='utf-8') as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            self._log(f'💾 CAM計画を保存: {os.path.basename(filename)}', 'info')
            messagebox.showinfo('完了', f'CAM計画を保存しました:\n{filename}')
        except Exception as e:
            messagebox.showerror('エラー', f'保存に失敗しました:\n{e}')

    def load_cam_plan(self):
        """CAM計画JSONファイルを読み込んで適用"""
        import json
        if not self.dxf_entries:
            messagebox.showwarning('警告', 'DXFファイルを先に開いてください')
            return
        filename = filedialog.askopenfilename(
            title='CAM計画を読み込み',
            filetypes=[('CAM計画ファイル', '*.cam_plan.json'),
                       ('JSONファイル', '*.json'), ('すべて', '*.*')]
        )
        if not filename:
            return
        try:
            with open(filename, 'r', encoding='utf-8') as f:
                data = json.load(f)
        except Exception as e:
            messagebox.showerror('エラー', f'ファイルの読み込みに失敗:\n{e}')
            return

        saved = data.get('plan', [])
        if not saved:
            messagebox.showwarning('警告', 'CAM計画データが空です')
            return

        entry_map = {e['name']: e for e in self.dxf_entries}
        new_plan = []
        missing  = []
        for item in saved:
            name     = item.get('entry_name', '')
            path_idx = item.get('path_idx', 0)
            entry    = entry_map.get(name)
            if entry is None:
                missing.append(name)
                continue
            if path_idx >= len(entry['paths']):
                missing.append(f'{name}[{path_idx}]')
                continue
            new_plan.append({
                'entry':    entry,
                'path_idx': path_idx,
                'path':     entry['paths'][path_idx],
                'is_inner': item.get('is_inner', False),
                'leadin':   item.get('leadin', 'inside'),
                'label':    item.get('label', name),
            })

        if not new_plan:
            messagebox.showerror('エラー',
                '読み込めるパスがありませんでした。\n'
                '同じDXFファイルが読み込まれているか確認してください。')
            return

        self.apply_cam_plan(new_plan)
        self._draw_paths()

        msg = f'CAM計画を読み込みました: {len(new_plan)}パス'
        if missing:
            msg += f'\n\n⚠ 見つからなかったパス: {len(missing)}件\n' + '\n'.join(missing[:5])
        self._log(f'📂 CAM計画を読み込み: {os.path.basename(filename)} ({len(new_plan)}パス)', 'info')
        messagebox.showinfo('読み込み完了', msg)

    def export_cam_settings(self):
        """CAM設定をJSONファイルに書き出す"""
        try:
            settings = self._get_settings()
        except ValueError:
            messagebox.showerror('エラー', '設定値に無効な数値があります')
            return

        filename = filedialog.asksaveasfilename(
            title='CAM設定を書き出し',
            defaultextension='.cam.json',
            filetypes=[('CAM設定ファイル', '*.cam.json'), ('JSONファイル', '*.json'), ('すべて', '*.*')]
        )
        if not filename:
            return
        import json
        data = {
            '_comment': 'Plasma CAM settings file',
            'feed_rate':       settings['feed_rate'],
            'kerf_width':      settings['kerf_width'],
            'lead_in_length':  settings['lead_in_length'],
            'lead_in_type':    settings['lead_in_type'],
            'lead_out_length': settings['lead_out_length'],
            'pierce_delay':    settings['pierce_delay'],
            'post_cut_delay':  settings['post_cut_delay'],
            'pierce_z_height': settings['pierce_z_height'],
        }
        try:
            with open(filename, 'w', encoding='utf-8') as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            self._log(f'📤 CAM設定を書き出しました: {os.path.basename(filename)}', 'info')
            messagebox.showinfo('完了', f'CAM設定を保存しました:\n{filename}')
        except Exception as e:
            messagebox.showerror('エラー', f'書き出しに失敗しました:\n{e}')

    def import_cam_settings(self):
        """CAM設定JSONファイルを読み込んでUIに反映する"""
        filename = filedialog.askopenfilename(
            title='CAM設定を読み込み',
            filetypes=[('CAM設定ファイル', '*.cam.json'), ('JSONファイル', '*.json'), ('すべて', '*.*')]
        )
        if not filename:
            return
        import json
        try:
            with open(filename, 'r', encoding='utf-8') as f:
                data = json.load(f)
        except Exception as e:
            messagebox.showerror('エラー', f'ファイルの読み込みに失敗しました:\n{e}')
            return

        # 各フィールドに反映（存在するキーのみ）
        mapping = {
            'feed_rate':       self.feed_rate,
            'kerf_width':      self.kerf_width,
            'lead_in_length':  self.lead_in_length,
            'lead_out_length': self.lead_out_length,
            'pierce_delay':    self.pierce_delay,
            'post_cut_delay':  self.post_cut_delay,
            'pierce_z_height': self.pierce_z_height,
        }
        applied = []
        for key, var in mapping.items():
            if key in data:
                var.set(str(data[key]))
                applied.append(key)
        if 'lead_in_type' in data and data['lead_in_type'] in ('line', 'arc'):
            self.lead_in_type.set(data['lead_in_type'])
            applied.append('lead_in_type')

        self._log(f'📥 CAM設定を読み込みました: {os.path.basename(filename)}', 'info')
        messagebox.showinfo('読み込み完了',
            f'CAM設定を読み込みました:\n{os.path.basename(filename)}\n\n'
            f'反映項目: {len(applied)}件\n'
            '変更を保存するには「💾 設定を保存」を押してください')

    def _soft_reset(self):
        """GRBL ソフトリセット (Ctrl+X) — 即時停止・トーチOFF"""
        if not self.ser or not self.ser.is_open:
            return
        self.streaming = False
        # Ctrl+X はバッファ破棄と同時にスピンドル(トーチ)も即OFFする。
        # M5 を先に送っても Hold 中は実行されない(モーション同期待ち)ため送らない。
        self._send_realtime(b'!')        # まず減速停止
        time.sleep(0.05)
        self._send_realtime(b'\x18')     # Ctrl+X ソフトリセット
        self.root.after(0, lambda: self.send_btn.config(state=tk.DISABLED))
        self.root.after(0, lambda: self.progress.configure(value=0))
        self.root.after(200, lambda: self._log('⏹ 停止しました。「🔓 アラーム解除 ($X)」を押してください', 'error'))
        self.root.after(0, lambda: self.conn_status.config(
            text='停止中 → $X でアラーム解除してください', foreground='#FF5722'))

    def _save_settings_now(self):
        """設定を今すぐ保存する"""
        try:
            raw = {k: str(v) for k, v in self._get_settings().items()}
            settings_manager.save(raw, self._thickness_speeds)
            self._log('💾 設定を保存しました', 'info')
        except ValueError:
            messagebox.showerror('エラー', '設定値に無効な数値があります')
        except Exception as e:
            messagebox.showerror('エラー', f'保存に失敗しました:\n{e}')

    def _on_close(self):
        self.streaming = False
        self.polling = False
        if self.ser and self.ser.is_open:
            self.ser.close()
        # 終了時に設定を自動保存
        try:
            raw = {k: str(v) for k, v in self._get_settings().items()}
            settings_manager.save(raw, self._thickness_speeds)
        except Exception:
            pass
        # 終了時にレイアウトを自動保存
        try:
            self._layouts['__last__'] = self._current_layout_dict()
            self._save_layout_file()
        except Exception:
            pass
        self.root.destroy()


# ======================================================================
# SimWindow: トーチ動作シミュレーション (tkinter Canvas版)
# ======================================================================
class SimWindow:
    SPEEDS = [('×0.25', 0.25), ('×0.5', 0.5), ('×1', 1.0),
              ('×2', 2.0), ('×5', 5.0), ('×10', 10.0), ('×50', 50.0)]
    INTERVAL_MS = 20      # タイマー間隔(ms) — 固定
    MM_PER_TICK_CUT = 1.5 # 1tickで進む距離(切削)
    MM_PER_TICK_RAP = 6.0 # 1tickで進む距離(早送り)

    def __init__(self, parent, moves, dxf_entries):
        self.moves   = moves
        self.entries = dxf_entries
        self._playing  = False
        self._speed    = 1.0
        self._after_id = None
        self._target   = 0
        self._cur_x    = moves[0]['x'] if moves else 0.0
        self._cur_y    = moves[0]['y'] if moves else 0.0

        # 座標範囲を計算
        xs = [m['x'] for m in moves]
        ys = [m['y'] for m in moves]
        self._xmin = min(xs); self._xmax = max(xs)
        self._ymin = min(ys); self._ymax = max(ys)

        # ズーム/パン状態と、再描画用の軌跡記録（機械座標）
        self._zoom     = 1.0
        self._view_cx  = (self._xmin + self._xmax) / 2
        self._view_cy  = (self._ymin + self._ymax) / 2
        self._trace    = []      # [(x1, y1, x2, y2, rapid)]
        self._torch_on = False
        self._pan_last = None

        self._build(parent)
        self._reset()

    # ── 座標変換 ──────────────────────────────────────────
    def _base_scale(self):
        """全体がちょうど収まる基準スケール（ズーム1.0のとき）"""
        W = self._cv.winfo_width()  or 800
        H = self._cv.winfo_height() or 600
        pad = 40
        rng_x = max(self._xmax - self._xmin, 1)
        rng_y = max(self._ymax - self._ymin, 1)
        return min((W - pad*2) / rng_x, (H - pad*2) / rng_y)

    def _to_canvas(self, x, y):
        W = self._cv.winfo_width()  or 800
        H = self._cv.winfo_height() or 600
        scale = self._base_scale() * self._zoom
        cx = W/2 + (x - self._view_cx) * scale
        cy = H/2 - (y - self._view_cy) * scale   # Y軸反転
        return cx, cy

    # ── ズーム / パン ──────────────────────────────────────
    def _on_wheel(self, event):
        """ホイールでカーソル位置を中心に拡大縮小"""
        W = self._cv.winfo_width()  or 800
        H = self._cv.winfo_height() or 600
        old = self._base_scale() * self._zoom
        if old <= 0:
            return
        factor = 1.25 if event.delta > 0 else 0.8
        self._zoom = min(max(self._zoom * factor, 0.2), 100.0)
        new = self._base_scale() * self._zoom
        # カーソル下の機械座標がズーム後も同じ画面位置に来るよう中心を補正
        mx = self._view_cx + (event.x - W/2) / old
        my = self._view_cy - (event.y - H/2) / old
        self._view_cx = mx - (event.x - W/2) / new
        self._view_cy = my + (event.y - H/2) / new
        self._redraw_all()

    def _on_pan_start(self, event):
        self._pan_last = (event.x, event.y)

    def _on_pan_move(self, event):
        if self._pan_last is None:
            return
        scale = self._base_scale() * self._zoom
        if scale <= 0:
            return
        self._view_cx -= (event.x - self._pan_last[0]) / scale
        self._view_cy += (event.y - self._pan_last[1]) / scale
        self._pan_last = (event.x, event.y)
        self._redraw_all()

    def _reset_view(self, event=None):
        """ダブルクリックで全体表示に戻す"""
        self._zoom    = 1.0
        self._view_cx = (self._xmin + self._xmax) / 2
        self._view_cy = (self._ymin + self._ymax) / 2
        self._redraw_all()

    # ── UI構築 ──────────────────────────────────────────
    def _build(self, parent):
        win = tk.Toplevel(parent)
        win.title('▶ 動作プレビュー')
        win.geometry('920x700')
        win.configure(bg='#0a0a12')
        self._win = win
        win.protocol('WM_DELETE_WINDOW', self._on_close)

        # ── ツールバー ──
        tb = tk.Frame(win, bg='#12122a', pady=6)
        tb.pack(fill=tk.X)

        self._play_btn = tk.Button(
            tb, text='▶  再生', bg='#1144bb', fg='white',
            font=('Yu Gothic UI', 11, 'bold'), relief='flat',
            cursor='hand2', padx=14, command=self._toggle_play)
        self._play_btn.pack(side=tk.LEFT, padx=8)

        tk.Button(tb, text='⏹ リセット', bg='#223344', fg='#aaccee',
                  font=('Yu Gothic UI', 9), relief='flat',
                  cursor='hand2', padx=10,
                  command=self._reset).pack(side=tk.LEFT, padx=4)

        tk.Label(tb, text='速度:', bg='#12122a',
                 fg='#8899bb', font=('', 9)).pack(side=tk.LEFT, padx=(16,2))
        self._speed_var = tk.StringVar(value='×1')
        speed_cb = ttk.Combobox(tb, textvariable=self._speed_var,
                                values=[s[0] for s in self.SPEEDS],
                                width=6, state='readonly')
        speed_cb.pack(side=tk.LEFT)
        speed_cb.bind('<<ComboboxSelected>>', self._on_speed)

        self._info_var = tk.StringVar(value='▶ を押して開始')
        tk.Label(tb, textvariable=self._info_var, bg='#12122a',
                 fg='#88ccff', font=('Consolas', 9)).pack(side=tk.LEFT, padx=16)

        self._torch_var = tk.StringVar(value='● トーチOFF')
        self._torch_lbl = tk.Label(tb, textvariable=self._torch_var,
                                   bg='#12122a', fg='#ff4444',
                                   font=('Yu Gothic UI', 10, 'bold'))
        self._torch_lbl.pack(side=tk.RIGHT, padx=14)

        # ── 凡例 ──
        leg = tk.Frame(win, bg='#0a0a12')
        leg.pack(fill=tk.X, padx=6, pady=2)
        for col, lbl in [('#ff8833','早送り'), ('#44ff88','切削'),
                          ('#ffff00','トーチ位置')]:
            tk.Frame(leg, bg=col, width=20, height=4).pack(
                side=tk.LEFT, padx=(8,2))
            tk.Label(leg, text=lbl, bg='#0a0a12', fg='#778899',
                     font=('',8)).pack(side=tk.LEFT, padx=(0,12))

        # ── プログレスバー ──
        self._prog = ttk.Progressbar(win, mode='determinate')
        self._prog.pack(fill=tk.X, padx=8, pady=(0,2))

        # 操作ヒント
        tk.Label(leg, text='ホイール: 拡大縮小 ／ ドラッグ: 移動 ／ ダブルクリック: 全体表示',
                 bg='#0a0a12', fg='#556677', font=('', 8)).pack(side=tk.RIGHT, padx=8)

        # ── Canvas ──
        self._cv = tk.Canvas(win, bg='#050508',
                             highlightthickness=0)
        self._cv.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)
        self._cv.bind('<Configure>', lambda e: self._redraw_all())
        self._cv.bind('<MouseWheel>', self._on_wheel)
        self._cv.bind('<ButtonPress-1>', self._on_pan_start)
        self._cv.bind('<B1-Motion>', self._on_pan_move)
        self._cv.bind('<Double-Button-1>', self._reset_view)

    # ── リセット ────────────────────────────────────────
    def _reset(self):
        self._stop()
        self._target = 0
        if self.moves:
            self._cur_x = self.moves[0]['x']
            self._cur_y = self.moves[0]['y']
        self._trace.clear()
        self._torch_on = False
        self._prog['value'] = 0
        self._info_var.set('▶ を押して開始')
        self._torch_var.set('● トーチOFF')
        self._torch_lbl.config(fg='#ff4444')
        self._play_btn.config(text='▶  再生')
        self._redraw_all()

    def _redraw_all(self):
        """キャンバスをクリアしてDXFジオメトリを再描画"""
        self._cv.delete('all')
        # グリッド
        W = self._cv.winfo_width()  or 800
        H = self._cv.winfo_height() or 600
        for i in range(0, W, 50):
            self._cv.create_line(i, 0, i, H, fill='#111122', width=1)
        for i in range(0, H, 50):
            self._cv.create_line(0, i, W, i, fill='#111122', width=1)
        # DXFジオメトリ
        for entry in self.entries:
            ox, oy = entry['offset_x'], entry['offset_y']
            for path in entry['paths']:
                pts = path.get_display_points()
                if len(pts) < 2:
                    continue
                coords = []
                for p in pts:
                    cx, cy = self._to_canvas(p[0]+ox, p[1]+oy)
                    coords += [cx, cy]
                self._cv.create_line(*coords, fill='#223355',
                                     width=1, tags='geo')
        # 走行済みの軌跡（ズーム・リサイズ後も消えないよう機械座標から再描画）
        for mx1, my1, mx2, my2, rapid in self._trace:
            x1, y1 = self._to_canvas(mx1, my1)
            x2, y2 = self._to_canvas(mx2, my2)
            self._cv.create_line(
                x1, y1, x2, y2,
                fill='#ff8833' if rapid else '#44ff88',
                width=1 if rapid else 2,
                dash=(4, 4) if rapid else None, tags='trace')
        # トーチマーカー
        self._draw_torch(self._cur_x, self._cur_y, self._torch_on)

    def _draw_torch(self, x, y, torch):
        """トーチ位置マーカーを描き直す。戻り値はキャンバス座標"""
        self._cv.delete('torch')
        r  = 6
        tc = '#ffff00' if torch else '#ffffff'
        cx, cy = self._to_canvas(x, y)
        self._cv.create_oval(cx-r, cy-r, cx+r, cy+r,
                             fill=tc, outline='white',
                             width=1, tags='torch')
        return cx, cy

    # ── 再生制御 ────────────────────────────────────────
    def _toggle_play(self):
        if self._playing:
            self._stop()
        else:
            if self._target >= len(self.moves):
                self._reset()
            self._play()

    def _play(self):
        self._playing = True
        self._play_btn.config(text='⏸  一時停止')
        self._tick()

    def _stop(self):
        self._playing = False
        self._play_btn.config(text='▶  再生')
        if self._after_id:
            try:
                self._win.after_cancel(self._after_id)
            except Exception:
                pass
            self._after_id = None

    def _on_speed(self, e=None):
        sel = self._speed_var.get()
        for lbl, val in self.SPEEDS:
            if lbl == sel:
                self._speed = val

    # ── アニメーション本体 ──────────────────────────────
    def _tick(self):
        if not self._playing:
            return
        if self._target >= len(self.moves):
            self._stop()
            self._info_var.set('✅ 完了！')
            self._prog['value'] = 100
            return

        # 1tick分のmm予算を計算（speed倍率を反映）
        move0   = self.moves[self._target]
        mm_budget = (self.MM_PER_TICK_RAP if move0['rapid']
                     else self.MM_PER_TICK_CUT) * self._speed

        nx, ny   = self._cur_x, self._cur_y
        torch    = move0['torch']
        rapid    = move0['rapid']

        # ── mm予算を使い切るまで複数ポイントを処理 ──────
        while mm_budget > 1e-6 and self._target < len(self.moves):
            move  = self.moves[self._target]
            tx, ty = move['x'], move['y']
            torch  = move['torch']
            rapid  = move['rapid']

            dx   = tx - nx
            dy   = ty - ny
            dist = math.hypot(dx, dy)

            if dist < 0.01:          # ほぼ同一点 → スキップ
                self._target += 1
                continue

            t = min(mm_budget / dist, 1.0)
            ex = nx + dx * t
            ey = ny + dy * t

            # 線を描く（ズーム時の再描画用に機械座標でも記録）
            self._trace.append((nx, ny, ex, ey, rapid))
            x1, y1 = self._to_canvas(nx, ny)
            x2, y2 = self._to_canvas(ex, ey)
            color  = '#ff8833' if rapid else '#44ff88'
            dash   = (4, 4)    if rapid else None
            width  = 1         if rapid else 2
            self._cv.create_line(x1, y1, x2, y2,
                                 fill=color, width=width,
                                 dash=dash, tags='trace')

            mm_budget -= dist * t
            nx, ny = ex, ey

            if t >= 1.0:             # このポイントに到達 → 次へ
                self._target += 1
            else:
                break                # 予算切れ

        self._cur_x, self._cur_y = nx, ny

        # トーチマーカー
        self._torch_on = torch
        x2, y2 = self._draw_torch(nx, ny, torch)
        # 切削中の火花（低速時のみ描画してパフォーマンス確保）
        if torch and not rapid and self._speed <= 2.0:
            import random
            for _ in range(4):
                ang = random.uniform(0, 2*math.pi)
                ln  = random.uniform(4, 12)
                sx  = x2 + math.cos(ang)*ln
                sy  = y2 + math.sin(ang)*ln
                sid = self._cv.create_line(
                    x2, y2, sx, sy,
                    fill=random.choice(['#ffaa00','#ffcc44','#ffffff']),
                    width=1, tags='spark')
                self._win.after(60, lambda i=sid: self._cv.delete(i))

        # UI更新
        pct = int(self._target / max(len(self.moves), 1) * 100)
        self._prog['value'] = pct
        self._info_var.set(
            f'{self._target}/{len(self.moves)}  '
            f'X={nx:.1f}  Y={ny:.1f}')
        if torch:
            self._torch_var.set('🔥 トーチON（切断中）')
            self._torch_lbl.config(fg='#ffcc00')
        else:
            self._torch_var.set('● トーチOFF')
            self._torch_lbl.config(fg='#ff4444')

        self._after_id = self._win.after(self.INTERVAL_MS, self._tick)

    def _on_close(self):
        self._stop()
        self._win.destroy()


# ======================================================================
# HeightMapWindow: 高さマップ（不陸補正）の測定点登録
# ======================================================================
class HeightMapWindow:
    def __init__(self, parent, app):
        self.app = app
        self._guide_points = None   # [(label, mx, my), ...] ガイド測定中のみ
        self._guide_idx = 0

        win = tk.Toplevel(parent)
        win.title('📏 高さマップ（不陸補正）')
        win.geometry('440x620')
        win.transient(parent)  # メイン画面の子ウィンドウにして、裏に隠れないようにする
        self._win = win

        tk.Label(
            win,
            text='DXFの四隅＋中央(5点)を自動で順番に回る「ガイド測定」か、\n'
                 '手動でメイン画面のジョグでZ軸を下げ、鉄板に触れた位置で\n'
                 '登録する方法が使えます。切断時はこのデータでZを自動補正します。',
            font=('Yu Gothic UI', 9), fg='#555', justify=tk.LEFT,
        ).pack(padx=10, pady=(10, 4), anchor='w')

        self._pos_label = ttk.Label(win, text='現在位置: ---',
                                     font=('Yu Gothic UI', 10, 'bold'))
        self._pos_label.pack(pady=(0, 4))

        # ── ガイド測定（DXF四隅＋中央）──
        guide_f = ttk.LabelFrame(win, text='📐 ガイド測定（DXFの四隅＋中央を自動で順番に）')
        guide_f.pack(fill=tk.X, padx=10, pady=(0, 6))

        tk.Label(
            guide_f,
            text='①「現在のトーチ位置を起点に切断」にチェックを入れ、\n'
                 '　切断で使う角にトーチを合わせてから「開始」を押す\n'
                 '②自動でその点へ移動するので、ジョグでZ軸を下げて\n'
                 '　鉄板に触れたら「ここで高さを登録」を押す（×5点）',
            font=('', 8), fg='#777', justify=tk.LEFT,
        ).pack(anchor='w', padx=6, pady=(4, 2))

        self._guide_status = ttk.Label(guide_f, text='未開始',
                                       font=('Yu Gothic UI', 9, 'bold'))
        self._guide_status.pack(anchor='w', padx=6, pady=(0, 4))

        self._guide_start_btn = ttk.Button(
            guide_f, text='▶ 開始（1:起点→2〜4:時計回り→5:中央）',
            command=self._start_guide)
        self._guide_start_btn.pack(fill=tk.X, padx=6, pady=(0, 2))

        self._guide_register_btn = ttk.Button(
            guide_f, text='📍 ここで高さを登録', state=tk.DISABLED,
            command=self._guide_register)
        self._guide_register_btn.pack(fill=tk.X, padx=6, pady=(0, 2))

        self._guide_cancel_btn = ttk.Button(
            guide_f, text='✖ ガイド中止', state=tk.DISABLED,
            command=self._cancel_guide)
        self._guide_cancel_btn.pack(fill=tk.X, padx=6, pady=(0, 4))

        ttk.Separator(win, orient=tk.HORIZONTAL).pack(fill=tk.X, padx=10, pady=(0, 4))

        ttk.Button(win, text='📍 （手動）今の位置の高さを登録',
                   command=self._register).pack(fill=tk.X, padx=10, pady=(0, 6))

        list_frame = ttk.Frame(win)
        list_frame.pack(fill=tk.BOTH, expand=True, padx=10)
        cols = ('idx', 'x', 'y', 'z')
        self._tv = ttk.Treeview(list_frame, columns=cols, show='headings', height=8)
        for c, label, w in [('idx', '#', 30), ('x', 'X', 90),
                             ('y', 'Y', 90), ('z', 'Z', 90)]:
            self._tv.heading(c, text=label)
            self._tv.column(c, width=w, anchor='center')
        self._tv.pack(fill=tk.BOTH, expand=True, side=tk.LEFT)
        sb = ttk.Scrollbar(list_frame, orient=tk.VERTICAL, command=self._tv.yview)
        self._tv.config(yscrollcommand=sb.set)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

        # 測定した板の高さの最高・最低・差（板がどれだけ傾いているかの目安）
        self._range_label = ttk.Label(win, text='', font=('Yu Gothic UI', 9, 'bold'))
        self._range_label.pack(padx=10, pady=(4, 0), anchor='w')

        btn_row = ttk.Frame(win)
        btn_row.pack(fill=tk.X, padx=10, pady=6)
        ttk.Button(btn_row, text='選択を削除',
                   command=self._delete_selected).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 2))
        ttk.Button(btn_row, text='全部クリア',
                   command=self._clear_all).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2, 0))

        ttk.Checkbutton(win, text='切断時にこの高さマップで補正する',
                        variable=self.app.height_map_enabled).pack(padx=10, pady=(4, 2), anchor='w')

        ttk.Button(win, text='閉じる', command=win.destroy).pack(fill=tk.X, padx=10, pady=(4, 10))

        self._refresh_list()
        self._update_pos_loop()

    def _update_pos_loop(self):
        if not self._win.winfo_exists():
            return
        self._pos_label.config(
            text=f'現在位置: X={self.app.torch_x:.3f}  '
                 f'Y={self.app.torch_y:.3f}  Z={self.app.torch_z:.3f}')
        self._win.after(300, self._update_pos_loop)

    # ------------------------------------------------------------ ガイド測定
    def _start_guide(self):
        if not self.app.ser or not self.app.ser.is_open:
            messagebox.showwarning('警告', '先に接続してください')
            return
        if self.app.streaming:
            messagebox.showwarning('警告', '切断中は実行できません')
            return
        targets, err = self.app._height_map_guide_targets()
        if err:
            messagebox.showwarning('警告', err)
            return

        msg = 'DXFの四隅＋中央(5点)を順番に自動計測します。\n'
        if self.app.height_map_points:
            msg += '既存の測定点はクリアされます。\n'
        msg += ('各点に移動したら、ジョグでZ軸を下げて鉄板に触れた位置で\n'
                '「ここで高さを登録」を押してください。よろしいですか？')
        if not messagebox.askyesno('確認', msg):
            return

        self.app.height_map_points.clear()
        self._refresh_list()

        # 計測が終わったらこの位置(X,Y,Z)へ戻る。補正の基準が「送信開始位置での
        # 高さ」なので、開始時と同じ位置・高さに戻しておく必要がある
        self._guide_origin = (self.app.torch_x, self.app.torch_y, self.app.torch_z)
        self._guide_points = targets
        self._guide_idx = 0
        self._guide_start_btn.config(state=tk.DISABLED)
        self._guide_register_btn.config(state=tk.NORMAL)
        self._guide_cancel_btn.config(state=tk.NORMAL)
        self._guide_goto_current()

    # 登録後、次の点へ移動する前にZを持ち上げる量(mm)。板が傾いていて次の点の
    # 板が高いと、5mmでは移動中に擦るため10mmにした
    _GUIDE_Z_LIFT = 10.0

    def _guide_goto_current(self):
        label, mx, my = self._guide_points[self._guide_idx]
        n = len(self._guide_points)
        self.app._send_serial(f'G0 X{mx:.3f} Y{my:.3f}')
        self.app._log(
            f'📏 高さマップガイド: ポイント{self._guide_idx + 1}/{n}（{label}）'
            f' X{mx:.3f} Y{my:.3f} へ移動', 'info')
        self._guide_status.config(
            text=f'ポイント {self._guide_idx + 1}/{n}（{label}）: '
                 'ジョグでZを合わせて登録してください')

    def _guide_register(self):
        if not self._guide_points:
            return
        pt = (self.app.torch_x, self.app.torch_y, self.app.torch_z)
        self.app.height_map_points.append(pt)
        self._refresh_list()

        # 登録後、次の点へ移動する前にZを少し持ち上げる
        # （鉄板を擦らないための安全策）
        self.app._send_serial('G91')
        self.app._send_serial(f'G0 Z{self._GUIDE_Z_LIFT:.3f}')
        self.app._send_serial('G90')

        self._guide_idx += 1
        if self._guide_idx >= len(self._guide_points):
            self._guide_return_to_origin(max(z for _, _, z in self.app.height_map_points))
            self._guide_status.config(text='✅ 5点すべて計測完了（開始位置へ戻りました）')
            self._guide_points = None
            self._guide_register_btn.config(state=tk.DISABLED)
            self._guide_cancel_btn.config(state=tk.DISABLED)
            self._guide_start_btn.config(state=tk.NORMAL)
            messagebox.showinfo(
                '完了',
                '高さマップの計測が完了しました。\n'
                'トーチは開始時の位置に戻っています。\n'
                '「切断時にこの高さマップで補正する」にチェックが\n'
                '入っていると、切断時にこのデータで補正されます。')
        else:
            self._guide_goto_current()

    def _guide_return_to_origin(self, last_z):
        """5点の計測が終わったあと、ガイド開始時の位置(X,Y,Z)へ戻る。
        板を擦らないよう、先にZを「測定した最も高い板の高さ＋持ち上げ量」と
        開始時Zの高い方まで上げ、XYを動かしてから、最後に開始時のZへ下ろす。"""
        ox, oy, oz = self._guide_origin
        safe_z = max(last_z + self._GUIDE_Z_LIFT, oz)
        self.app._send_serial('G90')
        self.app._send_serial(f'G0 Z{safe_z:.3f}')
        self.app._send_serial(f'G0 X{ox:.3f} Y{oy:.3f}')
        self.app._send_serial(f'G0 Z{oz:.3f}')
        self.app._log(
            f'📏 高さマップガイド: 開始位置 X{ox:.3f} Y{oy:.3f} Z{oz:.3f} へ戻ります',
            'info')

    def _cancel_guide(self):
        self._guide_points = None
        self._guide_idx = 0
        self._guide_status.config(text='中止しました')
        self._guide_register_btn.config(state=tk.DISABLED)
        self._guide_cancel_btn.config(state=tk.DISABLED)
        self._guide_start_btn.config(state=tk.NORMAL)

    # ------------------------------------------------------------ 手動登録・一覧
    def _register(self):
        pt = (self.app.torch_x, self.app.torch_y, self.app.torch_z)
        self.app.height_map_points.append(pt)
        self._refresh_list()

    def _refresh_list(self):
        self._tv.delete(*self._tv.get_children())
        for i, (x, y, z) in enumerate(self.app.height_map_points):
            self._tv.insert('', tk.END, iid=str(i),
                             values=(i + 1, f'{x:.3f}', f'{y:.3f}', f'{z:.3f}'))
        zs = [z for _, _, z in self.app.height_map_points]
        if zs:
            self._range_label.config(
                text=f'最高 {max(zs):.3f} / 最低 {min(zs):.3f} / 差 {max(zs) - min(zs):.3f} mm')
        else:
            self._range_label.config(text='')

    def _delete_selected(self):
        sel = self._tv.selection()
        if not sel:
            return
        idx = int(sel[0])
        del self.app.height_map_points[idx]
        self._refresh_list()

    def _clear_all(self):
        if not self.app.height_map_points:
            return
        if messagebox.askyesno('確認', '登録した測定点を全部削除しますか？'):
            self.app.height_map_points.clear()
            self._refresh_list()


# ======================================================================
# CamEditorWindow: 切断順序・リードイン方向 手動編集
# ======================================================================
class CamEditorWindow:
    def __init__(self, parent, dxf_entries, app):
        self.app = app
        self.plan = app.get_cam_plan()[:]   # コピー

        win = tk.Toplevel(parent)
        win.title('⚙ CAM編集 - 切断順序 / リードイン方向')
        win.geometry('700x520')
        self._win = win
        win.protocol('WM_DELETE_WINDOW', self._on_close_editor)

        # ── 説明 ──
        tk.Label(win,
                 text='行をクリック → キャンバスで場所を確認  ／  ↑↓で順序変更  ／  ダブルクリックでリードイン切替',
                 font=('Yu Gothic UI', 9), fg='#555').pack(pady=(8, 2))

        # ── テーブル ──
        frame = ttk.Frame(win)
        frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=4)

        cols = ('order', 'type', 'leadin', 'name')
        self._tv = ttk.Treeview(frame, columns=cols, show='headings',
                                selectmode='browse', height=16)
        self._tv.heading('order',  text='順番')
        self._tv.heading('type',   text='種類')
        self._tv.heading('leadin', text='リードイン方向')
        self._tv.heading('name',   text='パス名')
        self._tv.column('order',  width=55,  anchor='center')
        self._tv.column('type',   width=70,  anchor='center')
        self._tv.column('leadin', width=130, anchor='center')
        self._tv.column('name',   width=380, anchor='w')

        sb = ttk.Scrollbar(frame, command=self._tv.yview)
        self._tv.configure(yscrollcommand=sb.set)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self._tv.pack(fill=tk.BOTH, expand=True)
        self._tv.bind('<Double-1>',          self._on_double_click)
        self._tv.bind('<<TreeviewSelect>>', self._on_select)
        self._tv.tag_configure('outer',    background='#fff3e0')
        self._tv.tag_configure('inner',    background='#e8f5e9')
        self._tv.tag_configure('selected', background='#fffacd')

        # ── ボタン行 ──
        btn_frame = ttk.Frame(win)
        btn_frame.pack(fill=tk.X, padx=10, pady=6)

        ttk.Button(btn_frame, text='⬆ 上へ',
                   command=self._move_up).pack(side=tk.LEFT, padx=3)
        ttk.Button(btn_frame, text='⬇ 下へ',
                   command=self._move_down).pack(side=tk.LEFT, padx=3)

        ttk.Separator(btn_frame, orient=tk.VERTICAL).pack(
            side=tk.LEFT, fill=tk.Y, padx=8)

        ttk.Button(btn_frame, text='🔄 リードイン切替 (内側↔外側)',
                   command=self._toggle_leadin).pack(side=tk.LEFT, padx=3)

        ttk.Separator(btn_frame, orient=tk.VERTICAL).pack(
            side=tk.LEFT, fill=tk.Y, padx=8)

        ttk.Button(btn_frame, text='🎯 ここへ移動',
                   command=self._goto_selected).pack(side=tk.LEFT, padx=3)

        ttk.Separator(btn_frame, orient=tk.VERTICAL).pack(
            side=tk.LEFT, fill=tk.Y, padx=8)

        ttk.Button(btn_frame, text='🔃 自動順序に戻す',
                   command=self._auto_order).pack(side=tk.LEFT, padx=3)

        ttk.Button(btn_frame, text='✅ 適用して閉じる',
                   command=self._apply).pack(side=tk.RIGHT, padx=3)
        ttk.Button(btn_frame, text='キャンセル',
                   command=win.destroy).pack(side=tk.RIGHT, padx=3)

        # ── 保存/読み込み行 ──
        io_frame = ttk.Frame(win)
        io_frame.pack(fill=tk.X, padx=10, pady=(0, 4))
        ttk.Button(io_frame, text='💾 この計画を保存',
                   command=self._save_plan).pack(side=tk.LEFT, padx=3)
        ttk.Button(io_frame, text='📂 計画を読み込み',
                   command=self._load_plan).pack(side=tk.LEFT, padx=3)

        # ── 凡例 ──
        leg = ttk.Frame(win)
        leg.pack(fill=tk.X, padx=10, pady=(0, 6))
        tk.Frame(leg, bg='#e8f5e9', width=16, height=12).pack(side=tk.LEFT, padx=(0,3))
        tk.Label(leg, text='穴(内径カット)', font=('',8)).pack(side=tk.LEFT, padx=(0,12))
        tk.Frame(leg, bg='#fff3e0', width=16, height=12).pack(side=tk.LEFT, padx=(0,3))
        tk.Label(leg, text='外形カット', font=('',8)).pack(side=tk.LEFT)
        tk.Label(leg,
                 text='  ※ ダブルクリックでリードイン方向を切替',
                 font=('', 8), fg='#888').pack(side=tk.RIGHT)

        self._refresh()

    def _refresh(self):
        self._tv.delete(*self._tv.get_children())
        for i, item in enumerate(self.plan):
            is_inner = item['is_inner']
            leadin   = item.get('leadin', 'inside')
            ptype    = '穴' if is_inner else '外形'
            ldlabel  = '← 内側から' if leadin == 'inside' else '→ 外側から'
            tag      = 'inner' if is_inner else 'outer'
            self._tv.insert('', 'end',
                            iid=str(i),
                            values=(i+1, ptype, ldlabel, item['label']),
                            tags=(tag,))

    def _selected_idx(self):
        sel = self._tv.selection()
        return int(sel[0]) if sel else None

    def _move_up(self):
        idx = self._selected_idx()
        if idx is None or idx == 0:
            return
        self.plan[idx-1], self.plan[idx] = self.plan[idx], self.plan[idx-1]
        self._refresh()
        self._tv.selection_set(str(idx-1))
        self._tv.see(str(idx-1))

    def _move_down(self):
        idx = self._selected_idx()
        if idx is None or idx >= len(self.plan)-1:
            return
        self.plan[idx], self.plan[idx+1] = self.plan[idx+1], self.plan[idx]
        self._refresh()
        self._tv.selection_set(str(idx+1))
        self._tv.see(str(idx+1))

    def _toggle_leadin(self):
        idx = self._selected_idx()
        if idx is None:
            return
        cur = self.plan[idx].get('leadin', 'inside')
        self.plan[idx]['leadin'] = 'outside' if cur == 'inside' else 'inside'
        self._refresh()
        self._tv.selection_set(str(idx))

    def _on_select(self, e=None):
        """行選択 → メインキャンバスでパスをハイライト"""
        idx = self._selected_idx()
        if idx is None:
            self.app.clear_highlight()
            return
        item = self.plan[idx]
        self.app.highlight_path(item['entry'], item['path_idx'])

    def _goto_selected(self):
        """選択パスの開始点へマシンを移動（G0）"""
        idx = self._selected_idx()
        if idx is None:
            messagebox.showwarning('未選択', 'パスを選択してください', parent=self._win)
            return

        # シリアル接続確認
        if not self.app.ser or not self.app.ser.is_open:
            messagebox.showwarning('未接続',
                                   '先にシリアル接続してください\n'
                                   '（設定タブ → 接続ボタン）',
                                   parent=self._win)
            return

        item = self.plan[idx]
        entry    = item['entry']
        path     = item['path']
        ox = entry.get('offset_x', 0.0)
        oy = entry.get('offset_y', 0.0)

        # パスの開始点を取得
        if path.segments:
            sx = path.segments[0].start[0] + ox
            sy = path.segments[0].start[1] + oy
        else:
            messagebox.showwarning('エラー', 'パスに座標がありません', parent=self._win)
            return

        msg = (f'トーチを以下の位置に移動します:\n\n'
               f'  X = {sx:.3f} mm\n'
               f'  Y = {sy:.3f} mm\n\n'
               f'よろしいですか？')
        if not messagebox.askyesno('移動確認', msg, parent=self._win):
            return

        safe_z = float(self.app._get_settings().get('safe_z', 5.0)) \
            if hasattr(self.app, '_get_settings') else 5.0

        # 安全高さに上げてから移動
        self.app._send_serial(f'G0 Z{safe_z:.3f}')
        self.app._send_serial(f'G0 X{sx:.3f} Y{sy:.3f}')

    def _on_double_click(self, e):
        self._toggle_leadin()

    def _auto_order(self):
        from gcode_generator import _hierarchical_order
        new_plan = []
        for entry in self.app.dxf_entries:
            ox = entry.get('offset_x', 0.0)
            oy = entry.get('offset_y', 0.0)
            order, inner_flags = _hierarchical_order(
                entry['paths'], ox, oy, stencil=self.app.stencil_mode.get())
            for idx in order:
                path  = entry['paths'][idx]
                ptype = '穴' if inner_flags[idx] else '外形'
                # 既存の leadin 設定を引き継ぐ
                old = next((p for p in self.plan
                            if p['entry'] is entry and p['path_idx'] == idx), None)
                new_plan.append({
                    'entry':    entry,
                    'path_idx': idx,
                    'path':     path,
                    'is_inner': inner_flags[idx],
                    'leadin':   old['leadin'] if old else
                                ('inside' if inner_flags[idx] else 'outside'),
                    'label':    f"{entry['name']} [{ptype}]",
                })
        self.plan = new_plan
        self._refresh()

    def _apply(self):
        self.app.apply_cam_plan(self.plan)
        self.app.clear_highlight()
        messagebox.showinfo('適用完了',
                            f'{len(self.plan)}パスのCAM計画を適用しました。\n'
                            '「▶ プレビュー」または「💾 保存」で確認できます。')
        self._win.destroy()

    def _save_plan(self):
        """CAMエディター内から計画を保存"""
        import json
        from tkinter import filedialog as fd
        filename = fd.asksaveasfilename(
            parent=self._win,
            title='CAM計画を保存',
            defaultextension='.cam_plan.json',
            filetypes=[('CAM計画ファイル', '*.cam_plan.json'),
                       ('JSONファイル', '*.json')]
        )
        if not filename:
            return
        data = {
            '_comment': 'Plasma CAM plan — cutting order & lead-in settings',
            'plan': [
                {
                    'entry_name': item['entry']['name'],
                    'path_idx':   item['path_idx'],
                    'is_inner':   item['is_inner'],
                    'leadin':     item.get('leadin', 'inside'),
                    'label':      item.get('label', ''),
                }
                for item in self.plan
            ]
        }
        try:
            with open(filename, 'w', encoding='utf-8') as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            messagebox.showinfo('完了', f'CAM計画を保存しました:\n{filename}',
                                parent=self._win)
        except Exception as e:
            messagebox.showerror('エラー', f'保存に失敗:\n{e}', parent=self._win)

    def _load_plan(self):
        """CAMエディター内から計画を読み込み"""
        import json
        from tkinter import filedialog as fd
        filename = fd.askopenfilename(
            parent=self._win,
            title='CAM計画を読み込み',
            filetypes=[('CAM計画ファイル', '*.cam_plan.json'),
                       ('JSONファイル', '*.json')]
        )
        if not filename:
            return
        try:
            with open(filename, 'r', encoding='utf-8') as f:
                data = json.load(f)
        except Exception as e:
            messagebox.showerror('エラー', f'読み込み失敗:\n{e}', parent=self._win)
            return

        saved = data.get('plan', [])
        entry_map = {e['name']: e for e in self.app.dxf_entries}
        new_plan = []
        missing  = []
        for item in saved:
            name     = item.get('entry_name', '')
            path_idx = item.get('path_idx', 0)
            entry    = entry_map.get(name)
            if entry is None or path_idx >= len(entry['paths']):
                missing.append(f'{name}[{path_idx}]')
                continue
            new_plan.append({
                'entry':    entry,
                'path_idx': path_idx,
                'path':     entry['paths'][path_idx],
                'is_inner': item.get('is_inner', False),
                'leadin':   item.get('leadin', 'inside'),
                'label':    item.get('label', name),
            })

        if not new_plan:
            messagebox.showerror('エラー', '読み込めるパスがありませんでした。',
                                 parent=self._win)
            return

        self.plan = new_plan
        self._refresh()
        msg = f'{len(new_plan)}パスを読み込みました'
        if missing:
            msg += f'\n⚠ 見つからなかったパス: {len(missing)}件'
        messagebox.showinfo('完了', msg, parent=self._win)

    def _on_close_editor(self):
        self.app.clear_highlight()
        self._win.destroy()


if __name__ == '__main__':
    try:  # タスクバーで他のPythonアプリと同じアイコンにまとめられないよう固有IDを設定
        from ctypes import windll
        windll.shell32.SetCurrentProcessExplicitAppUserModelID('PlasmaCam')
    except Exception:
        pass
    root = TkinterDnD.Tk()
    try:  # ウィンドウ・タスクバーに自分のアイコンを表示
        import sys
        # PyInstaller EXE時は展開先(_MEIPASS)、ソース実行時はこのファイルの場所
        base = getattr(sys, '_MEIPASS', os.path.dirname(os.path.abspath(__file__)))
        root.iconbitmap(os.path.join(base, 'plasma_cam.ico'))
    except Exception:
        pass
    app = PlasmaCamApp(root)
    root.mainloop()
