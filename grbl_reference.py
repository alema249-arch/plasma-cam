"""GRBL設定($$)の「項目・意味・正常値」を印刷用HTMLにまとめる。

正常値は、2026-11-20 にユーザーが実機の $$ を貼った値（Zの速度・加速度を
下げた後の現在の設定）を基準にしている。意味は一般的なGRBLの説明で、
MKS DLC32 MAX 独自の項目（$41〜$50、$453〜$457）は項目名のみ。
"""
import datetime
import html

# (番号, 項目名, 意味, 正常値, 補足)
GROUPS = [
    ('ステッピングモーター', [
        ('0', 'パルス幅', 'モーターへ送る1パルスの長さ(マイクロ秒)', '10', ''),
        ('1', '待機時間', '止まってから、モーターの力を抜くまでの時間(ms)。255で常に力を入れたまま',
         '10', 'ピアス待機中にズレる場合は255を検討'),
        ('2', 'パルス反転', 'ステップ信号の極性(ビット指定)', '0', ''),
        ('3', '方向反転', '動く向きの反転(ビット: X=1, Y=2, Z=4, A=8 の合計)', '13',
         '13 = X・Z・A を反転。変えると動く向きが逆になる'),
        ('4', 'イネーブル反転', 'モーター使用許可信号の極性', '0', ''),
    ]),
    ('スイッチ・レポート', [
        ('5', 'リミット反転', 'リミットスイッチの極性', '1', ''),
        ('6', 'プローブ反転', 'プローブ入力の極性', '1', ''),
        ('10', 'ステータス報告', '状態表示(?)に含める内容', '1', ''),
        ('11', 'ジャンクション偏差', '角を曲がるときの速度の落とし具合(mm)', '0.010', ''),
        ('12', '円弧許容誤差', '円弧を直線で近似するときの誤差(mm)', '0.002', ''),
        ('13', 'インチ表示', '0=mm、1=インチで状態表示', '0', ''),
    ]),
    ('リミット・原点復帰', [
        ('20', 'ソフトリミット', '可動範囲を超える指令を止める機能', '0', ''),
        ('21', 'ハードリミット', 'リミットスイッチで止める機能', '1', ''),
        ('22', '原点復帰', '原点復帰($H)を使うか', '1', ''),
        ('23', '原点復帰の向き', '原点復帰で動く向きの反転', '0', ''),
        ('24', '原点復帰 低速', 'スイッチを正確に探すときの速さ(mm/min)', '300', ''),
        ('25', '原点復帰 高速', 'スイッチを探しに行く速さ(mm/min)', '3000', ''),
        ('26', 'デバウンス', 'スイッチのチャタリング除去時間(ms)', '250', ''),
        ('27', '戻り距離', '原点復帰のあと、スイッチから離れる距離(mm)', '1', ''),
    ]),
    ('トーチ（スピンドル）', [
        ('28', 'PWM周波数', 'スピンドル出力(PWM)の周波数(Hz)', '1000', ''),
        ('30', '最大S値', 'M3 S… の最大値。S1000が出力100%',
         '1000', 'トーチ着火は M3 S1000 固定。必ず1000'),
        ('31', '最小S値', 'M3 S… の最小値', '0', ''),
        ('32', 'レーザーモード', '1=レーザー用(移動中は自動で出力0)', '0',
         'plasma-camは0を前提'),
    ]),
    ('MKS DLC32 MAX 独自項目', [
        ('55', 'ホームモード', '(MKS独自)', '1', ''),
        ('41', 'ブザー', '(MKS独自)', '1', ''),
        ('42', 'プローブ有効', '(MKS独自)', '0', ''),
        ('43', '炎検出有効', '(MKS独自)', '0', ''),
        ('44', 'エア冷却有効', '(MKS独自)', '1', ''),
        ('45', '印刷モード選択', '(MKS独自)', '0', ''),
        ('46', 'UARTボーレート', '(MKS独自)', '1', ''),
        ('47', 'UART1有効', '(MKS独自)', '1', ''),
        ('48', 'セーフティドア有効', '(MKS独自)', '0', ''),
        ('50', 'Wi-Fiモード', '(MKS独自)', '1', ''),
        ('453', '刃物の厚さ', '(MKS独自)', '10', ''),
        ('454', '刃物の厚さ', '(MKS独自)', '1', ''),
        ('455', '刃物の厚さ', '(MKS独自)', '10', ''),
        ('456', '刃物の厚さ', '(MKS独自)', '30', ''),
        ('457', '刃物の厚さ', '(MKS独自)', '80', ''),
    ]),
    ('1mmあたりのステップ数', [
        ('100', 'X', 'Xを1mm動かすのに必要なステップ数', '80', ''),
        ('101', 'Y', 'Yを1mm動かすのに必要なステップ数', '80', ''),
        ('102', 'Z', 'Zを1mm動かすのに必要なステップ数', '800',
         '10mm指示で実際に10mm動くことを確認済み'),
        ('103', 'A', 'Aを1mm動かすのに必要なステップ数', '80', 'Xと同じにする'),
        ('104', 'B', '', '100', '未使用'),
        ('105', 'C', '', '100', '未使用'),
    ]),
    ('最高速度 (mm/min)', [
        ('110', 'X', 'Xの最高速度', '5000', ''),
        ('111', 'Y', 'Yの最高速度', '5000', ''),
        ('112', 'Z', 'Zの最高速度', '1000', '速いと脱調する。下げて調整'),
        ('113', 'A', 'Aの最高速度', '8000', 'X以上にしておく（AはXと同じ動き）'),
        ('114', 'B', '', '1000', '未使用'),
        ('115', 'C', '', '1000', '未使用'),
    ]),
    ('加速度 (mm/s²)', [
        ('120', 'X', 'Xの加速・減速の強さ', '500', ''),
        ('121', 'Y', 'Yの加速・減速の強さ', '500', ''),
        ('122', 'Z', 'Zの加速・減速の強さ', '200', '大きいと脱調しやすい'),
        ('123', 'A', 'Aの加速・減速の強さ', '500', 'Xと同じかそれ以上にする'),
        ('124', 'B', '', '200', '未使用'),
        ('125', 'C', '', '200', '未使用'),
    ]),
    ('最大移動量 (mm)', [
        ('130', 'X', 'Xの可動範囲', '300', 'ソフトリミットOFFのため実際は未使用'),
        ('131', 'Y', 'Yの可動範囲', '300', 'ソフトリミットOFFのため実際は未使用'),
        ('132', 'Z', 'Zの可動範囲', '80', ''),
        ('133', 'A', 'Aの可動範囲', '80', ''),
        ('134', 'B', '', '300', '未使用'),
        ('135', 'C', '', '300', '未使用'),
    ]),
]

# 画面や印刷に出さない項目（Wi-Fiの名前・パスワード）
_HIDDEN = [('54', 'Wi-Fi(STA) パスワード'), ('53', 'Wi-Fi(STA) 名前'),
           ('52', 'Wi-Fi(AP) パスワード'), ('51', 'Wi-Fi(AP) 名前')]


def _same(a, b):
    """'1000' と '1000.000' のような書き方の違いは同じ値として扱う"""
    try:
        return abs(float(a) - float(b)) < 1e-6
    except (TypeError, ValueError):
        return str(a).strip() == str(b).strip()


# 左右2列に分ける（A4横1ページに収めるため）。左に入れるグループ名。残りは右
_LEFT_TITLES = {'ステッピングモーター', 'スイッチ・レポート', 'リミット・原点復帰',
                'トーチ（スピンドル）', '1mmあたりのステップ数'}


def _table(groups, current, show_cur):
    """グループの一覧を1つの表(HTML)にする。戻り値: (HTML, 正常値と違う件数)"""
    span = 6 if show_cur else 5
    head_cur = '<th>今の値</th>' if show_cur else ''
    out = [f'<table><tr><th>番号</th><th>項目</th><th>意味</th><th>正常値</th>'
           f'{head_cur}<th>補足</th></tr>']
    diff_count = 0
    for title, rows in groups:
        out.append(f'<tr class="grp"><td colspan="{span}">{html.escape(title)}</td></tr>')
        for key, name, meaning, normal, note in rows:
            if name in ('B', 'C'):
                continue          # 未使用のB・C軸は省いて1ページに収める
            cls = ''
            cur_cell = ''
            if show_cur:
                cv = current.get(key)
                if cv is None:
                    cur_cell = '<td class="num">-</td>'
                else:
                    if not _same(cv, normal):
                        cls = ' class="diff"'
                        diff_count += 1
                    cur_cell = f'<td class="num">{html.escape(cv)}</td>'
            out.append(
                f'<tr{cls}><td class="num">${key}</td><td>{html.escape(name)}</td>'
                f'<td>{html.escape(meaning)}</td><td class="num">{html.escape(normal)}</td>'
                f'{cur_cell}<td>{html.escape(note)}</td></tr>')
    out.append('</table>')
    return ''.join(out), diff_count


def build_html(current=None):
    """印刷用HTMLを返す（A4横・1ページ）。current は直近に読んだ {'0':'10', ...}
    （無ければ空）。あれば「今の値」欄を付け、正常値と違う行を赤くする。"""
    current = current or {}
    show_cur = bool(current)
    left = [g for g in GROUPS if g[0] in _LEFT_TITLES]
    right = [g for g in GROUPS if g[0] not in _LEFT_TITLES]
    left_html, d1 = _table(left, current, show_cur)
    right_html, d2 = _table(right, current, show_cur)
    hidden = '、'.join(f'${k}({n})' for k, n in _HIDDEN)
    now = datetime.datetime.now().strftime('%Y-%m-%d %H:%M')
    summary = ''
    if show_cur:
        summary = (f'<span class="sum">　今の値が正常値と違う項目: <b>{d1 + d2}件</b>'
                   '（赤い行）</span>')
    return f'''<!doctype html>
<html lang="ja"><head><meta charset="utf-8">
<title>GRBL設定一覧（正常値と意味）</title>
<style>
  body {{ font-family: "Yu Gothic UI", "Meiryo", sans-serif; margin: 0; color: #111; }}
  #wrap {{ padding: 6px 8px; }}
  h1 {{ font-size: 13pt; margin: 0 0 2px; display: inline; }}
  p {{ font-size: 7.5pt; margin: 1px 0 4px; }}
  .sum {{ font-size: 9pt; }}
  .cols {{ display: flex; gap: 8px; align-items: flex-start; }}
  .cols > div {{ flex: 1; min-width: 0; }}
  table {{ border-collapse: collapse; width: 100%; }}
  th, td {{ border: 1px solid #999; padding: 1px 3px; font-size: 7.5pt; vertical-align: top; }}
  th {{ background: #e8e8e8; }}
  tr:not(.grp) td:nth-child(2) {{ white-space: nowrap; }}
  .grp td {{ background: #d6e4f0; font-weight: bold; }}
  .num {{ text-align: right; white-space: nowrap; font-family: Consolas, monospace; }}
  .diff td {{ background: #fde0e0; }}
  tr {{ page-break-inside: avoid; }}
  @page {{ size: A4 landscape; margin: 6mm; }}
</style></head><body>
<div id="wrap">
<h1>GRBL設定一覧（正常値と意味）</h1>{summary}
<p>作成: {now}　／　機種: MKS DLC32 MAX（plasma-cam用）　／　正常値は実機の$$（Z速度を下げた後の設定）　／　
B・C軸は未使用のため省略　／　パスワード等を含む項目は印刷していません: {html.escape(hidden)}</p>
<div class="cols"><div>{left_html}</div><div>{right_html}</div></div>
</div>
<script>
// 印刷時に1ページへ収まらなければ、収まる大きさまで縮小する（A4横の印刷範囲 約198mm）
function fitOnePage() {{
  var w = document.getElementById('wrap');
  w.style.zoom = 1;
  var avail = (198 / 25.4) * 96;
  var h = w.scrollHeight;
  if (h > avail) {{ w.style.zoom = (avail / h) * 0.97; }}
}}
window.addEventListener('beforeprint', fitOnePage);
window.addEventListener('afterprint', function() {{ document.getElementById('wrap').style.zoom = 1; }});
</script>
</body></html>'''
