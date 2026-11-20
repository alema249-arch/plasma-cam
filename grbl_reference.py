"""GRBL設定($$)の「項目・意味・正常値」を印刷用HTMLにまとめる。

正常値は、2026-11-20 にユーザーが実機の $$ を貼った値（Zの速度・加速度を
下げた後の現在の設定）を基準にしている。意味は一般的なGRBLの説明で、
MKS DLC32 MAX 独自の項目（$41〜$50、$453〜$457）は項目名のみ。
"""
import datetime
import html

# (番号, 項目名, 意味, 正常値, 補足)
GROUPS = [
    ('Wi-Fi（基板の無線）', [
        ('51', 'Wi-Fi(親機) 名前', '基板が出すWi-Fiの名前。iPhoneなどはこれを選んでつなぐ', '—',
         '基板のアドレスは 192.168.4.1'),
        ('52', 'Wi-Fi(親機) パスワード', '基板のWi-Fiに入るためのパスワード', '—',
         '「今の値」欄に出る。紙の取り扱いに注意'),
        ('53', 'Wi-Fi(子機) 名前', '基板が別のWi-Fiにつなぐときの、相手の名前', '—', ''),
        ('54', 'Wi-Fi(子機) パスワード', '基板が別のWi-Fiにつなぐときの、相手のパスワード', '—', ''),
    ]),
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


def _same(a, b):
    """'1000' と '1000.000' のような書き方の違いは同じ値として扱う"""
    try:
        return abs(float(a) - float(b)) < 1e-6
    except (TypeError, ValueError):
        return str(a).strip() == str(b).strip()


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
                continue          # 未使用のB・C軸は省く
            cls = ''
            cur_cell = ''
            if show_cur:
                cv = current.get(key)
                if cv is None:
                    cur_cell = '<td class="num">-</td>'
                else:
                    if normal != '—' and not _same(cv, normal):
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
    """印刷用HTMLを返す（A4縦・1ページ）。current は直近に読んだ {'0':'10', ...}
    （無ければ空）。あれば「今の値」欄を付け、正常値と違う行を赤くする。
    文字の大きさは、ページの高さいっぱいに収まる最大の大きさへ自動で合わせる。"""
    current = current or {}
    show_cur = bool(current)
    table_html, diff = _table(GROUPS, current, show_cur)
    now = datetime.datetime.now().strftime('%Y-%m-%d %H:%M')
    summary = ''
    if show_cur:
        summary = (f'<span class="sum">　今の値が正常値と違う項目: <b>{diff}件</b>'
                   '（赤い行）</span>')
    return f'''<!doctype html>
<html lang="ja"><head><meta charset="utf-8">
<title>GRBL設定一覧（正常値と意味）</title>
<style>
  html, body {{ margin: 0; padding: 0; }}
  body {{ font-family: "Yu Gothic UI", "Meiryo", sans-serif; color: #111; }}
  /* A4縦(210mm)から左右の余白7mmずつを引いた幅。画面と印刷で同じ折り返しにする */
  #wrap {{ width: 196mm; font-size: calc(8pt * var(--s, 1)); }}
  h1 {{ font-size: 1.75em; margin: 0 0 .15em; display: inline; }}
  p {{ font-size: .94em; margin: .1em 0 .4em; }}
  .sum {{ font-size: 1.1em; }}
  table {{ border-collapse: collapse; width: 100%; }}
  th, td {{ border: 1px solid #999; padding: .12em .5em; font-size: 1em; vertical-align: top; }}
  th {{ background: #e8e8e8; }}
  .grp td {{ background: #d6e4f0; font-weight: bold; }}
  .num {{ text-align: right; white-space: nowrap; font-family: Consolas, monospace; }}
  .diff td {{ background: #fde0e0; }}
  tr:not(.grp) td:nth-child(2) {{ white-space: nowrap; }}
  tr {{ page-break-inside: avoid; }}
  @page {{ size: A4 portrait; margin: 7mm; }}
</style></head><body>
<div id="wrap">
<h1>GRBL設定一覧（正常値と意味）</h1>{summary}
<p>作成: {now}　／　機種: MKS DLC32 MAX（plasma-cam用）　／　正常値は実機の$$（Z速度を下げた後の設定）　／　
B・C軸は未使用のため省略　／　Wi-Fiのパスワードを含みます（紙の取り扱いに注意）</p>
{table_html}
</div>
<script>
// ページの高さ(A4縦 297mm − 余白14mm)いっぱいに収まる最大の文字倍率を二分探索で求める
function fitPage() {{
  var w = document.getElementById('wrap');
  var avail = (283 / 25.4) * 96;
  var lo = 0.5, hi = 3.0;
  for (var i = 0; i < 24; i++) {{
    var mid = (lo + hi) / 2;
    w.style.setProperty('--s', mid);
    if (w.offsetHeight <= avail) lo = mid; else hi = mid;
  }}
  w.style.setProperty('--s', lo * 0.998);
}}
window.addEventListener('load', fitPage);
</script>
</body></html>'''
