import json, os

SETTINGS_FILE = os.path.join(os.path.dirname(__file__), 'pierce_settings.json')
# GRBL設定($$)のバックアップ保存先（ノイズ等で設定が化けたとき復元に使う）
GRBL_BACKUP_FILE = os.path.join(os.path.dirname(__file__), 'grbl_backup.json')

DEFAULT_SETTINGS = {
    'feed_rate':           '3000',
    'kerf_width':          '1.5',
    'lead_in_length':      '5.0',
    'lead_in_type':        'line',
    'lead_out_length':     '3.0',
    'pierce_delay':        '0.5',
    'post_cut_delay':      '0.0',
    'pierce_z_height':     '0.5',
    'cut_z_height':        '1.5',
    'home_z_clearance':    '10.0',
    'hot_start_distance':  '50.0',
    'hot_start_time':      '2.5',
    'hot_pierce_ms':       '800',
    'cold_pierce_ms':      '2400',
    'rapid_speed':         '5000',
}

# 板厚(mm) → カット速度(mm/min) の初期値。
# あくまで仮の目安。実機（XY最大2000mm/min）で切って「登録」で上書きすること。
DEFAULT_THICKNESS_SPEEDS = {
    '1.0': '2000',
    '1.6': '1800',
    '2.3': '1500',
    '3.2': '1200',
    '4.5': '900',
    '6.0': '600',
    '9.0': '350',
}

def load():
    if not os.path.exists(SETTINGS_FILE):
        return dict(DEFAULT_SETTINGS), dict(DEFAULT_THICKNESS_SPEEDS)
    try:
        with open(SETTINGS_FILE, 'r', encoding='utf-8') as f:
            data = json.load(f)
        settings = {**DEFAULT_SETTINGS, **data.get('settings', {})}
        thickness = data.get('thickness_speeds') or dict(DEFAULT_THICKNESS_SPEEDS)
        return settings, thickness
    except Exception:
        return dict(DEFAULT_SETTINGS), dict(DEFAULT_THICKNESS_SPEEDS)

def save(settings: dict, thickness_speeds: dict):
    try:
        with open(SETTINGS_FILE, 'w', encoding='utf-8') as f:
            json.dump({'settings': settings, 'thickness_speeds': thickness_speeds},
                      f, ensure_ascii=False, indent=2)
    except Exception as e:
        print(f'設定保存失敗: {e}')


def save_grbl(values: dict):
    """GRBL設定($N=値)のバックアップを保存する。values は {'0':'10', '3':'1', ...}"""
    with open(GRBL_BACKUP_FILE, 'w', encoding='utf-8') as f:
        json.dump(values, f, ensure_ascii=False, indent=2)


def load_grbl():
    """GRBL設定バックアップを読む。無ければ None。"""
    if not os.path.exists(GRBL_BACKUP_FILE):
        return None
    try:
        with open(GRBL_BACKUP_FILE, 'r', encoding='utf-8') as f:
            data = json.load(f)
        return data if isinstance(data, dict) and data else None
    except Exception:
        return None
