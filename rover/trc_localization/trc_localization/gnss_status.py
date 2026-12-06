"""GNSS ドライバ（gnss_fix）の測位の状態を読み解く（ROS のメッセージの中身だけ使う。テストしやすいように分けた）。

gnss_fix の /gnss/best の status:
  STATUS_NO_FIX は出ない（有効な位置解だけ）。単独測位は STATUS_FIX、RTK（Fix・Float とも）は STATUS_GBAS_FIX
gnss_fix の /diagnostics（1 Hz）の値 fix_mode:
  no_fix / gnss（単独など）/ rtk_float / rtk_fixed / clas_fixed（CLAS の補正を使った RTK Fix）
"""

from typing import Dict, Optional

QUALITY_NONE, QUALITY_SINGLE, QUALITY_DGPS, QUALITY_RTK_FIX, QUALITY_RTK_FLOAT = 0, 1, 2, 4, 5

STATUS_NO_FIX, STATUS_FIX, STATUS_SBAS_FIX, STATUS_GBAS_FIX = -1, 0, 1, 2   # sensor_msgs/NavSatStatus
FIXED_MODES = ('rtk_fixed', 'clas_fixed')


def quality_of(fix_mode: Optional[str], status: int) -> int:
    """診断の fix_mode（分からなければ None）と /gnss/best の status から、GGA の Fix quality の番号を決める。

    RTK（GBAS_FIX）のうち、fix_mode が Fix と言っているときだけ RTK Fix にする。
    fix_mode が分からない（診断が来ていない）ときは控えめに Float とする。
    """
    if status < STATUS_FIX or fix_mode == 'no_fix':
        return QUALITY_NONE
    if status == STATUS_GBAS_FIX:
        return QUALITY_RTK_FIX if fix_mode in FIXED_MODES else QUALITY_RTK_FLOAT
    if status == STATUS_SBAS_FIX:
        return QUALITY_DGPS
    return QUALITY_SINGLE


def find_receiver_status(array) -> Optional[Dict[str, str]]:
    """DiagnosticArray から gnss_fix の受信機の診断（値に fix_mode があるもの）を探し、
    {'fix_mode': ..., 'level': <重大度の数>, 'name': ..., ほかの値...} を返す。なければ None。"""
    for st in array.status:
        values = {kv.key: kv.value for kv in st.values}
        if 'fix_mode' in values:
            level = st.level
            if isinstance(level, (bytes, bytearray)):
                level = level[0] if level else 0
            values['level'] = int(level)
            values['name'] = st.name
            return values
    return None
