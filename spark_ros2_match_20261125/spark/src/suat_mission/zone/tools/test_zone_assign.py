#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""zone_mapping 的自检。没有 pytest 依赖，直接 python3 tools/test_zone_assign.py。

覆盖的都是"错一次就白跑一场"的地方：
  * 二维码文本的各种写法能不能归一成 B/C/D；
  * 解码失败时是否老实退回位置约定，而不是瞎猜；
  * 解码顺序和位置不一致时，必须听二维码的（比赛就是靠这个换区）；
  * 图案重复/数量不对时是否报错而不是硬配。
"""
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
sys.path.insert(0, os.path.abspath(os.path.dirname(__file__)))

from zone_mapping import map_patterns_to_zones, normalize_zone  # noqa: E402


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def test_normalize():
    for text, expect in (('B', 'B'), ('b', 'B'), ('B区', 'B'), ('C区', 'C'),
                         ('collection_d', 'D'), ('Zone-C', 'C'), ('D:左', 'D')):
        check(normalize_zone(text) == expect, 'normalize_zone(%r) != %r' % (text, expect))
    for text in ('', None, 'ABC', 'BD', 'hello'):
        check(normalize_zone(text) is None, 'normalize_zone(%r) 应该返回 None' % (text,))


def test_positional_fallback():
    result = map_patterns_to_zones(['clock', 'teddybear', 'banana'], [])
    check(result.zone_of == {'clock': 'B', 'teddybear': 'C', 'banana': 'D'}, result.zone_of)
    check(all(slot.zone_source == 'position' for slot in result.slots), '应当标记为位置约定')
    check(result.warnings, '回退时必须留下警告')


def test_qr_wins_over_position():
    # 左侧二维码写的是 C：必须按二维码走，不能按"左=B"
    result = map_patterns_to_zones(['clock', 'teddybear', 'banana'], ['C', 'B', 'D'])
    check(result.zone_of == {'clock': 'C', 'teddybear': 'B', 'banana': 'D'}, result.zone_of)
    check(all(slot.zone_source == 'qr' for slot in result.slots), '应当标记为二维码')


def test_partial_decode_falls_back():
    result = map_patterns_to_zones(['clock', 'teddybear', 'banana'], ['C', None, 'D'])
    check(result.zone_of == {'clock': 'B', 'teddybear': 'C', 'banana': 'D'}, result.zone_of)
    check(all(slot.zone_source == 'position' for slot in result.slots), '半解出来也不能用')


def test_repeated_zone_text_rejected():
    result = map_patterns_to_zones(['clock', 'teddybear', 'banana'], ['B', 'B', 'D'])
    check(result.zone_of == {'clock': 'B', 'teddybear': 'C', 'banana': 'D'}, '重复区号应退回位置约定')
    check(any('重复' in w or '不是' in w for w in result.warnings), result.warnings)


def test_unknown_slot_allowed():
    result = map_patterns_to_zones(['clock', 'unknown', 'banana'], None)
    check(result.zone_of['unknown'] == 'C', result.zone_of)
    check(any('没有认出图案' in w for w in result.warnings), result.warnings)


def test_bad_input_raises():
    for patterns in (['clock', 'clock', 'banana'], ['clock', 'banana'], ['clock', '', 'banana']):
        try:
            map_patterns_to_zones(patterns)
        except ValueError:
            continue
        raise AssertionError('应当拒绝 %r' % (patterns,))


def test_nav_points():
    result = map_patterns_to_zones(['banana', 'clock', 'teddybear'], ['D', 'C', 'B'])
    check(result.nav_order == ['Collection_D', 'Collection_C', 'Collection_B'], result.nav_order)


def test_arm_park_then_center():
    """左->认->中：避让位和中位不能是同一个点，且低位要先抬再横移。"""
    import zone_arm
    check(tuple(zone_arm.PARK_POSE) != tuple(zone_arm.CENTER_POSE),
          '避让位和中位不能重合，否则"挪开"和"回中"是同一件事')
    check(tuple(zone_arm.CENTER_POSE) == (200.0, 0.0, 150.0),
          '中位必须是开机位 (200,0,150)，后续抓取按这个姿态起步')
    low = zone_arm.plan((200.0, 0.0, 90.0), zone_arm.PARK_POSE)
    check(len(low) == 2, '低位去避让位应当先抬再横移: %r' % (low,))
    check(low[0][1] == (200.0, 0.0, zone_arm.SAFE_Z), '第一步应原地抬到安全高度: %r' % (low,))
    check(low[1][1] == tuple(zone_arm.PARK_POSE), '第二步才横移到避让位: %r' % (low,))
    high = zone_arm.plan((200.0, 0.0, 150.0), zone_arm.CENTER_POSE)
    check(len(high) == 1, '已在安全高度就一步到位: %r' % (high,))


def test_pose_parse():
    """命令行给的 x,y,z 要么解析成三个数，要么明确报错，不能带着半个坐标去动臂。"""
    from zone_assign import _parse_pose
    default = (200.0, 0.0, 150.0)
    check(_parse_pose('', default, '--center-pose') == default, '空值应取默认')
    check(_parse_pose('210,5,140', default, '--center-pose') == (210.0, 5.0, 140.0), '正常解析')
    for bad in ('210,5', 'a,b,c', '210,5,140,150'):
        check(_parse_pose(bad, default, '--center-pose') is None, '%r 应当被拒绝' % (bad,))


def main():
    tests = [value for name, value in sorted(globals().items()) if name.startswith('test_')]
    for test in tests:
        test()
        print('  ok  %s' % test.__name__)
    print('\n%d 项全部通过' % len(tests))
    return 0


if __name__ == '__main__':
    sys.exit(main())
