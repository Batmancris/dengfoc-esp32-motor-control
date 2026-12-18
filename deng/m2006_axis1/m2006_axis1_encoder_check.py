"""Read-only hand-turn encoder count check. Never sends motor commands."""

import argparse
import json
from datetime import datetime
from pathlib import Path

from m2006_axis1_control import AXIS_STATE_IDLE, axis_errors, connect_device


def snapshot(axis):
    if axis.current_state != AXIS_STATE_IDLE:
        raise RuntimeError('axis is not IDLE; stop it before the read-only check')
    return {'shadow_count': int(axis.encoder.shadow_count),
            'pos_abs': int(axis.encoder.pos_abs),
            'spi_error_rate': float(axis.encoder.spi_error_rate)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--axis', choices=['0', '1'], required=True,
                        help='ODrive axis to inspect (required)')
    parser.add_argument('--shaft', choices=['output', 'rotor'], default='output',
                        help='Shaft turned by hand: output (default) or rotor')
    args = parser.parse_args()
    device = connect_device()
    axis_id = args.axis
    axis = getattr(device, 'axis{}'.format(axis_id))
    snapshot(axis)
    print('READ-ONLY CHECK: axis{}'.format(axis_id))
    cpr = int(axis.encoder.config.cpr)
    expected = cpr * (36 if args.shaft == 'output' else 1)
    print('只读检查：不会启动电机、清故障、修改或保存参数。')
    print('现有故障：{}'.format(axis_errors(axis) or '无'))
    print('本次手动转动：{}；一整圈期望计数变化绝对值={}。'.format(
        '减速箱输出轴' if args.shaft == 'output' else '电机转子轴', expected))
    input('在轴上标记起点，手移开并停稳后按 Enter 记录起点：')
    start = snapshot(axis)
    input('同一方向手动转满一整圈，回到标记位置，停稳后按 Enter：')
    end = snapshot(axis)
    delta = end['shadow_count'] - start['shadow_count']
    result = {'axis': int(axis_id), 'shaft': args.shaft, 'cpr': cpr,
              'encoder_mode': int(axis.encoder.config.mode),
              'cs_gpio': int(axis.encoder.config.abs_spi_cs_gpio_pin),
              'start': start, 'end': end, 'count_delta': delta,
              'expected_abs_delta': expected,
              'ratio': abs(delta) / expected,
              'errors_preserved': axis_errors(axis)}
    path = Path(__file__).with_name('m2006_axis{}_handturn_{}.json'.format(axis_id,
        datetime.now().strftime('%Y%m%d_%H%M%S_%f')))
    path.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding='utf-8')
    print(json.dumps(result, indent=2, ensure_ascii=False))
    print('检查记录：{}'.format(path))
    print('按已知手动一圈的动作核对 ratio 是否接近 1；此结果不单独证明换相偏置正确。')


if __name__ == '__main__':
    try:
        main()
    except (Exception, KeyboardInterrupt) as exc:
        print('只读检查已停止：{}'.format(exc))
        raise SystemExit(1)
