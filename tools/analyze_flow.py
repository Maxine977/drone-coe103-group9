# 光流实测数据分析脚本：从 CSV 算出三个数（比例误差 scale、噪声 noiseStd、漂移 biasWalk）
#
# 用法：
#   静止漂移（实验 A）：   python analyze_flow.py drift  A_静止_01.csv [A_静止_02.csv ...]
#   平移比例（实验 B/C）： python analyze_flow.py scale  500 B_前向_01.csv [...]   # 500 = 真实距离(cm)
#
# 记录程序表头：
#   seq,t_ms,dx,dy,sumx,sumy,fx,fy,vx,vy,squal,shutter,obs,gx,gy,h_cm,laser_ok,drop,overrun
# 单位：
#   dx,dy,sumx,sumy 是光流原始计数；h_cm 是激光高度(cm)。
#   fx,fy 是 光流计数 x 高度(cm)，每 8 ms 一个值（见记录程序 main.c 的 ForwardFlowVel），不是速度。
#   vx,vy 是与加速度计融合后的同一单位的量，慢速运动时应跟随 fx,fy，所以用同一个系数换算
#   （这一点还没有单独验证）。
# 三条路都算，便于对比：光流(fx,fy)、融合(vx,vy)、原始计数(sumx,sumy)。
import sys
import math
import io

# 强制标准输出使用 UTF-8，避免 Windows 终端默认 GBK 导致中文乱码
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace')

HEADER = 'seq,t_ms,dx,dy,sumx,sumy,fx,fy,vx,vy,squal,shutter,obs,gx,gy,h_cm,laser_ok,drop,overrun'
COLS = HEADER.split(',')
IDX = {n: i for i, n in enumerate(COLS)}

# 换算系数。PAA3905 手册 2.6 节图 3：分辨率(CPI，每英寸计数) = 11.914 / 高度(m)
# 驱动对寄存器 0x4E 写的是手册默认值 0x2A，没有改分辨率。所以
#   地面位移(cm) = 计数 x 2.54 x 高度(m) / 11.914 = 计数 x 高度(cm) x CM_PER_COUNT_CM
CM_PER_COUNT_CM = 2.54 / 11.914 / 100.0   # 约 0.002132
SAMPLE_DT = 0.008                         # fx,fy 每 8 ms 更新一次
FX_TO_CMS = CM_PER_COUNT_CM / SAMPLE_DT   # fx,fy,vx,vy 换成 cm/s 的系数，约 0.2665

def load(path):
    rows = []
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('seq'):
                continue
            p = line.split(',')
            if len(p) != len(COLS):
                continue
            try:
                rows.append([float(x) for x in p])
            except ValueError:
                continue
    if not rows:
        print('警告: %s 没有读到有效数据行' % path)
        return rows
    bad = [r for r in rows if r[IDX['drop']] != 0 or r[IDX['overrun']] != 0]
    if bad:
        print('警告: %s 有 %d 行 drop/overrun 非 0，这组数据按手册应作废' % (path, len(bad)))
    seqs = [int(r[IDX['seq']]) for r in rows]
    gaps = sum(1 for a, b in zip(seqs, seqs[1:]) if b != a + 1)
    if gaps:
        print('警告: %s 的 seq 有 %d 处断档，这组数据应作废' % (path, gaps))
    if seqs[0] != 1:
        print('警告: %s 第一行 seq 是 %d，不是 1，可能不是从“等待”开始的' % (path, seqs[0]))
    zero_h = sum(1 for r in rows if r[IDX['h_cm']] <= 0)
    if zero_h:
        print('警告: %s 有 %d 行激光高度为 0，fx/fy/vx/vy 在这些行无意义' % (path, zero_h))
    return rows


def col(rows, name):
    i = IDX[name]
    return [r[i] for r in rows]


def std(xs):
    n = len(xs)
    if n < 2:
        return 0.0
    m = sum(xs) / n
    return math.sqrt(sum((x - m) ** 2 for x in xs) / (n - 1))


def mean(xs):
    return sum(xs) / len(xs) if xs else 0.0


def integrate_cm(t_ms, v):
    # v 是 fx/fy/vx/vy 这类量，先乘系数变成 cm/s，再对时间梯形积分得到位置(cm)
    pos = [0.0]
    for k in range(1, len(v)):
        dt = (t_ms[k] - t_ms[k - 1]) / 1000.0
        if dt <= 0 or dt > 1.0:
            dt = 0.0   # 时间戳异常时跳过这一步
        pos.append(pos[-1] + 0.5 * (v[k] + v[k - 1]) * FX_TO_CMS * dt)
    return pos


def paths(rows):
    # 返回三条路的终点位移(cm): 光流(fx,fy)、融合(vx,vy)、原始计数(sumx,sumy)
    t = col(rows, 't_ms')
    h = mean([x for x in col(rows, 'h_cm') if x > 0])
    out = {}
    for name, (a, b) in (('光流', ('fx', 'fy')), ('融合', ('vx', 'vy'))):
        out[name] = (integrate_cm(t, col(rows, a))[-1], integrate_cm(t, col(rows, b))[-1])
    out['计数'] = (col(rows, 'sumx')[-1] * h * CM_PER_COUNT_CM,
                   col(rows, 'sumy')[-1] * h * CM_PER_COUNT_CM)
    return out


def analyze_drift(files):
    print('=== 实验 A 静止漂移分析 ===')
    print('换算: biasWalk ≈ 120 秒静止位置偏差标准差(m) / 759')
    print('')
    ends = {'光流': [], '融合': [], '计数': []}
    bvals = {'光流': [], '融合': [], '计数': []}   # 每组按实际时长折算出的 biasWalk
    for path in files:
        rows = load(path)
        if not rows:
            continue
        t = col(rows, 't_ms')
        dur = (t[-1] - t[0]) / 1000.0
        h = mean([x for x in col(rows, 'h_cm') if x > 0])
        print('%s: 时长 %.1f s, 行数 %d, 平均高度 %.1f cm' % (path, dur, len(rows), h))
        if dur < 100:
            print('  提示: 实验 A 要求记录 120 秒，这组只有 %.0f 秒，漂移结果仅供参考' % dur)
        p = paths(rows)
        # 随机游走的速度偏差，T 秒后单个方向位置的标准差 = b * sqrt(T^3 / 3)（T=120 时约 759）
        factor = math.sqrt(dur ** 3 / 3.0) if dur > 0 else 1.0
        for name in ('光流', '融合', '计数'):
            ex, ey = p[name]
            d = math.hypot(ex, ey) / 100.0
            axis = math.sqrt((ex * ex + ey * ey) / 2.0) / 100.0   # 单个方向的偏移(m)
            ends[name].append(axis)
            bvals[name].append(axis / factor)
            print('  %s: 终点偏移 %.3f m (x %.1f cm, y %.1f cm)，折算 biasWalk ≈ %.5f' % (
                name, d, ex, ey, axis / factor))
        # 噪声：fx,fy 已经过低通，真实噪声会比这里大一些
        nf = (std(col(rows, 'fx')) + std(col(rows, 'fy'))) / 2.0 * FX_TO_CMS / 100.0
        nv = (std(col(rows, 'vx')) + std(col(rows, 'vy'))) / 2.0 * FX_TO_CMS / 100.0
        print('  速度噪声标准差: 光流 %.4f m/s, 融合 %.4f m/s（光流已过低通，偏小）' % (nf, nv))

    n = len(ends['光流'])
    if n:
        print('')
        print('%d 组的均方根（单个方向，各组均值视为 0，已按每组实际时长折算）:' % n)
        for name in ('光流', '融合', '计数'):
            b = math.sqrt(sum(x * x for x in bvals[name]) / n)
            print('  %s: biasWalk ≈ %.5f' % (name, b))
        if n < 5:
            print('提示: 手册要求 5 组，现在只有 %d 组，σ 的估计很粗' % n)
        print('')
        print('提示: 若各组终点偏移方向一致（不是忽正忽负），说明是匀速跑偏而不是')
        print('随机游走，仿真的漂移模型需要改，请把这个发现告诉我。')


def analyze_scale(true_dist_cm, files):
    print('=== 实验 B/C 平移比例误差分析 ===')
    print('真实距离: %.1f cm' % true_dist_cm)
    print('')
    errs = {'光流': [], '融合': [], '计数': []}
    for path in files:
        rows = load(path)
        if not rows:
            continue
        p = paths(rows)
        parts = []
        for name in ('光流', '融合', '计数'):
            ex, ey = p[name]
            meas = math.hypot(ex, ey)
            e = meas / true_dist_cm - 1.0
            errs[name].append(e)
            parts.append('%s %.1f cm (%+.2f%%)' % (name, meas, e * 100))
        print('%s: %s' % (path, ', '.join(parts)))

    n = len(errs['光流'])
    if n:
        print('')
        print('%d 趟平均:' % n)
        for name in ('光流', '融合', '计数'):
            m = mean(errs[name])
            print('  %s: scale ≈ %+.4f (平均误差 %+.2f%%, 波动标准差 %.2f%%)' % (name, m, 100 * m, 100 * std(errs[name])))
        print('注意: 终点位移是两个方向的合成，推车要沿一条直线走，否则会偏大。')


def main():
    if len(sys.argv) < 3:
        print('用法: python analyze_flow.py drift file1.csv [file2.csv ...]')
        print('      python analyze_flow.py scale 真实距离cm file1.csv [file2.csv ...]')
        sys.exit(1)
    mode = sys.argv[1]
    if mode == 'drift':
        analyze_drift(sys.argv[2:])
    elif mode == 'scale':
        if len(sys.argv) < 4:
            print('scale 模式需要: 真实距离cm 和至少一个文件')
            sys.exit(1)
        analyze_scale(float(sys.argv[2]), sys.argv[3:])
    else:
        print('不认识的模式: %s（应为 drift 或 scale）' % mode)
        sys.exit(1)


if __name__ == '__main__':
    main()
