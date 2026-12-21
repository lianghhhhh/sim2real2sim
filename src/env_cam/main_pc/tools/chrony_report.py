#!/usr/bin/env python3
"""【主電腦】pis.sh sync (chrony 模式) 用: 把每台的 `chronyc -c tracking` + `chronyc -c sources` 整理成一張表。

    python3 chrony_report.py --ref 192.168.76.2 資料夾
資料夾裡每台一個 <名字>.txt (pis.sh 收的; ssh 失敗時內容是錯誤訊息)。名字是 car 的那台用車的合格標準。
"""
import argparse
import glob
import os
import unicodedata

PI_OK_MS = 1.0      # 樹莓派: 有線, 跟主電腦差 < 1 ms 算合格
CAR_OK_MS = 5.0     # 車: Wi-Fi, < 5 ms 算合格 (車速 1 m/s 時 = 5 mm)
JUMP_MS = 20.0      # 最近一次「量到」的差超過這個 = 主電腦的時鐘剛跳過, chrony 還沒跟上
                    # (表上的「跟主電腦差」是 chrony 還要調多少, 它把這種跳動當雜訊先不理時會顯示 ~0)


def width(s):
    return sum(2 if unicodedata.east_asian_width(c) in 'WF' else 1 for c in s)


def pad(s, n):
    return s + ' ' * max(0, n - width(s))


def parse(text, ref):
    """-> dict 或 None (沒有 chrony 輸出)"""
    trk = src = None
    for line in text.splitlines():
        f = line.strip().split(',')
        if len(f) == 14 and len(f[0]) == 8:                   # tracking
            trk = f
        elif len(f) == 10 and f[0] in '^=#':                  # sources
            if f[1] == '*' or (src is None and f[2] == ref) or (src is not None and src[1] != '*' and f[2] == ref):
                src = f
    if trk is None and src is None:
        return None
    d = {}
    if trk:
        d['ref'] = trk[1]
        d['off_ms'] = -float(trk[4]) * 1e3                    # CSV 的 System time: 負 = 本機比較快 -> 改成「本機 - 基準」
        d['rms_ms'] = float(trk[6]) * 1e3
        d['bound_ms'] = (float(trk[10]) / 2 + float(trk[11])) * 1e3
        d['leap'] = trk[13]
    if src:
        d['src'] = src[2]
        d['selected'] = src[1] == '*'
        d['state'] = src[1]
        d['reach'] = bin(int(src[5], 8)).count('1')           # 377 (八進位) = 最近 8 次都有回
        d['lastrx'] = src[6]
        d['poll_s'] = 2 ** int(src[4])
        d['sample_ms'] = float(src[8]) * 1e3                  # 最近一次實際量到的差 (未經 chrony 濾波)
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ref', required=True, help='時間基準 (主電腦) 的 IP')
    ap.add_argument('dir')
    a = ap.parse_args()
    names = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(a.dir, '*.txt')))
    names = [n for n in names if n != 'car'] + (['car'] if 'car' in names else [])

    cols = ['', '結果', '跟主電腦差', '合格標準', '最近 8 次有回', '上次收到', '多久對一次', '最壞情況']
    rows, problems = [], []
    for n in names:
        text = open(os.path.join(a.dir, n + '.txt'), encoding='utf-8', errors='replace').read()
        lim = CAR_OK_MS if n == 'car' else PI_OK_MS
        d = parse(text, a.ref)
        if d is None:
            first = (text.strip().splitlines() or ['沒有輸出'])[-1][:60]
            why = '連不到 (ssh)' if ('ssh' in text or 'Permission' in text or 'timed out' in text) else '沒有 chrony 或沒在跑'
            rows.append([n, '✘', '-', f'< {lim:g} ms', '-', '-', '-', '-'])
            problems.append(f'{n}: {why} —— {first}')
            continue
        bad = []
        if not d.get('src'):
            bad.append(f'chrony 的來源裡沒有 {a.ref} (設定沒指向主電腦)')
        elif not d.get('selected') and d['state'] == '?' and d.get('reach', 0) >= 6:
            # 有收到回答卻是 '?': 封包沒過 chrony 的檢查, 最常見是主電腦回報的誤差上限
            # (root distance) 超過 maxdistance (預設 3 秒)
            bad.append(f'收得到 {a.ref} 的回答但不採用: 主電腦自己回報的誤差太大 (超過 maxdistance)'
                       f' -> 車上重跑 car_time.sh (會加 maxdistance 16), 或主電腦停掉網路對時')
        elif not d.get('selected'):
            bad.append({'?': f'連不到 {a.ref} (主電腦的 NTP 伺服器 / 防火牆)',
                        'x': '主電腦的時間被 chrony 判定為不可信',
                        '~': '主電腦的時間太不穩, 先不用'}.get(d['state'], f'{a.ref} 沒被選用 (狀態 {d["state"]})'))
        elif d.get('ref') != a.ref:
            bad.append(f'實際對的是 {d.get("ref")}, 不是主電腦')
        if 'off_ms' in d and abs(d['off_ms']) > lim:
            bad.append(f'差 {d["off_ms"]:+.2f} ms, 超過 {lim:g} ms (剛開機 / 剛對上時會慢慢調過來, 等 1 分鐘再看)')
        if 'sample_ms' in d and abs(d['sample_ms']) > JUMP_MS:
            bad.append(f'最近一次量到跟主電腦差 {abs(d["sample_ms"]):.0f} ms, 還沒調過去: 主電腦的時鐘剛跳過'
                       f' (Windows 網路對時), 各台跟上的時間不一樣, 這段時間融合的時間會錯')
        if d.get('reach', 8) < 6:
            bad.append(f'最近 8 次只回了 {d["reach"]} 次 (網路掉封包)')
        mark = '✔' if not bad else '✘'
        problems += [f'{n}: {b}' for b in bad]
        rows.append([n, mark,
                     f'{d["off_ms"]:+.3f} ms' if 'off_ms' in d else '-',
                     f'< {lim:g} ms',
                     f'{d["reach"]}/8' if 'reach' in d else '-',
                     f'{d["lastrx"]} 秒前' if 'lastrx' in d else '-',
                     f'每 {d["poll_s"]} 秒' if 'poll_s' in d else '-',
                     f'±{d["bound_ms"]:.0f} ms' if 'bound_ms' in d else '-'])

    w = [max(width(r[i]) for r in rows + [cols]) + 2 for i in range(len(cols))]
    print(f'對時檢查: 每台的時鐘跟主電腦 ({a.ref}) 差多少')
    print(''.join(pad(c, w[i]) for i, c in enumerate(cols)).rstrip())
    for r in rows:
        print(''.join(pad(c, w[i]) for i, c in enumerate(r)).rstrip())
    print()
    # 主電腦 (Windows) 跟網路對時時回報的誤差上限是好幾秒, 而且會直接跳時鐘 (實測 ±1.8 s)。
    # 只用自己的時鐘時是 ±1-2 ms; 超過 1 s 就提醒
    worst = max([r[7] for r in rows if r[7] != '-'], key=lambda x: float(x[1:-3]), default=None)
    if worst and float(worst[1:-3]) > 1000:
        print(f'注意: 最壞情況到 {worst} = 主電腦還在跟網路對時。Windows 對時會直接跳時鐘 (實測 ±1.8 s),'
              ' 跳完約 30 秒內各台彼此差到 1 s 以上, 融合會錯。主電腦改成只用自己的時鐘:')
        print('      w32tm /config /syncfromflags:NO /update; Restart-Service w32time   (系統管理員 PowerShell)')
        print()
    if problems:
        print(f'✘ {len(problems)} 個問題:')
        for p in problems:
            print('   ' + p)
    else:
        print(f'✔ 全部 {len(rows)} 台都對上主電腦了。')
    print()
    print('欄位說明:')
    print('  跟主電腦差   這台的時鐘 - 主電腦的時鐘 (+ = 這台比較快)。chrony 的估計值, 融合要的就是這個小')
    print('  最近 8 次有回 最近 8 次問主電腦時間, 有幾次收到回答 (8/8 = 網路穩)')
    print('  上次收到     多久前收到主電腦最後一次回答')
    print('  多久對一次   chrony 問主電腦的間隔 (穩定後會自己拉長, 2-16 秒都正常)')
    print('  最壞情況     chrony 能「保證」的誤差上限 (很保守)。正常 ±1-15 ms; 好幾千 ms = 主電腦在跟網路對時 (見上面的注意)')


if __name__ == '__main__':
    main()
