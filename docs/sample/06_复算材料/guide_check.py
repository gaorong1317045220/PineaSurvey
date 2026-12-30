"""公开节选复算。只读同目录的提示事件，不需要网络、硬件、密钥或第三方模块。"""
import json
import statistics
from collections import Counter
from pathlib import Path

def check(ok,detail):
    if not ok:
        raise ValueError(detail)

def main():
    raw = json.loads(Path(__file__).with_name('提示事件.json').read_text('utf-8'))
    guide = raw['guide']
    calls = raw['vision']
    keyed = {r['id']:r for r in calls}
    check(sorted(keyed)==list(range(1,len(calls)+1)), '巡检记录不连续或编号重复')
    check(all(r['frame_at']<=r['t']<=r['end']<=raw['span'] for r in calls), '巡检时刻越界')
    check(all(guide[i]['t']<=guide[i+1]['t'] for i in range(len(guide)-1)), '提示未按时间排序')
    heard = [e for e in guide if e['played']]
    direct = [e for e in heard if e.get('ref') is not None]
    check(all((e.get('ref') is not None) == (e['origin']=='面壁') for e in guide),'提示来源有误')
    check(len(direct)==len(set(e['ref'] for e in direct)), '重复引用')
    good = [r for r in calls if r['state']=='ok']
    live = [r for r in good if r['live']]
    fps = (raw['frames']-1)/raw['span']
    print('设备间｜汇总与事件节选')
    print(f"图像 {raw['frames']:,} 帧，惯性 {raw['imu']:,} 条，激光 {raw['laser']:,} 条")
    print(f"首末帧相差 {raw['span']:.3f} 秒，平均 {fps:.2f} 帧/秒，日志记录写入丢帧 {raw['dropped']}")
    print(f"自动巡检 {len(calls)} 次，回复 {len(good)} 次，回复耗时中位数 {statistics.median(r['elapsed'] for r in good):.2f} 秒")
    print(f"收到时仍适合现场参考 {len(live)} 次。该标记来自装置记录。")
    print(f"播放完成 {len(heard)} 条，面壁直接触发 {len(direct)} 条，本机触发 {len(heard)-len(direct)} 条")
    print('取景秒   返回秒   提示秒   巡检号   提示摘要')
    for e in direct:
        r = keyed[e['ref']]
        check(r['live'] and r['state']=='ok', '无有效回复')
        check(0 <= e['t']-r['end'] <= .5, '本段提示与返回时刻不匹配')
        print(f"{r['frame_at']:7.3f}  {r['end']:7.3f}  {e['t']:7.3f}   {r['id']:>2}     {e['title']}")
    print('提示类别',dict(Counter(e['code'] for e in direct)))
    q,b=raw['question'], raw['bench']
    print(f"独立的一次主动提问等了 {q['end']-q['t']:.3f} 秒，结果为 {q['error']}。")
    print(f"修复后，板端输入回放，静音 {b['silent']:.2f} 秒，合成问句 {b['speech']:.2f} 秒。")
    print('回放验证的是输入处理路径。录音、人工真值和原始画面不在此包内。')
    check((len(calls),len(good),len(live),len(heard),len(direct),round(fps,2))==(30,29,16,25,7,30.03), '与作品汇总不一致')
    check(b['real_mic'] is False,'回放条件与说明不一致')
if __name__=='__main__':
    main()

