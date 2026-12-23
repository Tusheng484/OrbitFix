"""从 IGS SINEX 提取指定认证窗口内的显式北斗轨道表；保留 SVN、时段和源哈希。"""
import argparse
import datetime as dt
import hashlib
import pathlib

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('sinex', type=pathlib.Path)
p.add_argument('output', type=pathlib.Path)
p.add_argument('--window-start', default='2010-01-01', help='Inclusive GPST calendar date (YYYY-MM-DD)')
p.add_argument('--window-end', required=True, help='Exclusive finite GPST calendar date (YYYY-MM-DD)')
args = p.parse_args()
try:
    low = dt.datetime.strptime(args.window_start, '%Y-%m-%d')
    high = dt.datetime.strptime(args.window_end, '%Y-%m-%d')
except ValueError as error:
    p.error(str(error))
if low < dt.datetime(1980, 1, 6) or high <= low:
    p.error('window must start at or after the GPS epoch and end after its start')
data = args.sinex.read_bytes()
types = {}
assignments = []
section = ''
for line in data.decode('ascii').splitlines():
    if line.startswith('+'):
        section = line[1:].strip()
    elif line.startswith('-'):
        section = ''
    elif line.startswith(' C'):
        fields = line.split()
        if section == 'SATELLITE/IDENTIFIER':
            types[fields[0]] = fields[3]
        elif section == 'SATELLITE/PRN':
            assignments.append(fields[:4])

epoch = dt.datetime(1980, 1, 6)
# 显式窗口避免静默生成过期表；保留边界收缩一日的既有保守策略。
windows = [(low, high)]
def date(value):
    year, day, seconds = map(int, value.split(':'))
    return None if year == 0 else dt.datetime(year, 1, 1)+dt.timedelta(days=day-1, seconds=seconds)

rows = ['# IGS satellite metadata: https://files.igs.org/pub/station/general/igs_satellite_metadata.snx',
        '# SHA256 '+hashlib.sha256(data).hexdigest(),
        '# GPST window ['+args.window_start+', '+args.window_end+'); assignment boundaries contracted by one day',
        '# Derived snapshot, limited certification windows; PRN begin_GPST end_GPST orbit source']
intervals = {}
count = 0
for svn, start, end, prn in assignments:
    block = types.get(svn, '')
    kind = block.split('-')[1][-1] if block.startswith('BDS-') else ''
    if kind not in ('M', 'G', 'I'):
        continue
    for low, high in windows:
        begin = max(low, (date(start)+dt.timedelta(days=1)) if date(start) else low)
        finish = min(high, (date(end)-dt.timedelta(days=1)) if date(end) else high)
        if begin < finish:
            number = int(prn[1:])
            if not 1 <= number <= 63:
                p.error('BDS PRN outside supported range: '+prn)
            for previous_begin, previous_end in intervals.get(number, []):
                if begin < previous_end and previous_begin < finish:
                    p.error('overlapping orbit assignments for '+prn)
            intervals.setdefault(number, []).append((begin, finish))
            rows.append(f'{int(prn[1:])} {int((begin-epoch).total_seconds())} {int((finish-epoch).total_seconds())} '
                        f'{dict(M="MEO",G="GEO",I="IGSO")[kind]} IGS:{svn}:{block}')
            count += 1
if not count:
    p.error('no BDS orbit assignments in the requested window')
with args.output.open('w', encoding='ascii', newline='\n') as output:
    output.write('\n'.join(rows)+'\n')
print(f'{count} orbit assignments')
