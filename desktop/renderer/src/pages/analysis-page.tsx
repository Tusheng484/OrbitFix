import React, { useMemo, useState } from 'react';
import { Alert, Box, Card, CardContent, FormControl, InputLabel, MenuItem, Select, TextField, Typography } from '@mui/material';
import { ResultSummaryCard } from '../components/result-summary';
import { ResultSourceBar } from '../components/result-source-bar';
import { SolutionChart } from '../components/solution-chart';
import { SolutionTable } from '../components/solution-table';
import { useTaskStore } from '../state/task-store';
import { buildChartSeries } from '../state/chart-series';

export const AnalysisPage: React.FC = () => {
  const store = useTaskStore();
  const [source, setSource] = useState<'current' | 'file'>('current');
  const [filter, setFilter] = useState('all');
  const [start, setStart] = useState(''); const [end, setEnd] = useState('');
  const [error, setError] = useState('');
  const sourceRecords = source === 'file' && store.openedResult ? store.openedResult.records : store.solutions;
  const summary = source === 'file' && store.openedResult ? store.openedResult.summary : store.summary;
  const [group, setGroup] = useState('');
  const groups = useMemo(() => {
    const counts = new Map<string, number>();
    for (const record of sourceRecords) {
      if (record.status !== 'fixed') continue;
      const key = record.fixedSystems ?? '未提供';
      counts.set(key, (counts.get(key) ?? 0) + 1);
    }
    return [...counts].sort((a, b) => b[1] - a[1]);
  }, [sourceRecords]);
  const selected = groups.some(([name]) => name === group) ? group : '';
  const filtered = useMemo(() => sourceRecords.filter((record) => {
    const gpst = Number(record.timestamp);
    return (!selected || (record.status === 'fixed' && (record.fixedSystems ?? '未提供') === selected))
      && (filter === 'all' || record.status === filter) && record.timestamp.trim() !== '' && Number.isFinite(gpst)
      && (start === '' || gpst >= Number(start)) && (end === '' || gpst <= Number(end));
  }).sort((a, b) => Number(a.timestamp) - Number(b.timestamp)), [sourceRecords, filter, start, end, selected]);
  const sample = useMemo(() => buildChartSeries(filtered), [filtered]);
  const hasEnu = filtered.some((record) => record.enu?.every(Number.isFinite));
  const open = async () => {
    try {
      const file = await window.rtkDesktop?.pickFile('result');
      if (!file) return;
      const result = await window.rtkDesktop.readResultFile(file);
      store.loadExternalResults(file, result.records, result.summary);
      setGroup(''); setSource('file'); setError('');
    } catch (reason: any) { setError(`结果载入失败：${reason?.message ?? reason}`); }
  };
  return <Box sx={{ p: { xs: 2, md: 3 }, maxWidth: 1200, mx: 'auto' }}>
    <Typography component="h2" variant="h5" sx={{ mb: 1 }}>结果文件</Typography>
    <Typography variant="body2" color="text.secondary" sx={{ mb: 2 }}>按 GPST 秒比较时间；统计始终基于完整来源记录。</Typography>
    <ResultSourceBar source={source} openedResult={store.openedResult} onSource={value => { setGroup(''); setSource(value); }} onOpen={() => void open()} />
    {error && <Alert severity="error" sx={{ mb: 2 }}>{error}</Alert>}
    {source === 'current' && store.runtimeState === 'failed' && store.solutions.length > 0 && <Alert severity="warning" sx={{ mb: 2 }}>当前任务失败；以下为部分结果，统计可能不完整。</Alert>}
    {source === 'file' && filtered.length > 0 && !hasEnu && <Alert severity="info" sx={{ mb: 2 }}>ENU 需要可信基站坐标；此文件未提供可验证的相对坐标，仅展示原始 ECEF。</Alert>}
    <Card sx={{ mb: 2 }}><CardContent sx={{ display: 'flex', gap: 2, flexWrap: 'wrap', alignItems: 'center' }}>
      <FormControl size="small" sx={{ minWidth: 160 }}><InputLabel id="status-filter-label">解状态筛选</InputLabel><Select labelId="status-filter-label" value={filter} label="解状态筛选" onChange={(event) => { setGroup(''); setFilter(event.target.value); }}>{[['all', '全部'], ['fixed', '固定解'], ['float', '浮点解'], ['dgnss', '差分解'], ['spp', '单点解'], ['invalid', '无效解']].map(([value, text]) => <MenuItem key={value} value={value}>{text}</MenuItem>)}</Select></FormControl>
      {groups.length > 0 && <FormControl size="small" sx={{ minWidth: 205 }}>
        <InputLabel id="group-label">实际固定星座</InputLabel>
        <Select labelId="group-label" label="实际固定星座" value={selected || 'all'}
          onChange={event => { setGroup(event.target.value === 'all' ? '' : event.target.value); setFilter('all'); }}>
          <MenuItem value="all">不限星座</MenuItem>
          {groups.map(([name, count]) => <MenuItem key={name} value={name}>{name} · {count} 历元</MenuItem>)}
        </Select>
      </FormControl>}
      <TextField size="small" label="起始 GPST (s)" type="number" value={start} onChange={(event) => setStart(event.target.value)} />
      <TextField size="small" label="结束 GPST (s)" type="number" value={end} onChange={(event) => setEnd(event.target.value)} />
      <Typography variant="body2" color="text.secondary">当前筛选 {filtered.length} / {sourceRecords.length} 条{sample.sampled ? ` · 图形已抽样至 ${sample.points.length} 条` : ''}</Typography>
    </CardContent></Card>
    <ResultSummaryCard summary={summary} />
    {filtered.length ? <Box sx={{ display: 'grid', gridTemplateColumns: { xs: 'minmax(0,1fr)', lg: 'repeat(2, minmax(0,1fr))' }, gap: 2 }}>
      <SolutionChart records={filtered} metric="status" />
      <SolutionChart records={filtered} metric="ecef" />
      {hasEnu && <SolutionChart records={filtered} metric="enu" />}
      <SolutionChart records={filtered} metric="ratio" />
      <SolutionChart records={filtered} metric="nis" />
      <SolutionChart records={filtered} metric="rms" />
    </Box> : <Typography color="text.secondary" sx={{ py: 3 }}>当前来源与筛选范围内暂无解算记录</Typography>}
    <SolutionTable records={filtered} />
  </Box>;
};
