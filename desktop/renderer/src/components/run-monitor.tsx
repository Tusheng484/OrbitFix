import React, { useEffect, useState } from 'react';
import { Alert, Box, Button, Card, CardContent, Chip, Typography } from '@mui/material';
import { useTaskStore } from '../state/task-store';
import { LiveSolutionPanel } from './live-solution-panel';
import { MetricCard } from './metric-card';
import { ResultSummaryCard } from './result-summary';
import { TaskControls } from './task-controls';

export const isRunStale = (nowMs: number, lastUpdateMs: number, sampleIntervalS: number): boolean =>
  Number.isFinite(lastUpdateMs) && nowMs - lastUpdateMs > Math.max(30_000, 3_000 * sampleIntervalS);

const stateName: Record<string, string> = {
  idle: '尚未启动', validating: '检查配置', starting: '启动中', running: '正在解算',
  stopping: '正在停止', completed: '已完成', failed: '失败',
};

export const RunMonitor: React.FC = () => {
  const store = useTaskStore();
  const [nowMs, setNowMs] = useState(Date.now());
  useEffect(() => {
    if (store.runtimeState !== 'running') return;
    const timer = window.setInterval(() => setNowMs(Date.now()), 1000);
    return () => window.clearInterval(timer);
  }, [store.runtimeState]);
  const records = store.visibleSolutions;
  const latest = records.at(-1) ?? null;
  const lastUpdate = store.lastSolutionReceivedAt ?? store.startedAt;
  const lastUpdateMs = lastUpdate ? Date.parse(lastUpdate) : NaN;
  const stale = store.runtimeState === 'running' && lastUpdate && isRunStale(nowMs, lastUpdateMs, store.draft.config.sample_interval_s);
  const buffered = Math.max(0, store.summary.totalEpochs - store.visibleSummary.totalEpochs);
  const partial = store.runtimeState === 'failed' && store.solutions.length > 0;
  const error = store.snapshot?.error || [...store.events].reverse().find((event) => event.type === 'error')?.message;
  const trend = records.slice(-30).map((record) => record.ratio);
  const finiteTrend = trend.filter((value): value is number => value != null && Number.isFinite(value));
  const trendMax = Math.max(1, ...finiteTrend);
  const segments: string[] = [];
  let segment = '';
  trend.forEach((value, index) => {
    if (value == null || !Number.isFinite(value)) { if (segment) segments.push(segment); segment = ''; return; }
    const point = `${10 + index * (280 / Math.max(1, trend.length - 1))},${90 - value / trendMax * 70}`;
    segment += `${segment ? ' ' : ''}${point}`;
  });
  if (segment) segments.push(segment);
  return <Box>
    <Box sx={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', gap: 2, flexWrap: 'wrap', mb: 2 }}>
      <Box><Typography component="h2" variant="h6">{store.runtimeState === 'completed' || store.runtimeState === 'failed' ? '结果回顾' : '运行监看'}</Typography>
        <Typography variant="body2" color="text.secondary">{stateName[store.runtimeState]} · {store.snapshot?.taskId ?? '当前任务'}</Typography></Box>
      {store.runtimeState !== 'completed' && store.runtimeState !== 'failed' && <TaskControls canStart={false} />}
    </Box>
    {store.runtimeState === 'running' && !store.solutions.length && <Alert severity="info" sx={{ mb: 2 }} role="status">{store.phase === 'loading_navigation' ? '正在加载星历，等待首个历元' : '等待首个历元'}</Alert>}
    {store.pauseRefresh && <Alert severity="info" sx={{ mb: 2 }}>画面刷新已暂停，后台仍在收集结果；正在缓冲 {buffered} 个新增历元。</Alert>}
    {stale && <Alert severity="warning" sx={{ mb: 2 }}>数据暂未更新；请查看运行日志确认解算进程状态。</Alert>}
    {partial && <Alert severity="warning" sx={{ mb: 2 }}>未完成的实时预览，正式结果可能未提交；统计可能不完整。</Alert>}
    {error && <Alert severity="error" sx={{ mb: 2 }}>{error}</Alert>}
    {store.snapshot?.transport && <Card sx={{ mb: 2 }}><CardContent><Typography component="h3" variant="subtitle1" sx={{ mb: 1 }}>TCP 连接状态</Typography>
      <Box sx={{ display: 'flex', flexWrap: 'wrap', gap: 1 }}>
        {(['base', 'rover'] as const).filter((station) => store.snapshot?.transport?.[station]).map((station) => {
          const status = store.snapshot!.transport![station]!;
          const states = { connecting: '连接中', connected: '已连接', retrying: '重连中', receiving: '接收中', stopped: '已停止' };
          return <Chip key={station} variant="outlined" color={status.state === 'receiving' ? 'success' : status.state === 'retrying' ? 'warning' : 'default'} label={`${station === 'base' ? '基站' : '流动站'}${status.host ? ` ${status.host}:${status.port ?? ''}` : ''}：${states[status.state]} · ${status.bytes_received.toLocaleString()} 字节 · 重连 ${status.reconnects} · 代数 ${status.generation}`} />;
        })}
      </Box>
    </CardContent></Card>}
    {store.runtimeState === 'completed' && store.snapshot?.termination === 'stop_requested' && <Alert severity="success" sx={{ mb: 2 }}>已主动停止，最终解算结果已保存并完成文件对账。</Alert>}
    {store.runtimeState === 'completed' && store.snapshot?.termination === 'duration_elapsed' && <Alert severity="info" sx={{ mb: 2 }}>已达到设定的实时运行时长，结果已保存。</Alert>}
    {(store.runtimeState === 'completed' || store.runtimeState === 'failed') && <Box sx={{ display: 'flex', gap: 1, flexWrap: 'wrap', alignItems: 'center', mb: 2 }}>
      <Button variant="outlined" onClick={store.copyTaskAsDraft}>复制为新任务</Button>
      <Button onClick={() => store.setCurrentTab('results')}>查看结果文件</Button>
      <Button onClick={() => store.setCurrentTab('logs')}>查看运行日志</Button>
      {store.snapshot?.outputPath && <Typography variant="caption" color="text.secondary" sx={{ overflowWrap: 'anywhere' }}>结果路径：{store.snapshot.outputPath}</Typography>}
    </Box>}
    <Box sx={{ display: 'grid', gridTemplateColumns: { xs: '1fr 1fr', md: 'repeat(4, minmax(0, 1fr))' }, gap: 2, mb: 2 }}>
      <MetricCard title="已处理历元" value={store.visibleSummary.totalEpochs} />
      <MetricCard title="固定率" value={store.visibleSummary.totalEpochs ? `${(100 * store.visibleSummary.fixedEpochs / store.visibleSummary.totalEpochs).toFixed(1)}%` : '—'} subtitle={store.visibleSummary.totalEpochs ? `${store.visibleSummary.fixedEpochs} / ${store.visibleSummary.totalEpochs} 历元` : '暂无历元'} />
      <MetricCard title="Ratio 检验" value={latest?.ratio == null ? '未提供' : latest.ratio.toFixed(2)} />
      <MetricCard title="最后接收时间" value={lastUpdate ? new Date(lastUpdate).toLocaleTimeString() : '未提供'} />
    </Box>
    <LiveSolutionPanel record={latest} />
    <Card sx={{ mb: 2 }}><CardContent><Typography component="h3" variant="subtitle1">近期 Ratio 趋势</Typography>
      {finiteTrend.length ? <Box component="svg" role="img" aria-label="最近 30 个历元的 Ratio 趋势，缺失值断开" viewBox="0 0 300 100" sx={{ display: 'block', width: '100%', height: 110 }}>
        {segments.map((points, index) => <polyline key={index} points={points} fill="none" stroke="currentColor" strokeWidth="2" />)}
      </Box> : <Typography variant="body2" color="text.secondary">暂无 Ratio 数据</Typography>}
    </CardContent></Card>
    <ResultSummaryCard summary={store.visibleSummary} />
    <Card><CardContent><Typography component="h3" variant="subtitle1" sx={{ mb: 1 }}>近期事件</Typography>
      {store.events.length ? store.events.slice(-5).map((event, index) => <Typography key={`${event.timestamp}-${index}`} variant="body2" sx={{ overflowWrap: 'anywhere', py: 0.5 }}><Box component="span" sx={{ fontFamily: 'monospace', mr: 1 }}>{event.timestamp}</Box>{event.message || stateName[event.state ?? ''] || event.type}</Typography>) : <Typography variant="body2" color="text.secondary">暂无事件</Typography>}
    </CardContent></Card>
  </Box>;
};
