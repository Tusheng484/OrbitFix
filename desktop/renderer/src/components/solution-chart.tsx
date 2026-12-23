import React, { useMemo } from 'react';
import { Box, Card, CardContent, Typography } from '@mui/material';
import { CartesianGrid, Legend, Line, LineChart, ResponsiveContainer, Tooltip, XAxis, YAxis } from 'recharts';
import type { SolutionRecord } from '../../../shared/contracts';
import { buildChartSeries, type ChartPoint } from '../state/chart-series';

interface Props { records: SolutionRecord[]; title?: string; metric: 'ratio' | 'height' | 'nis' | 'rms' | 'ecef' | 'enu' | 'status'; }
const titles: Record<Props['metric'], string> = {
  ratio: 'Ratio 检验时间序列', height: '高程 (Height) 变化曲线', nis: '新息归一化平方和 (NIS)',
  rms: '残差 RMS', ecef: 'ECEF 位置分量', enu: 'ENU 轨迹分量', status: '解状态序列',
};
const lines: Record<Props['metric'], Array<{ key: keyof ChartPoint; name: string; color: string; dash?: string }>> = {
  ratio: [{ key: 'ratio', name: 'Ratio', color: '#398479' }],
  height: [{ key: 'height', name: '高程 (m)', color: '#58749c' }],
  nis: [{ key: 'nis', name: 'NIS', color: '#b16b3d' }],
  rms: [{ key: 'phaseRmsM', name: '载波相位 RMS (m)', color: '#398479' }, { key: 'codeRmsM', name: '伪距 RMS (m)', color: '#b16b3d', dash: '6 3' }],
  ecef: [{ key: 'x', name: 'X (m)', color: '#58749c' }, { key: 'y', name: 'Y (m)', color: '#398479', dash: '6 3' }, { key: 'z', name: 'Z (m)', color: '#b16b3d', dash: '2 3' }],
  enu: [{ key: 'east', name: 'E (m)', color: '#58749c' }, { key: 'north', name: 'N (m)', color: '#398479', dash: '6 3' }, { key: 'up', name: 'U (m)', color: '#b16b3d', dash: '2 3' }],
  status: [{ key: 'statusCode', name: '0 无效 / 1 SPP / 2 DGNSS / 3 Float / 4 Fixed', color: '#96759c' }],
};

export const SolutionChart: React.FC<Props> = ({ records, title, metric }) => {
  const series = useMemo(() => buildChartSeries(records), [records]);
  if (!series.total) return <Card><CardContent><Typography component="h3" variant="subtitle1">{title ?? titles[metric]}</Typography><Typography color="text.secondary">暂无图表数据</Typography></CardContent></Card>;
  return <Card><CardContent>
    <Typography component="h3" variant="subtitle1" sx={{ fontWeight: 600 }}>{title ?? titles[metric]}</Typography>
    {series.sampled && <Typography variant="caption" color="text.secondary">图形已抽样：显示 {series.points.length} / {series.total} 条，统计仍使用全部记录</Typography>}
    <Box sx={{ width: '100%', height: 260, minWidth: 1 }}>
      <ResponsiveContainer width="100%" height="100%" minWidth={1} minHeight={1} initialDimension={{ width: 600, height: 260 }}>
        <LineChart data={series.points} margin={{ top: 8, right: 20, left: 8, bottom: 10 }}>
          <CartesianGrid strokeDasharray="3 3" opacity={0.35} />
          <XAxis dataKey="gpstS" type="number" domain={['dataMin', 'dataMax']} tick={{ fontSize: 11 }} label={{ value: 'GPST (s)', position: 'insideBottom', offset: -5 }} />
          <YAxis tick={{ fontSize: 11 }} domain={['auto', 'auto']} />
          <Tooltip labelFormatter={(value) => `GPST ${value} s`} />
          <Legend wrapperStyle={{ fontSize: 11 }} />
          {lines[metric].map((line) => <Line key={line.key} type={metric === 'status' ? 'stepAfter' : 'linear'} dataKey={line.key} name={line.name}
            stroke={line.color} strokeWidth={2} strokeDasharray={line.dash} dot={false} connectNulls={false} isAnimationActive={false} />)}
        </LineChart>
      </ResponsiveContainer>
    </Box>
  </CardContent></Card>;
};
