import React from 'react';
import { Box, Card, CardContent, Typography } from '@mui/material';
import type { SolutionRecord } from '../../../shared/contracts';

const labels: Record<SolutionRecord['status'], string> = { fixed: '固定解', float: '浮点解', dgnss: '差分解', spp: '单点解', invalid: '无效解' };
const Triplet: React.FC<{ title: string; names: [string, string, string]; value?: [number, number, number] }> = ({ title, names, value }) => <Card><CardContent><Typography variant="body2" color="text.secondary" gutterBottom>{title}</Typography>{value ? <Box sx={{ display: 'flex', flexWrap: 'wrap', gap: 2 }}>{value.map((item, index) => <Typography key={names[index]} variant="subtitle1" sx={{ fontFamily: 'Consolas, monospace' }}>{names[index]} {item.toFixed(3)} m</Typography>)}</Box> : <Typography color="text.secondary">暂无有效坐标</Typography>}</CardContent></Card>;

export const LiveSolutionPanel: React.FC<{ record: SolutionRecord | null }> = ({ record }) => <Box sx={{ display: 'grid', gridTemplateColumns: { xs: '1fr', lg: '0.7fr 1.5fr 1.5fr' }, gap: 2, mb: 3 }}>
  <Card><CardContent><Typography variant="body2" color="text.secondary">当前解状态</Typography><Typography variant="h5" sx={{ mt: 1 }}>{record ? labels[record.status] : '等待解算'}</Typography><Typography variant="caption" color="text.secondary">{record ? `GPST ${record.timestamp}` : '尚无历元'}</Typography>
    <Typography variant="body2">实际固定星座　{record?.fixedSystems || '—'}</Typography>
    <Typography variant="body2">Ratio：{record?.ratio?.toFixed(2) ?? '—'}</Typography>
    <Typography variant="body2">码 RMS：{record?.codeRmsM == null ? '—' : `${record.codeRmsM.toFixed(4)} m`}</Typography>
    <Typography variant="body2">相位 RMS：{record?.phaseRmsM == null ? '—' : `${record.phaseRmsM.toFixed(6)} m`}</Typography>
    <Typography variant="body2" sx={{ overflowWrap: 'anywhere' }}>固定原因：{record?.fixReason || '—'}</Typography>
    {record?.reasons?.length ? <Typography variant="body2" sx={{ overflowWrap: 'anywhere' }}>历元原因：{record.reasons.join('; ')}</Typography> : null}
  </CardContent></Card>
  <Triplet title="ECEF 位置坐标" names={['X', 'Y', 'Z']} value={record?.status === 'invalid' ? undefined : record?.ecef} />
  <Triplet title="基站相对 ENU" names={['E', 'N', 'U']} value={record?.status === 'invalid' ? undefined : record?.enu} />
</Box>;
