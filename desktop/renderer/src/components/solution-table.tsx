import React from 'react';
import { Box, Table, TableBody, TableCell, TableContainer, TableHead, TableRow, Typography } from '@mui/material';
import type { SolutionRecord } from '../../../shared/contracts';

const name: Record<SolutionRecord['status'], string> = { fixed: '固定解', float: '浮点解', dgnss: '差分解', spp: '单点解', invalid: '无效解' };
const format = (number?: number): string => number == null || !Number.isFinite(number) ? '未提供' : number.toFixed(3);
export const SolutionTable: React.FC<{ records: SolutionRecord[] }> = ({ records }) => <Box sx={{ mt: 3 }}>
  <Typography component="h2" variant="h6" sx={{ mb: 1 }}>解算记录</Typography>
  <TableContainer sx={{ maxHeight: 380 }}><Table stickyHeader size="small" aria-label="解算记录表">
    <TableHead><TableRow><TableCell>GPST (s)</TableCell><TableCell>解状态</TableCell><TableCell>固定星座</TableCell><TableCell>ECEF X (m)</TableCell><TableCell>ECEF Y (m)</TableCell><TableCell>ECEF Z (m)</TableCell><TableCell>Ratio</TableCell></TableRow></TableHead>
    <TableBody>{records.slice(0, 100).map((record, index) => <TableRow key={`${record.timestamp}-${index}`}><TableCell>{record.timestamp}</TableCell><TableCell>{name[record.status]}</TableCell><TableCell>{record.fixedSystems ?? '—'}</TableCell><TableCell>{format(record.ecef?.[0])}</TableCell><TableCell>{format(record.ecef?.[1])}</TableCell><TableCell>{format(record.ecef?.[2])}</TableCell><TableCell>{format(record.ratio)}</TableCell></TableRow>)}</TableBody>
  </Table></TableContainer>
  {records.length > 100 && <Typography variant="caption" color="text.secondary">表格显示前 100 条，图表和统计可查看完整结果。</Typography>}
</Box>;
