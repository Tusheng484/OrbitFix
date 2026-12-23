import React from 'react';
import { Box, TextField } from '@mui/material';
import type { Vector3 } from '../../../shared/solver-config';

export const VectorField: React.FC<{ label: string; value: Vector3 | null; onChange(value: Vector3 | null): void; optional?: boolean; disabled?: boolean; names?: [string, string, string] }> = ({ label, value, onChange, optional = false, disabled, names = ['X', 'Y', 'Z'] }) => (
  <Box sx={{ gridColumn: '1 / -1' }}>
    <Box sx={{ display: 'grid', gridTemplateColumns: { xs: '1fr', sm: 'repeat(3, 1fr)' }, gap: 2 }}>
      {names.map((name, index) => <TextField key={name} size="small" type="number" label={`${label} ${name}`} value={value?.[index] ?? ''} disabled={disabled} onChange={(event) => {
        if (event.target.value === '' && optional) return onChange(null);
        const next: Vector3 = value ? [...value] as Vector3 : [0, 0, 0]; next[index] = Number(event.target.value); onChange(next);
      }} />)}
    </Box>
  </Box>
);
