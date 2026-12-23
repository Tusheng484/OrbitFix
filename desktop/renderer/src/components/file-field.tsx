import React from 'react';
import { Box, Button, TextField, Typography } from '@mui/material';
import FolderOpenIcon from '@mui/icons-material/FolderOpen';
import type { FilePickerKind } from '../../../shared/contracts';

interface FileFieldProps {
  label: string;
  value: string;
  onChange: (value: string) => void;
  pickerKind: FilePickerKind | 'directory';
  disabled?: boolean;
  error?: string;
  placeholder?: string;
  helperText?: string;
}

export const FileField: React.FC<FileFieldProps> = ({
  label,
  value,
  onChange,
  pickerKind,
  disabled = false,
  error,
  placeholder,
  helperText,
}) => {
  const handleBrowse = async () => {
    if (disabled || typeof window === 'undefined' || !window.rtkDesktop) return;

    try {
      let selected: string | undefined;
      if (pickerKind === 'directory') {
        selected = await window.rtkDesktop.pickDirectory();
      } else {
        selected = await window.rtkDesktop.pickFile(pickerKind);
      }
      if (selected) {
        onChange(selected);
      }
    } catch (err) {
      console.error('File selection failed:', err);
    }
  };

  return (
    <Box sx={{ mb: 2 }}>
      <Box sx={{ display: 'flex', gap: 1, alignItems: 'flex-start' }}>
        <TextField
          fullWidth
          size="small"
          label={label}
          value={value}
          onChange={(e) => onChange(e.target.value)}
          disabled={disabled}
          error={Boolean(error)}
          helperText={error || helperText}
          placeholder={placeholder}
          slotProps={{
            inputLabel: { shrink: true },
          }}
        />
        <Button
          variant="outlined"
          color="primary"
          onClick={handleBrowse}
          disabled={disabled}
          startIcon={<FolderOpenIcon />}
          aria-label={`选择${label}`}
          sx={{ height: 40, whiteSpace: 'nowrap', px: 2 }}
        >
          浏览
        </Button>
      </Box>
    </Box>
  );
};
