import { createTheme, type Theme } from '@mui/material/styles';

export const createAppTheme = (mode: 'light' | 'dark'): Theme => {
  const dark = mode === 'dark';
  const primary = dark ? '#faf9f5' : '#141413';
  const ink = dark ? '#faf9f5' : '#141413';
  const muted = dark ? '#c2c0b6' : '#5e5d59';
  const paper = dark ? '#262624' : '#f5f4ed';
  const border = dark ? '#474742' : '#dedcd1';
  return createTheme({
    palette: {
      mode,
      primary: { main: primary, contrastText: dark ? '#141413' : '#f5f4ed' },
      secondary: { main: dark ? '#c2c0b6' : '#474641', contrastText: dark ? '#141413' : '#f5f4ed' },
      success: { main: dark ? '#63D49A' : '#177245' },
      warning: { main: dark ? '#F1BA66' : '#9A5B00' },
      error: { main: dark ? '#FF8C94' : '#B4232C' },
      info: { main: dark ? '#faf9f5' : '#474641' },
      background: { default: dark ? '#141413' : '#faf9f5', paper },
      text: { primary: ink, secondary: muted },
      divider: border,
      action: { selected: dark ? '#3d3d3a' : '#e8e6dc' },
    },
    shape: { borderRadius: 12 },
    spacing: 8,
    typography: {
      fontFamily: '"Segoe UI", "Microsoft YaHei UI", "Microsoft YaHei", Arial, sans-serif',
      h5: { fontWeight: 700 }, h6: { fontSize: 19, fontWeight: 650 }, subtitle1: { fontWeight: 600 },
      body1: { fontSize: 15 }, body2: { fontSize: 14 },
    },
    components: {
      MuiCssBaseline: { styleOverrides: {
        body: { fontVariantNumeric: 'tabular-nums' },
        '::selection': { color: ink, background: dark ? '#63524a' : '#f2d3bd' },
        '@media (prefers-reduced-motion: reduce)': {
          '*, *::before, *::after': { animationDuration: '0.01ms !important', transitionDuration: '0.01ms !important', scrollBehavior: 'auto !important' },
        },
      } },
      MuiSwitch: { defaultProps: { size: 'small' }, styleOverrides: { root: { marginInline: 6 }, thumb: { boxShadow: 'none' } } },
      MuiButtonBase: { styleOverrides: { root: { '&.Mui-focusVisible': { outline: `2px solid ${primary}`, outlineOffset: 2 } } } },
      MuiButton: { styleOverrides: { root: { textTransform: 'none', borderRadius: 999, fontWeight: 600, minHeight: 36, paddingInline: 16, boxShadow: 'none',
        '&:hover': { boxShadow: 'none' } }, outlined: { borderColor: border, backgroundColor: paper } } },
      MuiCard: { styleOverrides: { root: { border: `1px solid ${border}`, boxShadow: 'none', backgroundImage: 'none' } } },
      MuiPaper: { styleOverrides: { rounded: { borderRadius: 12 } } },
      MuiCardHeader: { styleOverrides: { root: { padding: '18px 22px' }, subheader: { fontSize: 13 } } },
      MuiCardContent: { styleOverrides: { root: { padding: '22px' } } },
      MuiOutlinedInput: { styleOverrides: { root: { borderRadius: 9, backgroundColor: dark ? '#1d1d1b' : '#faf9f5',
        '& fieldset': { borderColor: dark ? '#62615a' : '#c2c0b6' } } } },
      MuiFormHelperText: { styleOverrides: { root: { marginInline: 2 } } },
      MuiTextField: { defaultProps: { variant: 'outlined', size: 'small' } },
    },
  });
};
