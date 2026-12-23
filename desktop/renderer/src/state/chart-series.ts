import type { SolutionRecord } from '../../../shared/contracts';

export interface ChartPoint {
  gpstS: number;
  status: SolutionRecord['status'];
  ratio: number | null;
  height: number | null;
  nis: number | null;
  phaseRmsM: number | null;
  codeRmsM: number | null;
  x: number | null; y: number | null; z: number | null;
  east: number | null; north: number | null; up: number | null;
  statusCode: number;
}

const value = (item: number | undefined): number | null => item == null || !Number.isFinite(item) ? null : item;
const statusCode: Record<SolutionRecord['status'], number> = { invalid: 0, spp: 1, dgnss: 2, float: 3, fixed: 4 };

export const buildChartSeries = (records: SolutionRecord[], startGpstS?: number, endGpstS?: number, maxPoints = 300): { points: ChartPoint[]; sampled: boolean; total: number } => {
  const sorted = records.map((record, order) => ({ record, order, gpstS: Number(record.timestamp) }))
    .filter(({ record, gpstS }) => record.timestamp.trim() !== '' && Number.isFinite(gpstS) && (startGpstS == null || gpstS >= startGpstS) && (endGpstS == null || gpstS <= endGpstS))
    .sort((a, b) => a.gpstS - b.gpstS || a.order - b.order);
  const total = sorted.length;
  const count = Math.max(2, Math.floor(maxPoints));
  const selectedIndices = new Set<number>();
  if (total > count) {
    selectedIndices.add(0); selectedIndices.add(total - 1);
    const hasValue = (record: SolutionRecord, key: string): boolean => {
      const metric = key.startsWith('ecef.') ? record.ecef?.[Number(key.slice(5))]
        : key.startsWith('enu.') ? record.enu?.[Number(key.slice(4))]
          : record[key as keyof SolutionRecord];
      return typeof metric === 'number' && Number.isFinite(metric);
    };
    const metrics = ['ratio', 'height', 'nis', 'phaseRmsM', 'codeRmsM', 'ecef.0', 'ecef.1', 'ecef.2', 'enu.0', 'enu.1', 'enu.2'];
    for (let index = 1; index < total; index += 1) {
      const previous = sorted[index - 1].record;
      const current = sorted[index].record;
      if (previous.status !== current.status || metrics.some((key) => hasValue(previous, key) !== hasValue(current, key))) {
        selectedIndices.add(index - 1); selectedIndices.add(index);
      }
    }
    // Keep all transition edges even when there are more of them than the nominal chart budget.
    const remaining = count - selectedIndices.size;
    if (remaining > 0) {
      const candidates = Array.from({ length: total }, (_, index) => index).filter((index) => !selectedIndices.has(index));
      for (let index = 0; index < Math.min(remaining, candidates.length); index += 1) {
        selectedIndices.add(candidates[Math.floor((index + 0.5) * candidates.length / remaining)]);
      }
    }
  }
  const selected = total > count ? [...selectedIndices].sort((a, b) => a - b).map((index) => sorted[index]) : sorted;
  return { total, sampled: total > count, points: selected.map(({ record, gpstS }) => ({
    gpstS, status: record.status, statusCode: statusCode[record.status],
    ratio: value(record.ratio), height: value(record.height), nis: value(record.nis),
    phaseRmsM: value(record.phaseRmsM), codeRmsM: value(record.codeRmsM),
    x: value(record.ecef?.[0]), y: value(record.ecef?.[1]), z: value(record.ecef?.[2]),
    east: value(record.enu?.[0]), north: value(record.enu?.[1]), up: value(record.enu?.[2]),
  })) };
};
