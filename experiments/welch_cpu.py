"""
Welch's t-test on mean CPU usage (usr+sys) per execution:
proposed recorder ('grabador') vs. ros2 bag record baseline ('rosbag').

Input: resultados_experimentos.xlsx, sheet 'Ejecuciones'
  columns: Escenario, Condicion, Rep., ..., 'CPU usr+sys media (%)'
  (mean CPU of each run, computed from the dool CSV rows between the
   start and the end of the recording).

Usage:
  python3 welch_cpu.py [resultados_experimentos.xlsx]
"""
import sys

import pandas as pd
from scipy import stats

path = sys.argv[1] if len(sys.argv) > 1 else "resultados_experimentos.xlsx"
df = pd.read_excel(path, sheet_name="Ejecuciones")

cpu_col = [c for c in df.columns if str(c).startswith("CPU usr+sys media")][0]
df = df.dropna(subset=[cpu_col])

print(f"{'Scenario':<10}{'Recorder':>18}{'Baseline':>18}{'Diff (pp)':>11}{'t':>8}{'p':>8}")
for scenario, group in df.groupby("Escenario"):
    rec = group.loc[group["Condición"] == "grabador", cpu_col].astype(float)
    ref = group.loc[group["Condición"] == "rosbag", cpu_col].astype(float)

    # equal_var=False -> Welch's t-test (no equal-variance assumption)
    t, p = stats.ttest_ind(rec, ref, equal_var=False)

    print(f"{scenario:<10}"
          f"{rec.mean():>10.1f} ± {rec.std(ddof=1):<5.1f}"
          f"{ref.mean():>10.1f} ± {ref.std(ddof=1):<5.1f}"
          f"{rec.mean() - ref.mean():>+11.1f}{t:>8.2f}{p:>8.3f}")
