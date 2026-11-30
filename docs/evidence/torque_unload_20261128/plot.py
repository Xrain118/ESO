"""Regenerate the decomposition figure from the published metrics."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

out = Path(__file__).resolve().parent
result = json.loads((out / 'metrics.json').read_text())
edges = [result['historical']['edges'][-1]] + [
    r['diagnosis']['edges'][-1] for r in result['measured'].values()]
x = np.arange(len(edges))
fig, ax = plt.subplots(figsize=(10, 5))
legend = []
for offset, key, label, color in [(-.23, 'raw_ratio', 'Net response', '#345d8c'),
                                 (0, 'motor_ratio', 'Motor feedback', '#b87932'),
                                 (.23, 'external_residual_ratio', 'External residual', '#287e6b')]:
    bars = ax.bar(x + offset, [e[key] for e in edges], width=.22, color=color)
    bars[0].set_hatch('//')
    legend.append(Patch(facecolor=color, label=label))
line = ax.axhline(.1, color='#b33f40', ls=':', label='Legacy lower bound 0.1')
ax.axhline(1, color='gray', ls='--', lw=.8)
ax.axhline(0, color='black', lw=.7)
ax.set_xticks(x, ['Original\n(model estimate)', 'Audit 1', 'Audit 2', 'Audit 3', 'Audit 4'])
ax.set_ylabel('Projected acceleration step ratio')
ax.set_title('1302 / mode 3: motor feedback cancels the external torque-removal step')
ax.legend(handles=legend + [line], ncol=4, loc='upper center', bbox_to_anchor=(.5, -.17), fontsize=9)
ax.grid(axis='y', alpha=.15)
fig.tight_layout()
fig.savefig(out / 'torque_decomposition.png', dpi=150)
