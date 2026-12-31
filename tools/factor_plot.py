"""Plot all matched repeats and condition medians for the layout-63 experiment."""

from math import ceil
from statistics import median

from experiments.gazebo.independent import FACTORS

LABELS = ('Neither', 'Delay only', 'Offset only', 'Both')
COLORS = ('#516a7e', '#2463a6', '#b45113', '#047164')
METRICS = (('min_body_gap_m', 'Min. body gap', 1000, 'mm'),
           ('max_tracking_m', 'Max. offset from path', 1000, 'mm'),
           ('R3_blocked_s', 'R3 clearance wait', 1, 's'),
           ('elapsed_s', 'Fleet completion', 1, 's'))


def render(rows):
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1280" height="644" '
           'role="img" viewBox="0 0 1280 644" font-family="Arial,sans-serif">',
           '<title>Do clearance delays and position offsets change the closest pass?</title>',
           '<desc>Four settings on layout 63. Each chart shows three individual simulator '
           'runs per setting and their median. Each column has its own labeled scale.</desc>']
    ink, muted, paper, grid = '#153344', '#4b677b', '#f1f5f6', '#cfdbdf'

    def box(x, y, w, h, c):
        svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{c}"/>')

    def text(x, y, label, size=17, c=ink, bold=False, side='start'):
        svg.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{c}" text-anchor="{side}" '
                   f'font-weight="{700 if bold else 400}">{label}</text>')

    box(0, 0, 1280, 644, paper)
    box(0, 0, 1280, 108, ink)
    text(32, 34, 'GAZEBO    /    LAYOUT 63    /    12 DRIVES', 16, '#9cedd9', True)
    text(30, 82, 'What changes at the closest pass?', 39, 'white', True)
    text(1248, 37, 'Minimum required body gap', 17, '#cfdbdf', False, 'end')
    text(1248, 81, '50 mm', 32, 'white', True, 'end')
    text(30, 157, 'Condition', 18, muted, True)
    for i, (name, color) in enumerate(zip(LABELS, COLORS)):
        y = 248 + i*84
        box(16, y-38, 1248, 76, 'white')
        box(16, y-38, 5, 76, color)
        text(34, y+6, name, 20, color, True)

    for j, (key, label, scale, unit) in enumerate(METRICS):
        x = 185 + 270*j
        w = 134
        text(x, 157, label + f' ({unit})', 18, ink, True)
        all_values = [r[key]*scale for r in rows]
        increment = 1 if scale == 1000 else .1
        # Expand a narrow local scale around the observed values, including
        # a tick of padding. Plot positions only. Bars would imply zero baselines.
        low = -ceil(-min(all_values)/increment)*increment - increment
        high = ceil(max(all_values)/increment)*increment + increment
        for fraction in (0, .5, 1):
            value = low + fraction*(high-low)
            tick = x+fraction*w
            text(tick, 194, f'{value:g}', 14, muted, False, 'middle')
            box(tick, 209, 1, 327, grid)
        text(x+238, 194, 'Median', 15, muted, True, 'end')
        for i, policy in enumerate(FACTORS):
            y = 248 + i*84
            values = [r[key]*scale for r in rows if r['policy'] == policy]
            for k, v in enumerate(values):
                px = x+(v-low)*w/(high-low)
                py = y+(k-1)*15
                svg.append(f'<circle cx="{px:.2f}" cy="{py}" r="5.5" fill="{COLORS[i]}"/>')
            value = f'{median(values):.3f}' if scale == 1000 else f'{median(values):.2f}'
            text(x+238, y+7, value, 21, ink, True, 'end')
    text(30, 575, 'Dots show Gazebo seeds 42, 314 and 2026 from top to bottom. Each column zooms into its measured range.', 18, ink)
    text(30, 611, 'Delay holds clearance notices for 80–320 ms. Offset shifts steering positions by 4 mm. All twelve runs use the same plan.', 17, muted)
    return '\n'.join(svg+['</svg>', ''])
