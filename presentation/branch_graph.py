"""git 기록 → 브랜치 분기도 SVG/HTML (모든 커밋을 노드로)."""
import collections, datetime, sys, html

S = sys.argv[1]
rows = [l.rstrip('\n').split('|', 4) for l in open(f'{S}/commits.txt', encoding='utf-8')]
main_fp = set(open(f'{S}/main_fp.txt').read().split())
member = collections.defaultdict(set)
for l in open(f'{S}/membership.txt'):
    h, b = l.split()
    member[h].add(b)

AUTH = {'Myungsub LEE': 'MS', 'Donghyun An': 'DH', 'm8n5329': 'SH', 'kuk0513-lab': 'SW'}
LANES = ['DH', 'SH', 'main', 'MS', 'SW']
LABEL = {'DH': ('안동현', 'LiDAR · 계획'), 'SH': ('문승현', '카메라 · 차선'),
         'main': ('main', '통합 브랜치'), 'MS': ('이명섭', '총괄 · 통합 · VESC'),
         'SW': ('OOO', '구동계 · PID')}
COLOR = {'DH': '#f47230', 'SH': '#00b894', 'main': '#3a3a3a', 'MS': '#257de0', 'SW': '#d99500'}

on_main = set()  # origin/main 에서 닿는 커밋
for h, bs in member.items():
    if 'main' in bs:
        on_main.add(h)

def lane(h, author):
    if h in main_fp:
        return 'main'
    if author in AUTH:
        return AUTH[author]
    bs = member[h]
    for p in ('DH', 'SH', 'SW', 'MS'):
        if any(b.startswith(p + '_') for b in bs):
            return p
    return 'MS'

W, H = 1600, 560
L, R, T, B = 190, 30, 40, 70
n = len(rows)
dx = (W - L - R) / (n - 1)
ly = {k: T + i * (H - T - B) / (len(LANES) - 1) for i, k in enumerate(LANES)}

pos, info = {}, {}
for i, (h, ps, a, d, s) in enumerate(rows):
    ln = lane(h, a)
    pos[h] = (L + i * dx, ly[ln])
    info[h] = (ln, ps.split() if ps else [], a, d, s)

out = []
# 레인 안내선
for k in LANES:
    y = ly[k]
    out.append(f'<line x1="{L-8}" x2="{W-R+8}" y1="{y}" y2="{y}" stroke="#ececec" stroke-width="1"/>')
    nm, role = LABEL[k]
    out.append(f'<text x="{L-24}" y="{y-3}" text-anchor="end" class="nm">{nm}</text>')
    out.append(f'<text x="{L-24}" y="{y+15}" text-anchor="end" class="role">{role}</text>')

# 날짜 눈금: 주 단위
seen = set()
for i, (h, ps, a, d, s) in enumerate(rows):
    day = d[:10]
    dt = datetime.date.fromisoformat(day)
    wk = dt.isocalendar()[1]
    if wk not in seen:
        seen.add(wk)
        x = L + i * dx
        out.append(f'<line x1="{x}" x2="{x}" y1="{T-18}" y2="{H-B+18}" stroke="#d6d6d6" stroke-dasharray="2 4"/>')
        out.append(f'<text x="{x+4}" y="{H-B+36}" class="tick">{dt.month}/{dt.day}</text>')

# 간선
edges = []
edges_same = []
for h, (ln, ps, a, d, s) in info.items():
    x2, y2 = pos[h]
    for p in ps:
        if p not in pos:
            continue
        x1, y1 = pos[p]
        merged = h in on_main
        col = COLOR[ln] if y1 == y2 else COLOR[info[p][0] if ln == 'main' else ln]
        op = '0.9' if merged else '0.35'
        if y1 == y2:
            dpath = f'M{x1:.1f},{y1:.1f} L{x2:.1f},{y2:.1f}'
        else:
            # 가로 구간은 부모 레인을 따라가고, 곡선은 자식 바로 앞에 둔다
            xa = max(x1, x2 - 36)
            mx = xa + (x2 - xa) * 0.5
            dpath = f'M{x1:.1f},{y1:.1f} L{xa:.1f},{y1:.1f} C{mx:.1f},{y1:.1f} {mx:.1f},{y2:.1f} {x2:.1f},{y2:.1f}'
        (edges_same if y1 == y2 else edges).append(f'<path d="{dpath}" fill="none" stroke="{col}" stroke-width="2" stroke-opacity="{op}"/>')
out = out[:] + edges + edges_same

# 노드
for h, (ln, ps, a, d, s) in info.items():
    x, y = pos[h]
    c = COLOR[ln]
    tip = html.escape(f'{d[:10]} {a}: {s}')
    if h in on_main:
        r = 5 if len(ps) > 1 else 3.6
        out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r}" fill="{c}" stroke="#fff" stroke-width="1.5"><title>{tip}</title></circle>')
    else:
        out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3.4" fill="#fff" stroke="{c}" stroke-width="1.5" stroke-opacity="0.6"><title>{tip}</title></circle>')

# 이정표: 병합 커밋 제목으로 찾는다
MILESTONES = [
    ('Merge control/pid-tuning', '첫 통합 · 제어 core', -1),
    ('Merge DH_dwa_memory: DWA', 'DWA + 코스 기억', -1),
    ('Merge DH_1208_DWA_fast', '고속 DWA', 1),
    ('Merge MS_1210_LANE_2 into main', '차선 모델 · 12/10 주행', -1),
    ('Merge SW_PID_1212', '파트별 최종본 병합', 1),
]
for key, text, side in MILESTONES:
    for h, (ln, ps, a, d, s_) in info.items():
        if s_.startswith(key):
            x, y = pos[h]
            yy = y - 12 if side < 0 else y + 24
            out.append(f'<text x="{x:.1f}" y="{yy}" text-anchor="middle" class="ms">{text}</text>')
            break

nm = sum(1 for h in info if h in on_main)
stats = collections.Counter(info[h][0] for h in info)
legend_y = H - 14
out.append(f'<circle cx="{L}" cy="{legend_y-4}" r="4" fill="#3a3a3a"/><text x="{L+10}" y="{legend_y}" class="tick">main 에 병합된 커밋 {nm}</text>')
out.append(f'<circle cx="{L+190}" cy="{legend_y-4}" r="3.4" fill="#fff" stroke="#3a3a3a" stroke-width="1.5" stroke-opacity="0.6"/><text x="{L+200}" y="{legend_y}" class="tick">시도 후 보류한 커밋 {len(info)-nm}</text>')
out.append(f'<text x="{W-R}" y="{legend_y}" text-anchor="end" class="tick">커밋 {len(info)}개 · 브랜치 {sum(1 for _ in open(f"{S}/branches.txt"))}개 · 11/19 – 12/16</text>')

font = f'{S}/font/package/dist/web/static/woff2'
svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}">
<style>
@font-face {{ font-family: P; src: url("file://{font}/Pretendard-Regular.woff2"); font-weight: 400; }}
@font-face {{ font-family: P; src: url("file://{font}/Pretendard-SemiBold.woff2"); font-weight: 600; }}
text {{ font-family: P, sans-serif; fill: #2b2b2b; }}
.nm {{ font-size: 17px; font-weight: 600; }}
.role {{ font-size: 13px; fill: #7a7a7a; }}
.tick {{ font-size: 13px; fill: #7a7a7a; }}
.ms {{ font-size: 13px; font-weight: 600; fill: #2b2b2b; paint-order: stroke; stroke: #fff; stroke-width: 4px; }}
</style>
<rect width="{W}" height="{H}" fill="#fff"/>
{chr(10).join(out)}
</svg>'''
open(f'{S}/branch_graph.svg', 'w', encoding='utf-8').write(svg)
print('lanes', dict(stats))
