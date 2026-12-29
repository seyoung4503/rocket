"""Build the web page that shows the FreeCAD model (cad/page/).

    ../rocket/.venv/bin/python cad/make_page.py

Reads cad/model/mass_properties.json, cad/model/mesh/*.stl and
cad/model/views/*.png (all written by cad/build_vehicle.py).
"""

from __future__ import annotations

import base64
import json
import math
import shutil
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
MODEL = HERE / "model"
PAGE = HERE / "page"
PAGE.mkdir(exist_ok=True)
(PAGE / "img").mkdir(exist_ok=True)

R = json.loads((MODEL / "mass_properties.json").read_text())
R0 = json.loads((MODEL / "mass_properties_legaz0.json").read_text())
cad, sim, der, chk = R["cad"], R["sim"], R["derived"], R["checks"]
mass = {p["name"]: p["mass_kg"] for p in R["parts"]}

# ---- meshes -> one JSON file (one record per line)
GROUPS = [  # key, label, colour
    ("shell", "동체 튜브·노즈 (반투명)", "#c9cfd6"),
    ("structure", "안쪽 판", "#aeb6bf"),
    ("edf", "주 팬 (EDF 90 mm)", "#1a66b8"),
    ("gimbal", "짐벌", "#f29a1a"),
    ("servo", "서보", "#26262b"),
    ("power", "배터리·변속기", "#d93636"),
    ("avionics", "항공전자·배선", "#27995a"),
    ("legs", "다리", "#4d545c"),
    ("rcs", "옆 보조 팬", "#804db3"),
]
lines = []
for key, label, color in GROUPS:
    raw = (MODEL / "mesh" / f"{key}.stl").read_bytes()
    n = int(np.frombuffer(raw, dtype="<u4", count=1, offset=80)[0])
    rec = np.frombuffer(raw, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                        count=n, offset=84)
    pos = np.ascontiguousarray(rec["v"], dtype="<f4").reshape(-1)
    lines.append(json.dumps({"key": key, "color": color, "triangles": n,
                             "positions_f32_b64": base64.b64encode(pos.tobytes()).decode()}))
(PAGE / "meshes.json").write_text("[\n" + ",\n".join(lines) + "\n]\n")

for name in ("whole_iso", "gimbal_closeup", "upper_closeup", "from_below"):
    shutil.copyfile(MODEL / "views" / f"{name}.png", PAGE / "img" / f"{name}.png")

# ---- numbers
g = 9.80665
sin_lim = math.sin(math.radians(12.0))


def authority(m, arm, inertia):
    return m * g * sin_lim * arm / inertia


m_sim, m_cad = sim["mass_with_rcs"], cad["mass_with_rcs"]
arm_sim, arm_cad = sim["engine_offset"], cad["cg_above_pivot_with_rcs_m"]
ixx_sim, ixx_cad = sim["inertia_with_rcs"][0], cad["inertia_with_rcs"][0]
izz_sim, izz_cad = sim["inertia_with_rcs"][2], cad["inertia_with_rcs"][2]
acc_sim, acc_cad = authority(m_sim, arm_sim, ixx_sim), authority(m_cad, arm_cad, ixx_cad)
off_axis = math.hypot(*cad["cg_off_axis_mm"])
leg_overlap = R0["checks"]["static_overlaps"]
n_parts = len(R["parts"])
n_pairs = n_parts * (n_parts - 1) // 2

BOM = [  # group, part, pieces, size
    ("구조", "동체 튜브 (탄소)", ["Body_tube"], "바깥지름 100, 두께 1, 길이 720 mm"),
    ("구조", "노즈 (출력물)", ["Nose"], "높이 120 mm"),
    ("구조", "추력 판", ["Thrust_plate"], "두께 6 mm"),
    ("구조", "안쪽 판 3장", ["Avionics_plate", "Battery_plate", "Top_plate"], "두께 4 mm"),
    ("주 팬", "팬 하우징", ["EDF_shroud"], "바깥지름 100, 길이 90 mm"),
    ("주 팬", "팬 모터", ["EDF_motor"], "지름 40, 길이 63 mm"),
    ("주 팬", "팬 날개", ["EDF_rotor"], "지름 88 mm"),
    ("짐벌", "안쪽 링", ["Gimbal_inner_ring"], "바깥지름 112 mm"),
    ("짐벌", "바깥 링", ["Gimbal_outer_ring"], "바깥지름 144 mm"),
    ("짐벌", "지지대", ["Gimbal_yoke"], "폭 180, 높이 135 mm"),
    ("짐벌", "서보 2개", ["Servo_outer_axis", "Servo_inner_axis"], "40 × 20 × 38 mm"),
    ("전원", "배터리 6S 5000 mAh", ["Battery_6S_5000"], "48 × 50 × 155 mm"),
    ("전원", "변속기 120 A", ["ESC_120A"], "40 × 20 × 85 mm"),
    ("항공전자", "비행 컨트롤러 보드", ["Flight_controller"], "66 × 12 × 97 mm"),
    ("항공전자", "전원 변환기 + 수신기", ["BEC_receiver"], "45 × 10 × 25 mm"),
    ("항공전자", "GPS", ["GPS"], "25 × 25 × 8 mm"),
    ("항공전자", "배선", ["Wire_harness"], "한 묶음으로 그림"),
    ("다리", "다리 4개 (튜브 + 발 + 고정대)", [f"Leg_{k}" for k in range(1, 5)],
     "발끝이 축에서 250 mm"),
    ("옆 보조 팬", "보조 팬 4개 (붐·소형 변속기 포함)", [f"RCS_fan_{k}" for k in range(1, 5)],
     "지름 44 mm, 축에서 120 mm"),
    ("옆 보조 팬", "고정 링 + 배선", ["RCS_clamp_ring"], "바깥지름 112 mm"),
]
used = [n for _, _, names, _ in BOM for n in names]
assert sorted(used) == sorted(mass), "BOM does not cover every piece exactly once"
bom_rows = "\n".join(
    f'        <tr><td>{grp}</td><td>{part}</td><td>{size}</td>'
    f'<td class="n">{sum(mass[n] for n in names):.3f}</td></tr>'
    for grp, part, names, size in BOM
)
legend = "\n".join(
    f'      <li><span class="chip" style="background:{color}"></span>{label}</li>'
    for _, label, color in GROUPS
)

HTML = f"""<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>로켓 CAD 모델</title>
<meta name="claude:search" content="EDF 착륙 시험 기체를 FreeCAD로 그린 첫 CAD 모델을 보여 주는 페이지. 마우스로 돌려 보는 3D 보기, FreeCAD에서 저장한 그림 네 장, CAD로 계산한 질량·무게중심·관성과 시뮬레이터 가정값 비교 표, 간섭 확인 결과, 부품 목록이 순서대로 있다. 읽기 전용 기술 설명 페이지이며 그림과 표 위주다.">
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:wght@400;500&family=IBM+Plex+Sans+KR:wght@400;500;600&display=swap" rel="stylesheet">
<style>
:root {{
  /* layout: one reading column (max 880px); every picture and table sits on a
     white sheet; blue = the model, amber = the one result to act on */
  --paper: #eef1f4;
  --sheet: #ffffff;
  --ink: #15202b;
  --muted: #586675;
  --rule: #cfd7df;
  --accent: #1463b8;
  --first: #b4530a;
  --font-body: "IBM Plex Sans KR", "Apple SD Gothic Neo", "Malgun Gothic", system-ui, sans-serif;
  --font-mono: "IBM Plex Mono", ui-monospace, "SF Mono", Menlo, monospace;
  color-scheme: light;
}}
@media (prefers-color-scheme: dark) {{
  :root {{
    --paper: #0e141a;
    --sheet: #151d26;
    --ink: #e4ebf2;
    --muted: #93a2b2;
    --rule: #2b3744;
    --accent: #6ab0ff;
    --first: #f0a23c;
    color-scheme: dark;
  }}
}}
* {{ box-sizing: border-box; }}
html {{ -webkit-text-size-adjust: 100%; }}
body {{
  margin: 0;
  background: var(--paper);
  color: var(--ink);
  font-family: var(--font-body);
  font-size: 1rem;
  line-height: 1.7;
  word-break: keep-all;
  overflow-wrap: anywhere;
}}
.page {{
  max-width: 880px;
  margin: 0 auto;
  padding: 40px 20px 72px;
  display: flex;
  flex-direction: column;
  gap: 56px;
}}
h1, h2, h3 {{ text-wrap: balance; margin: 0; line-height: 1.3; font-weight: 600; }}
h1 {{ font-size: 2rem; letter-spacing: -0.01em; }}
h2 {{ font-size: 1.375rem; }}
p {{ margin: 0; }}
code {{
  font-family: var(--font-mono);
  font-size: 0.875em;
  background: color-mix(in srgb, var(--accent) 10%, var(--sheet));
  padding: 0.1em 0.35em;
  border-radius: 4px;
}}
.eyebrow {{ font-family: var(--font-mono); font-size: 0.8125rem; color: var(--muted); letter-spacing: 0.02em; }}
.lead {{ font-size: 1.125rem; max-width: 34em; }}
header {{ display: flex; flex-direction: column; gap: 14px; }}
section {{ display: flex; flex-direction: column; gap: 18px; }}
.prose {{ max-width: 40em; display: flex; flex-direction: column; gap: 10px; }}
.first-two {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(280px, 1fr)); gap: 16px; margin-top: 10px; }}
.job {{
  background: var(--sheet);
  border: 1px solid var(--rule);
  border-radius: 10px;
  padding: 18px 20px 20px;
  display: flex;
  flex-direction: column;
  gap: 8px;
}}
.job.start {{ border-color: var(--first); border-width: 2px; }}
.tag {{ font-family: var(--font-mono); font-size: 0.8125rem; color: var(--muted); }}
.job.start .tag {{ color: var(--first); font-weight: 500; }}
.job h2 {{ font-size: 1.1875rem; }}
.job p:last-child {{ color: var(--muted); font-size: 0.9375rem; }}
figure {{
  margin: 0;
  background: var(--sheet);
  border: 1px solid var(--rule);
  border-radius: 10px;
  padding: 16px 16px 14px;
  display: flex;
  flex-direction: column;
  gap: 10px;
}}
figcaption {{ font-size: 0.875rem; color: var(--muted); max-width: 44em; }}
.viewer {{
  position: relative;
  height: min(72vh, 640px);
  min-height: 420px;
  border-radius: 6px;
  background: color-mix(in srgb, var(--muted) 7%, var(--sheet));
  overflow: hidden;
}}
.viewer canvas {{ display: block; width: 100%; height: 100%; cursor: grab; }}
.viewer canvas:active {{ cursor: grabbing; }}
.viewer.off {{ display: none; }}
.viewer-bar {{ display: flex; flex-wrap: wrap; gap: 8px 10px; align-items: center; }}
.viewer-bar button {{
  font: inherit;
  font-size: 0.875rem;
  color: var(--ink);
  background: var(--sheet);
  border: 1px solid var(--rule);
  border-radius: 6px;
  padding: 4px 12px;
  cursor: pointer;
}}
.viewer-bar button:hover {{ border-color: var(--accent); }}
.viewer-bar button:focus-visible, .viewer-bar input:focus-visible {{ outline: 2px solid var(--accent); outline-offset: 2px; }}
.viewer-bar label {{ font-size: 0.875rem; display: inline-flex; align-items: center; gap: 6px; margin-left: 4px; }}
.legend {{ list-style: none; margin: 0; padding: 0; display: flex; flex-wrap: wrap; gap: 4px 16px; font-size: 0.8125rem; color: var(--muted); }}
.legend li {{ display: inline-flex; align-items: center; gap: 6px; }}
.chip {{ width: 12px; height: 12px; border-radius: 3px; display: inline-block; border: 1px solid color-mix(in srgb, var(--ink) 25%, transparent); }}
.chip.dot {{ border-radius: 50%; background: var(--first); }}
.shots {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(300px, 1fr)); gap: 16px; }}
.shots img {{ display: block; width: 100%; height: auto; border-radius: 6px; background: #fff; }}
.table-wrap {{ overflow-x: auto; background: var(--sheet); border: 1px solid var(--rule); border-radius: 10px; }}
table {{ border-collapse: collapse; width: 100%; font-size: 0.9375rem; }}
th, td {{ padding: 10px 14px; text-align: left; border-bottom: 1px solid var(--rule); vertical-align: top; }}
tr:last-child td {{ border-bottom: 0; }}
th {{ font-weight: 600; font-size: 0.8125rem; color: var(--muted); background: color-mix(in srgb, var(--muted) 7%, var(--sheet)); }}
td.n, th.n {{ text-align: right; font-family: var(--font-mono); font-variant-numeric: tabular-nums; white-space: nowrap; }}
td.low {{ color: var(--first); font-weight: 600; }}
tfoot td {{ font-weight: 600; border-top: 1px solid var(--rule); }}
.note {{ border-left: 3px solid var(--rule); padding: 2px 0 2px 14px; font-size: 0.9375rem; color: var(--muted); max-width: 42em; }}
.note.warn {{ border-left-color: var(--first); color: var(--ink); }}
ul.plain {{ margin: 0; padding-left: 1.2em; max-width: 42em; display: flex; flex-direction: column; gap: 6px; }}
footer {{ font-size: 0.8125rem; color: var(--muted); border-top: 1px solid var(--rule); padding-top: 16px; }}
@media (max-width: 620px) {{
  h1 {{ font-size: 1.625rem; }}
  .page {{ padding: 28px 16px 56px; gap: 44px; }}
}}
</style>
</head>
<body>
<main class="page">
<header>
  <p class="eyebrow">rocket · 2026-12-29 · FreeCAD 26.3</p>
  <h1>시뮬레이터의 기체를 실제 크기 부품으로 그렸습니다</h1>
  <p class="lead">부품 {n_parts}개를 FreeCAD에 올려 조립하고, 질량·무게중심·관성과 부품끼리 겹치는 곳을 계산했습니다.</p>
  <p class="note warn">부품 치수와 무게는 아직 실물이 아닙니다. 하드웨어 계획에 적힌 급(90 mm 팬, 6S 5000 mAh 배터리, 지름 10 cm 튜브)의 대표값을 넣었습니다.</p>
  <div class="first-two">
    <article class="job">
      <p class="tag">확인됨</p>
      <h2>겹치는 곳 없이 조립됩니다</h2>
      <p>부품 {n_pairs}쌍을 모두 비교했고, 팬을 ±12°로 기울인 9개 자세에서도 닿는 곳이 없습니다. 가장 좁은 틈은 {chk["gimbal_min_clearance_mm"]:.0f} mm입니다.</p>
    </article>
    <article class="job start">
      <p class="tag">시뮬레이터와 다른 점</p>
      <h2>가정한 것보다 무겁고, 자세를 바꾸기 어렵습니다</h2>
      <p>기울임 관성이 가정값의 {ixx_cad / ixx_sim:.1f}배라서, 팬을 끝까지 기울였을 때 기체가 도는 가속이 약 {acc_cad / acc_sim * 100:.0f}% 수준입니다.</p>
    </article>
  </div>
</header>

<section>
  <h2>3D로 돌려 보기</h2>
  <figure>
    <div class="viewer-bar">
      <button type="button" data-view="whole">전체</button>
      <button type="button" data-view="gimbal">짐벌</button>
      <button type="button" data-view="upper">윗부분</button>
      <button type="button" data-view="below">아래에서</button>
      <label><input type="checkbox" id="shell-toggle" checked> 겉 튜브 보이기</label>
    </div>
    <div class="viewer" id="viewer" role="img" aria-label="로켓 CAD 모델의 3D 보기. 끌어서 돌리고 휠로 확대한다."></div>
    <p class="note" id="viewer-note" hidden>3D 보기를 열 수 없습니다. 아래 그림을 보세요.</p>
    <ul class="legend">
{legend}
      <li><span class="chip dot"></span>무게중심</li>
    </ul>
    <figcaption>끌면 돌아가고, 휠이나 두 손가락으로 확대합니다. FreeCAD 모델에서 내보낸 형상 그대로입니다.</figcaption>
  </figure>
</section>

<section>
  <h2>FreeCAD에서 저장한 그림</h2>
  <div class="shots">
    <figure>
      <img src="img/whole_iso.png" width="1400" height="1800" alt="기체 전체. 아래부터 다리 네 개와 짐벌에 매달린 파란 팬, 반투명 튜브 안의 변속기, 가운데 보라색 옆 보조 팬 네 개, 초록색 컨트롤러 보드, 맨 위 빨간 배터리와 노즈.">
      <figcaption>전체. 높이 {der["overall_height_m"]:.2f} m. 배터리(빨강)가 맨 위, 팬(파랑)이 맨 아래에 있습니다.</figcaption>
    </figure>
    <figure>
      <img src="img/gimbal_closeup.png" width="1600" height="1400" alt="짐벌 확대. 주황색 지지대가 튜브 아래로 내려와 바깥 링을 잡고, 그 안의 안쪽 링이 파란 팬을 잡고 있다. 검은 서보 두 개가 지지대와 바깥 링에 붙어 있다.">
      <figcaption>짐벌. 바깥 링과 안쪽 링이 각각 한 축씩 기울어집니다. 튜브 바닥과 팬 사이 {der["intake_gap_mm"]:.0f} mm 틈으로 공기가 들어갑니다.</figcaption>
    </figure>
    <figure>
      <img src="img/upper_closeup.png" width="1600" height="1400" alt="윗부분 확대. 튜브 안에 빨간 배터리와 그 아래 초록색 컨트롤러 보드가 있고, 튜브 밖 가운데 높이에 보라색 옆 보조 팬이 달려 있다.">
      <figcaption>윗부분. 옆 보조 팬 링은 무게중심 높이(짐벌 축 위 {der["rcs_ring_z_mm"]} mm)에 달았습니다.</figcaption>
    </figure>
    <figure>
      <img src="img/from_below.png" width="1600" height="1400" alt="아래에서 올려다본 모습. 다리 네 개가 짐벌 지지대와 45도 어긋난 방향으로 벌어져 있다.">
      <figcaption>아래에서. 다리는 짐벌 지지대와 45° 어긋나게 달았습니다.</figcaption>
    </figure>
  </div>
</section>

<section>
  <h2>CAD로 계산한 값과 시뮬레이터 가정값</h2>
  <p class="prose">시뮬레이터는 지금까지 아래 "가정" 열의 숫자로 돌았습니다. 합격률 96.1%도 그 숫자 기준입니다.</p>
  <div class="table-wrap">
    <table>
      <thead>
        <tr><th>항목</th><th class="n">시뮬레이터 가정</th><th class="n">CAD 계산</th><th class="n">차이</th></tr>
      </thead>
      <tbody>
        <tr><td>전체 질량 (옆 보조 팬 포함)</td><td class="n">{m_sim:.2f} kg</td><td class="n">{m_cad:.2f} kg</td><td class="n">+{(m_cad / m_sim - 1) * 100:.0f}%</td></tr>
        <tr><td>무게중심 높이 (짐벌 축에서 위로)</td><td class="n">{arm_sim:.3f} m</td><td class="n">{arm_cad:.3f} m</td><td class="n">{(arm_cad / arm_sim - 1) * 100:.0f}%</td></tr>
        <tr><td>기울임 관성 (앞뒤·좌우로 넘어가는 방향)</td><td class="n">{ixx_sim:.3f} kg·m²</td><td class="n">{ixx_cad:.3f} kg·m²</td><td class="n low">{ixx_cad / ixx_sim:.1f}배</td></tr>
        <tr><td>회전 관성 (축 둘레로 도는 방향)</td><td class="n">{izz_sim:.4f} kg·m²</td><td class="n">{izz_cad:.4f} kg·m²</td><td class="n">{izz_cad / izz_sim:.1f}배</td></tr>
        <tr><td>최대 추력 ÷ 무게</td><td class="n">{sim["max_thrust"] / (m_sim * g):.2f}</td><td class="n">{der["thrust_to_weight"]:.2f}</td><td class="n">{(der["thrust_to_weight"] / (sim["max_thrust"] / (m_sim * g)) - 1) * 100:.0f}%</td></tr>
        <tr><td>팬을 12° 기울였을 때 기체가 도는 가속</td><td class="n">{acc_sim:.1f} rad/s²</td><td class="n">{acc_cad:.1f} rad/s²</td><td class="n low">{acc_cad / acc_sim * 100:.0f}%</td></tr>
      </tbody>
    </table>
  </div>
  <div class="prose">
    <p><strong>관성이 큰 이유.</strong> 무거운 부품 둘이 양 끝에 있습니다. 배터리({mass["Battery_6S_5000"]:.2f} kg)가 맨 위, 팬({mass["EDF_shroud"] + mass["EDF_motor"] + mass["EDF_rotor"]:.2f} kg)이 맨 아래입니다.</p>
    <p><strong>배터리를 맨 위에 둔 이유.</strong> 시뮬레이터가 가정한 무게중심 높이 {arm_sim:.2f} m에 최대한 맞추려던 것입니다. 그래도 {arm_cad:.2f} m까지만 올라갑니다.</p>
    <p>마지막 줄은 위 숫자로 계산한 값입니다(뜬 상태의 추력 × sin 12° × 무게중심 높이 ÷ 기울임 관성).</p>
  </div>
</section>

<section>
  <h2>모델로 확인한 것</h2>
  <div class="table-wrap">
    <table>
      <thead><tr><th>확인</th><th>결과</th></tr></thead>
      <tbody>
        <tr><td>가만히 있을 때 부품끼리 겹침</td><td>{len(chk["static_overlaps"])}건 (부품 {n_parts}개, {n_pairs}쌍)</td></tr>
        <tr><td>다리 방향</td><td>짐벌 지지대와 같은 방향이면 다리 {len(leg_overlap)}개가 지지대와 겹칩니다(각 {leg_overlap[0][2]:.0f} mm³). 45° 돌려서 없앴습니다.</td></tr>
        <tr><td>팬을 ±12°로 기울인 9개 자세</td><td>닿는 곳 {len(chk["gimbal_overlaps"])}건, 가장 좁은 틈 {chk["gimbal_min_clearance_mm"]:.0f} mm</td></tr>
        <tr><td>팬과 바닥 사이</td><td>팬 출구에서 바닥까지 {der["fan_exit_above_ground_mm"]:.0f} mm, 최대로 기울이면 가장 낮은 곳이 {chk["gimbal_lowest_point_above_ground_mm"]:.0f} mm</td></tr>
        <tr><td>공기 들어가는 틈</td><td>{der["intake_gap_mm"]:.0f} mm. 옆으로 들어오는 면적이 팬 면적의 {der["intake_side_area_over_fan_area"]:.1f}배</td></tr>
        <tr><td>무게중심이 축에서 벗어난 정도</td><td>{off_axis:.1f} mm. 추력선 어긋남 {der["thrust_line_offset_deg"]:.2f}°에 해당 (hard 시나리오 가정은 2.5°)</td></tr>
        <tr><td>가만히 서 있을 때 넘어가기 시작하는 기울기</td><td>{der["static_tip_angle_deg"]:.0f}° (무게중심이 바닥에서 {der["cg_height_above_ground_m"]:.2f} m)</td></tr>
      </tbody>
    </table>
  </div>
</section>

<section>
  <h2>부품 목록</h2>
  <div class="table-wrap">
    <table>
      <thead><tr><th>묶음</th><th>부품</th><th>넣은 치수</th><th class="n">무게 (kg)</th></tr></thead>
      <tbody>
{bom_rows}
      </tbody>
      <tfoot><tr><td colspan="3">합계</td><td class="n">{m_cad:.3f}</td></tr></tfoot>
    </table>
  </div>
  <p class="note">모든 줄이 대표값입니다. 실제 부품이 정해지면 그 치수와 저울 무게로 바꿔 다시 계산합니다.</p>
</section>

<section>
  <h2>파일</h2>
  <ul class="plain">
    <li>FreeCAD 문서: <code>~/workspace/rocket-mujoco/cad/model/edf_testbed.FCStd</code></li>
    <li>다른 CAD에서 여는 파일: <code>cad/model/edf_testbed.step</code></li>
    <li>모델을 만드는 스크립트(치수·무게 표가 맨 위에 있음): <code>cad/build_vehicle.py</code></li>
    <li>계산 결과: <code>cad/model/mass_properties.json</code></li>
  </ul>
</section>

<footer>FreeCAD 26.3에서 만든 모델입니다. 형상은 단순화했습니다(팬 날개는 원판, 배선은 한 묶음, 나사와 링크는 생략).</footer>
</main>

<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
<script>
(function () {{
  var box = document.getElementById('viewer');
  var note = document.getElementById('viewer-note');
  function fail() {{ box.classList.add('off'); note.hidden = false; }}
  if (!window.THREE || !THREE.OrbitControls) {{ fail(); return; }}
  var renderer;
  try {{ renderer = new THREE.WebGLRenderer({{ antialias: true, alpha: true }}); }} catch (e) {{ fail(); return; }}
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  box.appendChild(renderer.domElement);

  var GROUND = {-R["derived"]["cg_height_above_ground_m"] * 1000 + cad["cg_above_pivot_with_rcs_m"] * 1000:.1f};
  var CG = [{cad["cg_off_axis_mm"][0]}, {cad["cg_off_axis_mm"][1]}, {cad["cg_above_pivot_with_rcs_m"] * 1000:.1f}];
  var VIEWS = {{
    whole: {{ pos: [1380, -1930, 1180], target: [0, 0, 370] }},
    gimbal: {{ pos: [330, -470, 150], target: [0, 0, 45] }},
    upper: {{ pos: [520, -700, 900], target: [0, 0, 640] }},
    below: {{ pos: [420, -560, -520], target: [0, 0, 60] }}
  }};

  var scene = new THREE.Scene();
  var camera = new THREE.PerspectiveCamera(32, 1, 20, 20000);
  camera.up.set(0, 0, 1);
  var controls = new THREE.OrbitControls(camera, renderer.domElement);
  controls.enableDamping = false;
  controls.minDistance = 150;
  controls.maxDistance = 6000;

  var sky = new THREE.HemisphereLight(0xffffff, 0x8a96a3, 0.9);
  sky.position.set(0, 0, 1);
  scene.add(sky);
  var sun = new THREE.DirectionalLight(0xffffff, 0.55);
  sun.position.set(-700, -1000, 1400);
  scene.add(sun);
  var fill = new THREE.DirectionalLight(0xffffff, 0.25);
  fill.position.set(900, 600, -500);
  scene.add(fill);

  var pad = new THREE.Mesh(
    new THREE.CircleGeometry(500, 72),
    new THREE.MeshBasicMaterial({{ color: 0x1463b8, transparent: true, opacity: 0.12, depthWrite: false }})
  );
  pad.position.z = GROUND;
  scene.add(pad);
  var ring = new THREE.LineLoop(
    new THREE.BufferGeometry().setFromPoints(
      Array.from({{ length: 96 }}, function (_, i) {{
        var a = i / 96 * Math.PI * 2;
        return new THREE.Vector3(500 * Math.cos(a), 500 * Math.sin(a), GROUND);
      }})
    ),
    new THREE.LineBasicMaterial({{ color: 0x1463b8, transparent: true, opacity: 0.5 }})
  );
  scene.add(ring);

  var cg = new THREE.Mesh(
    new THREE.SphereGeometry(11, 24, 16),
    new THREE.MeshBasicMaterial({{ color: 0xd9730d, depthTest: false }})
  );
  cg.position.set(CG[0], CG[1], CG[2]);
  cg.renderOrder = 10;
  scene.add(cg);

  var shell = null;
  function render() {{ renderer.render(scene, camera); }}
  function resize() {{
    var w = box.clientWidth, h = box.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    render();
  }}
  function setView(name) {{
    var v = VIEWS[name];
    camera.position.set(v.pos[0], v.pos[1], v.pos[2]);
    controls.target.set(v.target[0], v.target[1], v.target[2]);
    controls.update();
    render();
  }}
  controls.addEventListener('change', render);
  if (window.ResizeObserver) new ResizeObserver(resize).observe(box); else window.addEventListener('resize', resize);
  document.querySelectorAll('[data-view]').forEach(function (b) {{
    b.addEventListener('click', function () {{ setView(b.getAttribute('data-view')); }});
  }});
  document.getElementById('shell-toggle').addEventListener('change', function (e) {{
    if (shell) {{ shell.visible = e.target.checked; render(); }}
  }});
  resize();
  setView('whole');

  fetch('meshes.json').then(function (r) {{
    if (!r.ok) throw new Error('meshes ' + r.status);
    return r.json();
  }}).then(function (groups) {{
    groups.forEach(function (g) {{
      var bin = atob(g.positions_f32_b64);
      var bytes = new Uint8Array(bin.length);
      for (var i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
      var geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(bytes.buffer), 3));
      geo.computeVertexNormals();
      var isShell = g.key === 'shell';
      var mat = new THREE.MeshStandardMaterial({{
        color: g.color, roughness: 0.65, metalness: 0.05, side: THREE.DoubleSide,
        transparent: isShell, opacity: isShell ? 0.22 : 1, depthWrite: !isShell
      }});
      var mesh = new THREE.Mesh(geo, mat);
      if (isShell) {{ mesh.renderOrder = 5; shell = mesh; mesh.visible = document.getElementById('shell-toggle').checked; }}
      scene.add(mesh);
    }});
    render();
  }}).catch(fail);
}})();
</script>
</body>
</html>
"""
(PAGE / "index.html").write_text(HTML)
print("wrote", PAGE / "index.html", f"{len(HTML) / 1024:.0f} KB;",
      "meshes.json", f"{(PAGE / 'meshes.json').stat().st_size / 1e6:.2f} MB")
print(f"authority sim {acc_sim:.2f} cad {acc_cad:.2f} ratio {acc_cad / acc_sim:.3f}; "
      f"Ixx ratio {ixx_cad / ixx_sim:.2f}; off-axis {off_axis:.2f} mm; pairs {n_pairs}")
