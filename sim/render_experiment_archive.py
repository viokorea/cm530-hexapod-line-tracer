"""Build the experiment archive next to the retained Lab-02 dashboard."""

from argparse import ArgumentParser
from csv import DictReader
from html import escape
import json
from os.path import relpath
from pathlib import Path
from shutil import copyfile
from statistics import mean, median


ENTRIES = [
    ("home", "보행", "HOME 높이 · 보폭 · 대기시간", "낮춘 HOME만 바꾼 −12틱 후보가 17/24 완주. 현재 HOME은 14/24. 기울기 감소는 관측되지 않았다.", "HOME_LAP_REPORT.md", "lab-02/research/home-lap-study"),
    ("timing", "보행", "반걸음 대기와 코너 피벗", "60ms 후보는 365ms/반걸음으로 빨랐고 직선 오피벗이 줄었다. 강제 이탈 복귀는 0/6이었다.", "GAIT_TIMING_SCREEN.md", "lab-02/research/home-lap-study/related"),
    ("evolution", "학습", "Non-FSM 정책 진화", "CMA-ES 후보 80개. 독립 평가에서 E9 10→9/48, E15 5→5/48. 모든 미완주는 시간초과.", "NAVIGATION_EVOLUTION.md", "lab-02/research/home-lap-study/related"),
    ("ppo", "학습", "고정 트윈 PPO", "Residual 시드 43은 45/96 완주, 시드 42는 35/96. v16도 35/96이었다. 두 시드 승격 조건을 만족한 방법은 없었다.", "FROZEN_PPO_REPORT.md", "lab-02/research/frozen-ppo-20261203"),
    ("field", "실물", "Lab-02 영상과 펌웨어 비교", "실물 로그의 166개 동작 명령과 영상 다리 각도를 비교했다. 마찰이나 서보 부하를 식별할 만큼 동기화된 자료는 없었다.", "FIELD_CANDIDATES.md", "lab-02/tomorrow-candidates"),
    ("twin", "모델", "ROBOTIS 디지털 트윈", "AX-12A·CM-530 외형을 반영해 재조립했다. 전체 무게 분포, 발 접촉과 부하별 액추에이터 응답은 가정이다.", "ROBOTIS_TWIN.md", "sim/results/robotis-twin"),
    ("physics", "모델", "S0–S3 접촉 · 위빙 · 시스템 식별", "1,227회 시뮬을 비교했다. 마찰과 서보 부하의 상호작용 때문에 전진 속도 하나로 원인을 확정하기 어렵다.", "PHYSICS_STUDY.md", "sim/results/physics-study"),
    ("offline", "학습", "Offline Robustness 최종 아카이브", "공통 평가 1,968회와 CMA-ES 탐색 204회. 완주, 타임아웃, 복귀 소진과 모터 확인 정지를 함께 보존했다.", "OFFLINE_ROBUST_STUDY.md", "sim/results/offline-robustness"),
    ("pilots", "학습", "E9–E17 후속 실험", "FSM-free, 비대칭 위상 보행, privileged critic과 GPU 물리 배치. 열린 루프 GPU 처리량은 학습 속도나 실물 성능과 별개다.", "P2_RESULTS.md", "sim/P2_RESULTS.md"),
    ("initial", "학습", "E0–E8 · v16 및 E2", "초기 감사에서 v16 근사 17/24, E2 19/24. E8 직접 관절 PPO는 초기 평가 0/12였다.", "STUDY.md", "sim/STUDY.md"),
]

LOCAL_ENTRIES = [
    ("real-course", "모델", "실측 트랙 복원과 B 시뮬레이션", "AprilTag 4개와 14프레임으로 2.21m 코스를 복원했다. 실측 폭에서 B는 IR 22mm로 10/12 완주했다.", "REAL_TRACK_RECONSTRUCTION.md", "lab-02/research/real-track-reconstruction"),
    ("replay", "모델", "실물 회전과 트랙 명령 재생", "11주기 회전 추정 328°에 가까운 모델은 324°였다. IR 후반 RMS 오차는 I/IV 46/47%p였다.", "RECORDED_TURN_REPLAY.md", "lab-02/research/recorded-turn-replay"),
    ("heading", "실물", "회전 각도와 좌우 판단 기준", "B의 회전 기록을 분석해 13주기 진단판을 만들었다. 좌우 무응답 기준 14는 검증에서 10과 같은 완주, 더 적은 직선 피벗을 냈다.", "HEADING_THRESHOLD_REPORT.md", "lab-02/research/heading-threshold-study"),
    ("spin", "실물", "B 제자리 회전과 자동 IR 기록", "회전·직진 로그를 분리한다. B 기준 실물 비교에서 반대 피벗 확인은 OFF로 시작한다.", "IR_SPIN_TEST.md", "lab-02/IR_SPIN_TEST.md"),
    ("spacing", "보행", "IR 중심 간격과 위빙", "B와 −116틱 자세에서 각도 요동과 완주를 비교했다. B는 26mm, −116틱의 직선 피벗 저감은 22mm가 후보였다.", "SENSOR_SPACING_REPORT.md", "lab-02/research/sensor-spacing-study"),
    ("extreme", "보행", "극저 HOME과 관절 여유", "−116틱은 직진 반걸음이 길어졌고 모델상 들기 여유는 약 8틱이었다. B가 전체 트랙 완주에서 앞섰다.", "EXTREME_HOME_REPORT.md", "lab-02/research/extreme-home-study"),
    ("long-stride", "보행", "더 낮은 HOME과 긴 보폭", "−28틱·36틱은 명목 직진 약 9% 개선, 복귀 8/16. B는 복귀 16/16이었다.", "LOWER_LONG_STRIDE_REPORT.md", "lab-02/research/lower-long-stride-study"),
    ("lap-combinations", "보행", "HOME·보폭·대기 조합", "64개 조합 1,440회. 최신 ADC 평가에서 B의 −12틱 HOME은 28/48, 기존 HOME은 21/48이었다.", "LAP_COMBINATION_REPORT.md", "lab-02/research/lap-combination-study"),
    ("firmware", "실물", "실물 랩 펌웨어 A/B/C", "B 자동판은 −12틱 HOME·32틱·70/70ms. 최신 실물 랩타임은 별도 기록이 필요하다.", "LAP_CANDIDATES.md", "lab-02"),
    ("irlap", "실물", "IR 보정과 통합 랩 시험", "장착 높이와 간격별 흰색·검정값을 분리해 보정하고 같은 출발선에서 시간을 잰다.", "RESIDUAL_LAP_TEST.md", "lab-02/tomorrow-candidates"),
]


BASELINE = (-12, 32, 22, "b", "b")
FIELD_FIRST = (-12, 32, 22, "soft", "b")


def candidate_id(setting):
    names = {BASELINE: "B", FIELD_FIRST: "B-SOFT", (-12, 36, 22, "b", "b"): "B-36",
             (0, 36, 26, "small-pivot", "fast"): "LONG-36",
             (-12, 36, 18, "soft", "settle15"): "LONG-SOFT",
             (-12, 30, 18, "small-pivot", "settle15"): "SHORT-30"}
    return names.get(setting, "_".join(map(str, setting)))


def lap_leaderboard(path, candidates):
    # Keep sessions separate so changes in surface and battery do not silently pool lap times.
    if not path.is_file():
        path.write_text("session,candidate,attempt,outcome,lap_s,notes\n", encoding="utf-8")
    groups = {}
    attempts = set()
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in DictReader(stream):
            session, candidate, attempt = (row[key].strip() for key in ("session", "candidate", "attempt"))
            identity = (session, candidate, attempt)
            outcome = row["outcome"].strip()
            lap = float(row["lap_s"]) if row["lap_s"].strip() else None
            if (not session or not attempt or candidate not in candidates or identity in attempts
                    or outcome not in ("finished", "lost", "stopped", "timeout")
                    or (outcome == "finished" and (lap is None or not 0 < lap < float("inf")))):
                raise ValueError(f"Invalid or duplicate field lap: {row}")
            attempts.add(identity)
            groups.setdefault((session, candidate), []).append(lap if outcome == "finished" else None)
    if not groups:
        return '<p>등록된 실물 랩타임이 없습니다.</p>'
    rows = []
    for (session, candidate), times in groups.items():
        finished = [value for value in times if value is not None]
        rows.append((session, candidate, len(finished), len(times), median(finished) if finished else float("inf")))
    rows.sort(key=lambda row: (row[0], -row[2] / row[3], row[4], row[1]))
    return ('''<div class="scroll"><table><thead><tr><th>세션</th><th>후보 ID</th><th>완주</th>
             <th>완주 중앙값</th></tr></thead><tbody>''' + "".join(
        f"<tr><td>{escape(session)}</td><td>{escape(candidate)}</td><td>{finished}/{total}</td>"
        f"<td>{f'{seconds:.2f}초' if finished else '—'}</td></tr>"
        for session, candidate, finished, total, seconds in rows) + "</tbody></table></div>")


def rank_models(narrow, wide, mode):
    results = {"both": (narrow, wide), "narrow": (narrow,), "wide": (wide,)}[mode]
    return (-min(s["finished"] / s["trials"] for s in results),
            sum(s["stops"] for s in results), mean(s["penalized_s"] for s in results))


def reconstructed_comparison(directory, assets, lap_path):
    validation = directory / "validation.json"
    optics = directory / "optics-sensitivity.json"
    if not all(path.is_file() for path in (validation, optics, directory / "straight-probe.json",
                                           directory / "development.json")):
        return ""
    rows = json.loads(validation.read_text(encoding="utf-8"))
    wide = {tuple(row["setting"]): row["summary"] for row in json.loads(optics.read_text(encoding="utf-8"))}
    narrow = {tuple(row["setting"]): row["summary"] for row in rows}
    rankings = {mode: {setting: rank for rank, setting in enumerate(sorted(
        narrow, key=lambda setting: (*rank_models(narrow[setting], wide[setting], mode), setting)), 1)}
        for mode in ("both", "narrow", "wide")}
    demos_path = directory / "demos.json"
    demos = ""
    replay_ids = set()
    if demos_path.is_file():
        replay_data = json.loads(demos_path.read_text(encoding="utf-8"))
        for replay in replay_data["runs"]:
            replay["id"] = candidate_id(tuple(replay["setting"]))
            replay_ids.add(replay["id"])
        copyfile(Path(__file__).with_name("candidate_demo.js"), assets / "candidate_demo.js")
        demos = (Path(__file__).with_name("candidate_demo.html").read_text(encoding="utf-8")
                 .replace("<!-- REPLAYS -->", json.dumps(replay_data, separators=(",", ":")).replace("<", "\\u003c")))
    steering = {"b": "18 / 56", "soft": "12 / 56", "small-pivot": "18 / 48"}
    timing = {"b": "70 / 70 / 25", "settle15": "70 / 70 / 15", "fast": "60 / 65 / 15"}
    records = []
    for setting in sorted(narrow, key=rankings["both"].get):
        home, stride, gap, steer, schedule = setting
        s, optical = narrow[setting], wide[setting]
        cells = (f"{home:+d}", stride, gap, steering[steer], timing[schedule],
                 f'{s["finished"]}/{s["trials"]} ({s["forward_finished"]}+{s["reverse_finished"]})',
                 f'{s["penalized_s"]:.1f}', f'{s["lateral_mm"]:.1f}', s["stops"],
                 f'{optical["finished"]}/{optical["trials"]}', f'{optical["penalized_s"]:.1f}')
        ranks = " ".join(f'data-{mode}="{ranking[setting]}"' for mode, ranking in rankings.items())
        identifier = candidate_id(setting)
        demo_cell = ""
        if demos:
            button = (f'<button type="button" data-replay="{escape(identifier)}" '
                      f'aria-label="{escape(identifier)} 데모 보기">데모 보기</button>')
            demo_cell = f'<td>{button if identifier in replay_ids else "—"}</td>'
        records.append(f'<tr {ranks}><td>{rankings["both"][setting]}</td><th scope="row">{escape(identifier)}</th>'
                       + "".join(f"<td>{value}</td>" for value in cells) + demo_cell + "</tr>")
    winners = []
    for mode, label in (("both", "두 IR 모델 종합 1위"), ("narrow", "17.2mm 1위"), ("wide", "35mm 1위")):
        setting = min(narrow, key=rankings[mode].get)
        s, o = narrow[setting], wide[setting]
        winners.append(f'<li>{label} <strong>{candidate_id(setting)}</strong> · '
                       f'{s["finished"]}/{s["trials"]} · {o["finished"]}/{o["trials"]} 완주</li>')
    field = lap_leaderboard(lap_path, {candidate_id(setting) for setting in narrow})
    links = []
    for filename, label in (("development.json", "243개 조합 원본"),
                            ("validation.json", "독립 검증 원본"),
                            ("optics-sensitivity.json", "35mm 민감도 원본"),
                            ("straight-probe.json", "직진 시험 원본")):
        name = f"five-factors-{filename}"
        copyfile(directory / filename, assets / name)
        links.append(f'<a href="records/{name}" download>{label}</a>')
    report = "RECONSTRUCTED_FIVE_FACTORS.md"
    copyfile(Path(__file__).with_name(report), assets / report)
    links.append(f'<a href="records/{report}">측정 조건과 실물 비교 순서</a>')
    probes = json.loads((directory / "straight-probe.json").read_text(encoding="utf-8"))
    straight = []
    for stride in (30, 32, 36):
        speeds = [mean(r["advance_mm_per_s"] for r in probes if r["stride"] == stride and r["timing"] == schedule)
                  for schedule in timing]
        straight.append(f'<tr><th scope="row">{stride}틱</th>' + "".join(f"<td>{speed:.1f}</td>" for speed in speeds) + "</tr>")
    return f"""
<section class="case" id="five-factors" aria-labelledby="five-factors-title">
  <h2 id="five-factors-title">후보 리더보드</h2>
  <p>243개 조합을 탐색하고 B 기준, 단일 변경, 탐색 상위 조합을 양방향·세 외란 조건에서 각각 12회 독립 비교했다.
    평균 시간은 미완주를 150초로 계산한다. 35mm는 IR 감지 폭 가정의 민감도 비교다.</p>
  <p><strong>실물 첫 비교 · B → B-SOFT</strong>. 일반 조향 한도만 ±18틱에서 ±12틱으로 변경한다.</p>
  <ul>{"".join(winners)}</ul>
  <p>종합 순위는 두 모델 중 낮은 완주율, 정지·넘어짐 수, 150초 벌점 평균 순으로 비교한다. 완주는 17.2mm · 35mm 순이다.</p>
  <label>순위 기준<select id="candidate-order"><option value="both">두 IR 모델 종합</option>
    <option value="narrow">17.2mm 테이프</option><option value="wide">35mm 감지 폭</option></select></label>
  <div class="scroll"><table><thead><tr>
    <th>순위</th><th>후보 ID</th><th>HOME Δ틱</th><th>보폭 틱</th><th>IR 중심 mm</th>
    <th>조향 한도 / 피벗 틱</th><th>전진 대기 ms<br>들기 / 내리기 / 스윕</th>
    <th>17.2mm 완주<br>(방향별)</th><th>17.2mm 평균 초</th><th>횡오차 mm</th><th>피드백 정지·넘어짐</th>
    <th>35mm 완주</th><th>35mm 평균 초</th>
    {'<th>주행 데모</th>' if demos else ''}
    </tr></thead><tbody id="candidate-rows">{"".join(records)}</tbody></table></div>
  <h3>실물 랩 기록</h3>
  {field}
  <p>로컬 <code>{escape(lap_path.as_posix())}</code>에 실물 시험을 추가하고 대시보드를 다시 생성하면 반영된다.</p>
  <h3>조향을 끈 직진 속도 (mm/s)</h3>
  <p>HOME −12틱에서 양쪽 보폭을 같게 주고 24반걸음씩 측정했다. 세 외란 조건 × 두 시드 평균.</p>
  <div class="scroll"><table><thead><tr><th>보폭</th><th>B 대기</th><th>스윕 15ms</th><th>60 / 65 / 15ms</th>
    </tr></thead><tbody>{"".join(straight)}</tbody></table></div>
  <p class="links">{"".join(links)}</p>
</section>
{demos}
<script>
{{
  const order = document.querySelector('#candidate-order');
  const table = document.querySelector('#candidate-rows');
  order.addEventListener('change', () => {{
    const rank = row => Number(row.dataset[order.value]);
    const rows = Array.from(table.rows).sort((left, right) => rank(left) - rank(right));
    for (const row of rows) row.cells[0].textContent = rank(row);
    table.append(...rows);
  }});
}}
</script>"""


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--local-dashboard", action="store_true")
    mode.add_argument("--leaderboard-only", action="store_true")
    args = parser.parse_args()
    sim = Path(__file__).resolve().parent
    work = sim.parent / "dist/lab02"
    output = args.output
    assets = output / "records"
    assets.mkdir(exist_ok=True, parents=True)
    leaderboard = sim / "results/five-factors"
    if args.leaderboard_only:
        comparison = reconstructed_comparison(leaderboard, assets, output / "field-laps.csv")
        if not comparison:
            parser.error("the archived leaderboard inputs are incomplete")
        template = (sim / "experiment_archive.html").read_text(encoding="utf-8")
        head = template.split("<body>", 1)[0].replace("CM-530 보행 실험 아카이브", "CM-530 후보 리더보드")
        (output / "index.html").write_text(head + "<body><main>" + comparison + "</main></body></html>",
                                           encoding="utf-8")
        return
    cards = []
    entries = LOCAL_ENTRIES + ENTRIES if args.local_dashboard else ENTRIES
    for key, category, title, description, report, location in entries:
        content = (sim / report).read_text(encoding="utf-8")
        if key == "home":
            start = content.index("## Windows에서")
            end = content.index("## 재현")
            content = content[:start] + content[end:]
        (assets / report).write_text(content, encoding="utf-8")
        extra = '<a href="field.html">Lab-02 인터랙티브 비교</a>' if key == "field" else ""
        cards.append(f"""<article id="{key}" data-group="{category}">
          <div class="tag">{category}</div><h2>{escape(title)}</h2><p>{escape(description)}</p>
          <p class="source">원본 위치 <code>{escape(location)}</code></p>
          <div class="links"><a href="records/{report}" download>보고서 내려받기</a>{extra}</div>
          <details><summary>보고서 읽기</summary><pre>{escape(content)}</pre></details>
        </article>""")
    assets_from = {
        "frozen-ppo.png": sim / "results/frozen-ppo/scorecard.png",
        "offline-robustness.png": sim / "results/offline-robustness/holdout-comparison.png",
        "s2-weaving.png": sim / "results/physics-study/s2-weaving.png",
    }
    local_overview = ""
    local_nav = ""
    if args.local_dashboard:
        local_overview = (sim / "local_experiment_overview.html").read_text(encoding="utf-8")
        local_nav = '<a href="#replay-overview">3D 재생</a><a href="#archive-title">실험 이력</a>'
        for folder, label in (("field-video-140257", "14:02:57 코너 스캔"),
                              ("field-video-134855", "13:48:55 코너 실험"),
                              ("field-video-131557", "13:15:57 실물 주행"),
                              ("field-video-preview", "12:47:06 프리뷰"),
                              ("field-video-replay", "12:00:44 원본")):
            field_video = work / folder / "index.html"
            if field_video.is_file() and output.resolve().drive == field_video.drive:
                href = Path(relpath(field_video, output)).as_posix()
                local_nav += f'<a href="{escape(href)}">{label}</a>'
        track = work / "real-track-reconstruction"
        replay = track / "replay-b"
        assets_from.update({
            "b-track-replay.mp4": replay / "b-track-replay.mp4",
            "b-track-preview.png": replay / "b-track-preview.png",
            "track-restored.png": track / "track-restored.png",
            "track-simulation-ir.png": track / "track-simulation-ir.png",
            "track-geometry.json": track / "track.json",
            "track-simulations.json": track / "simulation/simulation.json",
            "spin-ir-residuals.csv": work / "recorded-turn-replay-optics/spin-ir-residuals.csv",
            "recorded-turn-replay.png": work / "recorded-turn-replay-optics/recorded-turn-replay.png",
            "b-spin-ir.png": work / "heading-threshold-study/b-spin-ir.png",
        })
    for name, source in assets_from.items():
        copyfile(source, assets / name)
    if args.local_dashboard:
        current = work / "reconstructed-five-factors"
        current.mkdir(exist_ok=True, parents=True)
        source = current if (current / "demos.json").is_file() else leaderboard
        comparison = reconstructed_comparison(source, assets, current / "field-laps.csv")
        if comparison:
            local_nav += '<a href="#five-factors">후보 리더보드</a>'
            local_overview = comparison + local_overview
    tracked = sim / "results/frozen-ppo/summary.json"
    copyfile(tracked, assets / "frozen-ppo-summary.json")
    home_files = [work / "home-lap-study/validation.json", work / "home-lap-study/one-factor.json"]
    home = [row for path in home_files for row in json.loads(path.read_text(encoding="utf-8"))]
    copyfile(home_files[0], assets / "home-candidates.json")
    (assets / "home-one-factor.json").write_text(json.dumps(
        json.loads(home_files[1].read_text()), indent=2), encoding="utf-8")
    table = []
    for row in home:
        gait = row["gait"]
        metrics = row["summary"]
        table.append("<tr>" + "".join(f"<td>{value}</td>" for value in (
            f'{row["home_knee_offset_ticks"]:+}', gait["stride"], gait["land_ms"],
            row["ir_center_spacing_mm"], f'{metrics["finished"]}/{metrics["trials"]}',
            f'{metrics["penalized_time_s"]:.2f}')) + "</tr>")
    template = (sim / "experiment_archive.html").read_text(encoding="utf-8")
    if args.local_dashboard:
        copyfile(work / "field-candidate-site/dist/field.html", output / "field.html")
        template = template.replace("기준 HOME에서 먼저 1랩을 재고 높이만 변경한다.",
                                    "B 자동 주행판으로 실물 기준 랩타임을 기록한다.")
    (output / "index.html").write_text(template.replace("<!-- LOCAL_NAV -->", local_nav)
                                      .replace("<!-- LOCAL_OVERVIEW -->", local_overview)
                                      .replace("<!-- HOME_ROWS -->", "\n".join(table))
                                      .replace("<!-- EXPERIMENTS -->", "\n".join(cards)), encoding="utf-8")


if __name__ == "__main__":
    main()
