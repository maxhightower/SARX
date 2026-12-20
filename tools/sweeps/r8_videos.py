#!/usr/bin/env python3
"""R8 certification videos (evidence/sarx_4r/videos/).

Usage: r8_videos.py <sarx_unified> <out_dir> <sha> [video_number ...]

Every clip is an ordinary `sarx_unified run` of a scenario file. Scenario files that
are not already in scenarios/ are written to <out_dir>/specs/ first, with the change
from the source scenario stated in their "purpose". Several clips are joined with
ffmpeg; nothing is drawn onto a clip except the title cards between them.
"""
import copy, json, os, subprocess, sys

root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
exe, out, sha = sys.argv[1], os.path.abspath(sys.argv[2]), sys.argv[3]
only = set(sys.argv[4:])
specs = os.path.join(out, "specs")
clips = os.path.join(out, "clips")
os.makedirs(specs, exist_ok=True)
os.makedirs(clips, exist_ok=True)
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"
Q = os.path.join(root, "assets/anatomy/quaternius_humanoid.json")
B = os.path.join(root, "assets/anatomy/sarx_brawler.json")


def load(name):
    d = json.load(open(os.path.join(root, "scenarios", name + ".json")))
    d["schema"] = os.path.normpath(os.path.join(root, "scenarios", d["schema"]))
    return d


def spec(d, name, purpose):
    d = copy.deepcopy(d)
    d["name"] = name
    d["purpose"] = purpose
    path = os.path.join(specs, name + ".json")
    json.dump(d, open(path, "w"), indent=1)
    return path


def scen(name):
    return os.path.join(root, "scenarios", name + ".json")


def run(path, view="external", skeleton=False):
    args = [exe, "run", path, "--out", clips, "--video", "--view", view, "--sha", sha]
    if skeleton:
        args.append("--skeleton")
    r = subprocess.run(args, check=True, capture_output=True, text=True)
    name = json.load(open(path))["name"]
    with open(os.path.join(clips, name + ".log"), "w") as f:
        f.write(r.stdout)
    return os.path.join(clips, name + ".mp4")


def size(mp4):
    w, h = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=width,height",
                           "-of", "csv=p=0", mp4], check=True, capture_output=True, text=True).stdout.strip().split(",")
    return int(w), int(h)


def card(lines, w, h, seconds, name, fontsize=None):
    path = os.path.join(clips, name + ".mp4")
    txt = os.path.join(clips, name + ".txt")
    open(txt, "w").write("\n".join(lines))
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-f", "lavfi", "-i", f"color=c=0x141820:s={w}x{h}:r=60:d={seconds}",
                    "-vf", f"drawtext=fontfile={FONT}:textfile={txt}:fontcolor=white:fontsize={fontsize or max(14, h // 30)}:x=40:y=40:line_spacing=6",
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", path], check=True)
    return path


def hstack(a, b, name):
    path = os.path.join(clips, name + ".mp4")
    # The shorter side holds its last frame (tpad) so both halves stay visible.
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", a, "-i", b, "-filter_complex",
                    "[0:v]tpad=stop_mode=clone:stop_duration=30[a];[1:v]tpad=stop_mode=clone:stop_duration=30[b];"
                    "[a][b]hstack=inputs=2:shortest=0[v];[v]trim=duration=%f[o]" % max(dur(a), dur(b)),
                    "-map", "[o]", "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", path], check=True)
    return path


def dur(mp4):
    return float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", mp4],
                                check=True, capture_output=True, text=True).stdout.strip())


def concat(parts, name):
    """Scale every part to the first part's size (letterboxed) and join them."""
    w, h = size(parts[0])
    inputs, filt = [], []
    for i, p in enumerate(parts):
        inputs += ["-i", p]
        filt.append(f"[{i}:v]scale={w}:{h}:force_original_aspect_ratio=decrease,pad={w}:{h}:(ow-iw)/2:(oh-ih)/2,setsar=1,fps=60[v{i}]")
    filt.append("".join(f"[v{i}]" for i in range(len(parts))) + f"concat=n={len(parts)}:v=1:a=0[o]")
    path = os.path.join(out, name + ".mp4")
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", *inputs, "-filter_complex", ";".join(filt), "-map", "[o]",
                    "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", path], check=True)
    print("wrote", path, f"{dur(path):.1f} s", flush=True)


def titled(title_lines, parts, name):
    w, h = size(parts[0])
    concat([card(title_lines, w, h, 3, name + "_title")] + parts, name)


videos = {}


def video(n):
    def wrap(f):
        videos[str(n)] = f
        return f
    return wrap


@video(1)
def v1():
    a = run(scen("s4c_q_sever_stance"), skeleton=True)
    d = load("video6_second_character")
    d["controller"] = {"predictive": False, "heel_margin": -1.0, "recover": False}
    b = run(spec(d, "r8_v1_video6_pre4r_controller",
                 "video6_second_character with the pre-4R controller pinned, exactly as sarx_articulation_tests runs it "
                 "(correction log 15); the current controller does not fall here"), skeleton=True)
    titled(["SARX-4R video 1: stable articulated fall (R1)", "",
            "A: Quaternius, stance knee severed mid-walk (s4c_q_sever_stance)",
            "B: brawler, pre-4R controller pinned (video6_second_character)", "",
            "White/red lines: physical skeleton (red gap = separated joint).",
            "PENDING_USER_REVIEW", f"source {sha}"], [a, b], "sarx4r_v1_stable_articulated_fall")


@video(2)
def v2():
    base = load("video1_layers_animation_damage")
    parts = []
    for rig, schema, knee, elbow in (("q", Q, "left_knee", "right_elbow"), ("b", B, "knee_L", "elbow_R")):
        for vs in (None, 0.05):
            d = copy.deepcopy(base)
            d["schema"] = schema
            for e in d["events"]:
                if "damage" in e:
                    e["damage"]["articulation"] = knee if "knee" in e["damage"]["articulation"] else elbow
            tag = "orig" if vs is None else "5cm"
            if vs is not None:
                d["voxel_size"] = vs
            p = spec(d, f"r8_v2_layers_{rig}_{tag}",
                     f"video1_layers_animation_damage on {'Quaternius' if rig == 'q' else 'brawler'}"
                     f"{'' if vs is None else ' at 5 cm voxels'}; articulation names mapped to the rig; events unchanged")
            parts.append(run(p, view="split"))
    titled(["SARX-4R video 2: layered anatomy, both rigs (R2/R3)", "",
            "Same events (walk, partial thigh cut, forearm sever, stop) on:",
            "  Quaternius 2.5 cm (original), Quaternius 5 cm,",
            "  brawler 2.5 cm (original), brawler 5 cm.",
            "Left: external. Right: cutaway of the same state.",
            "Observed: Quaternius at 5 cm cannot stand (only 6/42 actuators modelled, R3)",
            "  and is dropped on the first frame; brawler at 5 cm walks.",
            "PENDING_USER_REVIEW", f"source {sha}"], parts, "sarx4r_v2_layered_anatomy_two_rigs")


@video(3)
def v3():
    walk = run(scen("s4g_b_walk_turn_stop"))
    base = load("s4g_b_knee_e350")
    pair = []
    for mode in ("adaptive", "ablation"):
        d = copy.deepcopy(base)
        for e in d["events"]:
            if "damage" in e:
                e["t"] = 3.0; e["damage"]["energy"] = 350; e["label"] = "crush knee_L 350 J"
        d["controller"] = {} if mode == "adaptive" else {"adapt": False}
        pair.append(run(spec(d, f"r4_e350_t3.00_{mode}", f"R4 protocol trial 350 J at 3.0 s, {mode} (same as tools/sweeps/r4_trials.py)")))
    both = hstack(pair[0], pair[1], "r4_e350_t3.00_pair")
    titled(["SARX-4R video 3: brawler gait and the 350 J / 3.0 s counter-example (R4/R5)", "",
            "1. intact brawler walk, turn, stop (S4-G): margin -0.028 PASS, slip 0.032 FAIL (limit 0.03)",
            "2. left knee crushed 350 J at t=3.0 s.  Left: adaptive (predictive).  Right: ablation.",
            "   Adaptive stops without falling (1.16 m); ablation covers 1.55 m, then falls. R4-C PARTIAL.",
            "PENDING_USER_REVIEW", f"source {sha}"], [walk, both], "sarx4r_v3_brawler_gait_counterexample")


@video(4)
def v4():
    parts = []
    for e in ("e500", "e700"):
        a = run(scen(f"s4b_q_knee_{e}"))
        b = run(scen(f"s4b_q_knee_{e}_ablation"))
        parts.append(hstack(a, b, f"s4b_{e}_pair"))
    titled(["SARX-4R video 4: 500 J and 700 J knee injury, adaptive vs ablation (S4-B, R5)", "",
            "Left: adaptive controller.  Right: adaptation disabled (ablation).",
            "S4-B original criterion: 27/27 checks pass.",
            "PENDING_USER_REVIEW", f"source {sha}"], parts, "sarx4r_v4_adaptive_vs_ablation")


@video(5)
def v5():
    parts = []
    for e in ("e250", "e350"):
        a = run(scen(f"s4g_b_knee_{e}"))
        b = run(scen(f"s4g_b_knee_{e}_ablation"))
        parts.append(hstack(a, b, f"s4g_{e}_pair"))
    for s in ("s4d_q_reach_partial_e200", "s4d_q_reach_partial_e320"):
        parts.append(run(scen(s)))
    titled(["SARX-4R video 5: held-out partial injuries (not used to tune R5)", "",
            "1-2. brawler knee 250 J / 350 J: left adaptive, right ablation (S4-G).",
            "3-4. Quaternius right shoulder crushed 200 J / 320 J during a loaded reach (S4-D).",
            "PENDING_USER_REVIEW", f"source {sha}"], parts, "sarx4r_v5_heldout_partial_injuries")


@video(6)
def v6():
    names = ["r6_q_getup_prone", "r6_q_getup_supine", "r6_b_getup_prone", "r6_b_getup_supine",
             "r6_q_getup_injured", "r6_q_getup_lost_forearm", "r6_q_staydown_severed"]
    parts = [run(scen(n), view="external", skeleton=True) for n in names]
    titled(["SARX-4R video 6: fall and get-up (R6)", "",
            "intact: Quaternius prone, supine; brawler prone, supine",
            "injured: Quaternius left knee damaged; Quaternius forearm lost",
            "impossible: left leg severed -> stays down with a stated reason",
            "PENDING_USER_REVIEW", f"source {sha}"], parts, "sarx4r_v6_fall_and_getup")


@video(7)
def v7():
    clip = run(scen("r6_q_staydown_severed"), view="external")
    table = open(os.path.join(root, "evidence/sarx_4r/r7/after_core.tsv")).read().strip().splitlines()
    rows = [l.split("\t") for l in table]
    lines = ["SARX-4R video 7: runtime cost (R7)", "",
             "Clip: the overlay's 'physics' figure is the measured AnatomicalRuntime step of that frame:",
             "  animated walk -> fully dynamic fall -> asleep on the ground (fast path).", "",
             "Benchmark (evidence/sarx_4r/r7/after_core.tsv), ms per actor-step, 3 interleaved trials:",
             f"{'state':9}{'actors':>7}{'p50':>9}{'p95':>9}{'p99':>9}{'max':>9}   target"]
    target = {"intact": "< 0.2", "wounded": "< 2", "dynamic": "< 8", "sleeping": "< 0.1"}
    for r in rows[1:]:
        lines.append(f"{r[0]:9}{r[1]:>7}{float(r[3]):9.3f}{float(r[4]):9.3f}{float(r[5]):9.3f}{float(r[6]):9.3f}   {target[r[0]]}")
    lines += ["", "Only 'sleeping' meets its stretch target. R7 verdict: PARTIAL.", "PENDING_USER_REVIEW", f"source {sha}"]
    w, h = size(clip)
    bench = card(lines, w, h, 12, "r7_bench_card", fontsize=13)
    concat([card(["SARX-4R video 7: performance demo (R7)", "", "PENDING_USER_REVIEW", f"source {sha}"], w, h, 2, "v7_title"), clip, bench],
           "sarx4r_v7_performance")


for n in sorted(videos):
    if not only or n in only:
        videos[n]()
