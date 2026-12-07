"""Generate golden data for the C++ peak finder from oak_scanner.laserline.find_peaks.
Run: oak4dpr/.venv/bin/python firmware/scanner/tests/golden/gen_peaks_golden.py"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "oak4dpr" / "src"))
from oak_scanner.laserline import find_peaks  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "data" / "peaks"
H, W = 200, 300
THRESHOLD = 160
SHOULDER = (0.7, 1.2, 2.0)  # amplitude ratio, offset in widths, sigma ratio


def write_pgm(path, img):
    with open(path, "wb") as f:
        f.write(f"P5\n{img.shape[1]} {img.shape[0]}\n1023\n".encode())
        f.write(img.astype(">u2").tobytes())


def line_img(rng, width, amp, bg=40.0, noise=4.0, clip=True, second=None, shoulder=False):
    sigma = width / 2.355
    xs = np.arange(W)[None, :]
    rows = np.arange(H)
    center = 120 + 40 * np.sin(rows / 25.0) + rng.uniform(-0.5, 0.5, H)
    c = center[:, None]
    prof = amp * np.exp(-0.5 * ((xs - c) / sigma) ** 2)
    if second is not None:
        dist, ratio = second
        sel = (rows % 2 == 0)[:, None]
        prof = prof + sel * ratio * amp * np.exp(-0.5 * ((xs - c - dist) / sigma) ** 2)
    if shoulder:
        a_, o_, s_ = SHOULDER
        prof = prof + a_ * amp * np.exp(-0.5 * ((xs - c + o_ * width) / (s_ * sigma)) ** 2) * (xs < c)
    img = bg + prof + rng.normal(0, noise, (H, W))
    img = np.round(img)
    return np.clip(img, 0, 1023).astype(np.uint16)


def run_case(name, on, off=None, **kw):
    params = dict(threshold=THRESHOLD, min_contrast=2.0, second_peak_ratio=0.5, split_radius=40,
                  far_peak_ratio=0.8, max_asymmetry=2.0, asym_slack=0.15, max_run=40,
                  method="centroid", auto_fwhm=4.0, sat_max_fwhm=None)
    params.update(kw)
    pk = find_peaks(on, off, sat_level="auto", **params)
    sat_level = 1023 if on.max() <= 1023 else 0
    write_pgm(OUT / f"{name}_on.pgm", on)
    if off is not None:
        write_pgm(OUT / f"{name}_off.pgm", off)
    nn = lambda a: [None if not np.isfinite(v) else float(v) for v in a]
    doc = dict(params=dict(params, sat_level=sat_level), has_off=off is not None,
               pos=nn(pk.x), reason=[int(v) for v in pk.reason], fwhm=nn(pk.fwhm),
               width=[int(v) for v in pk.width], col=[int(v) for v in pk.col],
               clipped=[int(v) for v in pk.clipped])
    (OUT / f"{name}.json").write_text(json.dumps(doc))
    print(name, "reasons", np.bincount(pk.reason, minlength=6).tolist(), "clipped", int(pk.clipped.sum()))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(1234)
    for w in (1.5, 3, 5, 8):
        run_case(f"gauss_w{w:g}", line_img(rng, w, 700))
    for w in (2, 7):
        run_case(f"clipped_w{w}", line_img(rng, w, 1400))
    run_case("split", line_img(rng, 3, 700, second=(25, 0.7)))
    run_case("lopsided", line_img(rng, 4, 700, shoulder=True))
    run_case("dark", line_img(rng, 3, 100))
    # laser-off frame with a bright gradient
    grad = (np.linspace(100, 380, W)[None, :] + rng.normal(0, 2, (H, W)))
    off = np.clip(np.round(grad), 0, 1023).astype(np.uint16)
    line = line_img(rng, 3, 500, bg=0.0, noise=3.0).astype(np.float64)
    on = np.clip(np.round(grad + line + rng.normal(0, 2, (H, W))), 0, 1023).astype(np.uint16)
    run_case("with_background", on, off)
    run_case("method_gauss3_w2", line_img(rng, 2, 700), method="gauss3")
    run_case("method_auto_w2", line_img(rng, 2, 700), method="auto")
    run_case("method_auto_w6", line_img(rng, 6, 700), method="auto")


if __name__ == "__main__":
    main()
