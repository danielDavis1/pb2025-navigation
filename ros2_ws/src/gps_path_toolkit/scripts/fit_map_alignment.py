#!/usr/bin/env python3

import argparse
import json
import numpy as np


def solve_se2(src: np.ndarray, dst: np.ndarray):
    mu_src = src.mean(axis=0)
    mu_dst = dst.mean(axis=0)
    src_c = src - mu_src
    dst_c = dst - mu_dst
    cov = dst_c.T @ src_c / src.shape[0]
    u, _, vt = np.linalg.svd(cov)
    r = u @ vt
    if np.linalg.det(r) < 0:
        u[:, -1] *= -1
        r = u @ vt
    t = mu_dst - r @ mu_src
    pred = (src @ r.T) + t
    rmse = float(np.sqrt(((pred - dst) ** 2).sum(axis=1).mean()))
    return r, t, rmse


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--in", dest="in_csv", required=True)
    parser.add_argument("--out", dest="out_json", required=True)
    args = parser.parse_args()

    data = np.genfromtxt(args.in_csv, delimiter=",", names=True, dtype=None, encoding=None)
    en = np.column_stack([data["E_local"], data["N_local"]]).astype(float)
    xy = np.column_stack([data["map_x"], data["map_y"]]).astype(float)
    r, t, rmse = solve_se2(en, xy)
    out = {
        "model": "SE2",
        "A": r.tolist(),
        "t": t.tolist(),
        "rmse_m": rmse,
        "utm_epsg": int(data["utm_epsg"][0]),
    }
    with open(args.out_json, "w", encoding="utf-8") as handle:
        json.dump(out, handle, indent=2)
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
