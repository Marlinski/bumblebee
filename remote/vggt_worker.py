"""bumblebee live-map worker: VGGT kept loaded on a GPU machine, fed over ssh stdin/stdout.

Sliding window: each VGGT run takes ANCHORS frames already placed in the map plus up to NEW
fresh keyframes. The anchors' points (same pixels, known global position) give the Sim(3)
that puts the new frames in the map frame. When keyframes arrive faster than the GPU can
follow, the newest ones are kept, spread out in time, so the lag stays bounded.

Wire format, both ways: [u32 LE json length][json][u32 LE payload length][payload]
  laptop -> worker  {"op": "frame", "id": int, "t": seconds, "rot180": bool} + JPEG
                    {"op": "quit"}
  worker -> laptop  {"op": "log", "msg": str}
                    {"op": "ready", "device": str}
                    {"op": "update", "segment": k, "cams": [...], "npts": M, ...} + M*12 bytes float32 xyz
                                                                   + M*3 bytes uint8 rgb
Each cam: {"id", "q": [w, x, y, z], "t": [x, y, z] (world -> camera), "fx", "fy", "cx", "cy", "w", "h"}.

Environment: VGGT_SRC (clone of facebookresearch/vggt), HF_HOME (VGGT-1B weights).
"""
import io, json, os, struct, sys, threading, time
from collections import deque

OUT = sys.stdout.buffer
_out_lock = threading.Lock()


def send(obj, payload=b""):
    j = json.dumps(obj).encode()
    with _out_lock:
        OUT.write(struct.pack("<I", len(j)) + j + struct.pack("<I", len(payload)) + payload)
        OUT.flush()


def log(msg):
    send({"op": "log", "msg": msg})


sys.stdout = sys.stderr  # keep library prints off the binary channel
sys.path.insert(0, os.environ.get("VGGT_SRC", "/tmp/bb/vggt"))
import numpy as np
import torch
from PIL import Image
from vggt.models.vggt import VGGT
from vggt.utils.load_fn import load_and_preprocess_images
from vggt.utils.pose_enc import pose_encoding_to_extri_intri
from vggt.utils.geometry import unproject_depth_map_to_point_map

ANCHORS = int(os.environ.get("BB_ANCHORS", "4"))
NEW = int(os.environ.get("BB_NEW", "4"))
PTS_PER_FRAME = int(os.environ.get("BB_PTS", "4000"))

# ---- input thread -------------------------------------------------------------------------------
pending = deque()
quit_flag = threading.Event()


def reader():
    inp = sys.stdin.buffer
    while True:
        h = inp.read(4)
        if len(h) < 4:
            break
        j = json.loads(inp.read(struct.unpack("<I", h)[0]))
        n = struct.unpack("<I", inp.read(4))[0]
        data = inp.read(n)
        if j.get("op") == "frame":
            pending.append((j, data, time.time()))
        elif j.get("op") == "quit":
            break
    quit_flag.set()


threading.Thread(target=reader, daemon=True).start()

# ---- model ------------------------------------------------------------------------------------------
DEV = "cuda" if torch.cuda.is_available() else ("mps" if torch.backends.mps.is_available() else "cpu")
t0 = time.time()
from huggingface_hub import hf_hub_download

model = VGGT()
model.load_state_dict(torch.load(hf_hub_download("facebook/VGGT-1B", "model.pt"), map_location="cpu", mmap=True, weights_only=True))
if DEV != "cpu":
    model.aggregator.to(torch.float16)
model = model.to(DEV).eval()
send({"op": "ready", "device": DEV, "load_s": round(time.time() - t0, 1)})


def run_vggt(jpegs):
    imgs = load_and_preprocess_images([io.BytesIO(b) for b in jpegs])
    with torch.no_grad():
        x = imgs[None].to(DEV, next(model.aggregator.parameters()).dtype)
        agg, ps = model.aggregator(x)
        agg = [a.float() if a is not None else None for a in agg]
        pe = model.camera_head(agg)[-1]
        d, c = model.depth_head(agg, x.float(), ps)
    H, W = imgs.shape[-2:]
    e, K = pose_encoding_to_extri_intri(pe.float().cpu(), (H, W))
    e, K = e[0].numpy().astype(np.float64), K[0].numpy().astype(np.float64)
    d, c = d[0].float().cpu().numpy(), c[0].float().cpu().numpy()
    if DEV == "mps":
        torch.mps.empty_cache()
    rgb = (imgs.permute(0, 2, 3, 1).numpy() * 255).astype(np.uint8)
    return e, K, d, c, rgb


def sim3(A, B, w):
    w = w / w.sum()
    ma, mb = (w[:, None] * A).sum(0), (w[:, None] * B).sum(0)
    a, b = A - ma, B - mb
    U, S, Vt = np.linalg.svd((w[:, None] * b).T @ a)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ D @ Vt
    s = (S * np.diag(D)).sum() / (w * (a ** 2).sum(1)).sum()
    return s, R, mb - s * R @ ma


def robust_sim3(A, B, w):
    rng = np.random.default_rng(0)
    size = np.median(np.linalg.norm(B - np.median(B, 0), axis=1)) + 1e-9
    th = 0.05 * size
    best, best_n = None, -1
    for _ in range(300):
        k = rng.choice(len(A), 4, replace=False)
        try:
            s, R, t = sim3(A[k], B[k], np.ones(4))
        except np.linalg.LinAlgError:
            continue
        if not np.isfinite(s) or s <= 0:
            continue
        n = (w * (np.linalg.norm(B - (s * (R @ A.T).T + t), axis=1) < th)).sum()
        if n > best_n:
            best, best_n = (s, R, t), n
    s, R, t = best
    for _ in range(6):
        r = np.linalg.norm(B - (s * (R @ A.T).T + t), axis=1)
        ww = w * (r < 2 * th)
        if ww.sum() < 1e-6:
            break
        s, R, t = sim3(A, B, ww)
    r = np.linalg.norm(B - (s * (R @ A.T).T + t), axis=1)
    return s, R, t, np.median(r) / size, (r < th).mean()


def quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return [w, x, y, z]


def prepare(meta, data):
    if meta.get("rot180"):
        im = Image.open(io.BytesIO(data)).rotate(180)
        b = io.BytesIO()
        im.save(b, "JPEG", quality=92)
        return b.getvalue()
    return data


# ---- main loop -------------------------------------------------------------------------------------
anchors = []  # dicts: id, jpeg, pts (H,W,3) global, conf (H,W)
rng = np.random.default_rng(0)
segment, fails = 0, 0
MIN_CONF = 2.0  # VGGT confidence is 1 + exp(.): ~1 means "no idea" (blur, blank wall)


def failed(msg):
    """An unusable window. After 3 in a row tracking is lost: start a new map segment."""
    global fails, anchors, segment
    fails += 1
    if anchors and fails >= 3:
        anchors, fails = [], 0
        segment += 1
        msg += f" -> tracking lost, starting map segment {segment}"
    log(msg)

while not (quit_flag.is_set() and not pending):
    # wait for NEW frames, or less if the oldest one has waited 3 s
    if len(pending) < NEW and not (pending and time.time() - pending[0][2] > 3.0) and not quit_flag.is_set():
        time.sleep(0.05)
        continue
    if not pending:
        time.sleep(0.05)
        continue
    batch = [pending.popleft() for _ in range(len(pending))]
    if len(batch) > NEW:  # GPU is behind: keep NEW frames spread out, newest included
        idx = np.unique(np.linspace(0, len(batch) - 1, NEW).round().astype(int))
        dropped = len(batch) - len(idx)
        batch = [batch[i] for i in idx]
    else:
        dropped = 0
    t_run = time.time()
    new = [(m, prepare(m, d), ts) for m, d, ts in batch]
    jpegs = [a["jpeg"] for a in anchors] + [d for _, d, _ in new]
    e, K, d, c, rgb = run_vggt(jpegs)
    P = unproject_depth_map_to_point_map(d, e, K)
    na = len(anchors)
    if na == 0:
        frac = float(np.mean([(c[j] > MIN_CONF).mean() for j in range(len(jpegs))]))
        if frac < 0.25:
            log(f"waiting for textured images to start the map ({frac*100:.0f}% confident pixels)")
            continue
        G = (1.0, np.eye(3), np.zeros(3))
        res, inl = 0.0, 1.0
    else:
        A, B, Wt = [], [], []
        for j, a in enumerate(anchors):
            m = (c[j] > max(np.percentile(c[j], 40), MIN_CONF)) & (a["conf"] > max(np.percentile(a["conf"], 40), MIN_CONF))
            A.append(P[j][m]); B.append(a["pts"][m]); Wt.append(np.minimum(c[j][m], a["conf"][m]))
        A, B, Wt = np.concatenate(A), np.concatenate(B), np.concatenate(Wt)
        if len(A) < 200:
            failed(f"window skipped: {len(A)} confident anchor pixels")
            continue
        if len(A) > 40000:
            k = rng.choice(len(A), 40000, replace=False)
            A, B, Wt = A[k], B[k], Wt[k]
        s_, R_, t_, res, inl = robust_sim3(A, B, Wt)
        if inl < 0.25:
            failed(f"window skipped: alignment unreliable (inliers {inl*100:.0f}%, residual {res*100:.0f}%)")
            continue
        G = (s_, R_, t_)
    fails = 0
    s, R, t = G
    Pg = s * np.einsum("ij,shwj->shwi", R, P) + t
    H, W = c.shape[1:]
    cams, pts, cols = [], [], []
    for j in range(na, len(jpegs)):
        m_ = new[j - na][0]
        Rc, tc = e[j, :, :3], e[j, :, 3]
        Rg = Rc @ R.T
        tg = s * tc - Rg @ t
        cams.append({"id": m_["id"], "t_s": m_.get("t", 0), "q": quat(Rg), "t": tg.tolist(),
                     "fx": K[j][0, 0], "fy": K[j][1, 1], "cx": K[j][0, 2], "cy": K[j][1, 2], "w": int(W), "h": int(H)})
        ok = np.flatnonzero(c[j].ravel() > max(np.percentile(c[j], 50), MIN_CONF))
        if len(ok) > PTS_PER_FRAME:
            ok = rng.choice(ok, PTS_PER_FRAME, replace=False)
        pts.append(Pg[j].reshape(-1, 3)[ok]); cols.append(rgb[j].reshape(-1, 3)[ok])
    pts = np.concatenate(pts).astype(np.float32) if pts else np.zeros((0, 3), np.float32)
    cols = np.concatenate(cols).astype(np.uint8) if cols else np.zeros((0, 3), np.uint8)
    # next anchors: the last ANCHORS frames of this window, in the map frame
    order = list(range(len(jpegs)))[-ANCHORS:]
    anchors = [dict(jpeg=jpegs[j], pts=Pg[j], conf=c[j]) for j in order]
    lag = time.time() - max(ts for _, _, ts in new)  # behind the newest frame used
    send({"op": "update", "segment": segment, "cams": cams, "npts": int(len(pts)), "ms": int((time.time() - t_run) * 1000),
          "lag_s": round(lag, 1), "dropped": dropped, "align_inliers": round(float(inl), 2),
          "align_residual": round(float(res), 3)}, pts.tobytes() + cols.tobytes())
send({"op": "log", "msg": "worker done"})
